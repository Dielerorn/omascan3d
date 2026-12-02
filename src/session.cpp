#include "session.h"

#include <algorithm>
#include <cmath>
#include <thread>

namespace raptor {

ScanSession::ScanSession(const Calibration &calibration, int width, Pattern pattern, float voxel)
    : m_pattern(pattern),
      m_triangulator(calibration.find(pattern == Pattern::Cross ? "CROSS_LAS_L_SCAN" : "LAS_L_SCAN", width)),
      m_cloud(voxel) {
    if (pattern == Pattern::Cross) {
        m_families.emplace_back("cross_a", calibration.crossCones(0));
        m_families.emplace_back("cross_b", calibration.crossCones(1));
    } else {
        m_families.emplace_back("parallel", calibration.parallelCones());
    }
}

void ScanSession::setSurface(Surface surface) {
    m_surface = surface;
    const bool glossy = surface == Surface::Glossy;
    // Glare is broad where a laser line is narrow; reflections of a line land
    // off its calibrated cone and come in short scraps.
    m_peakContrast = glossy ? 0.6f : 0.f;
    m_triangulator.maxResidual = glossy ? 0.6 : 1.5;
    m_triangulator.minChain = glossy ? 24 : 12;
}

void ScanSession::reset() {
    m_tracker.reset();
    m_cloud.clear();
    m_frame = 0;
}

FrameReport ScanSession::process(const cv::Mat &left, const cv::Mat &right, bool accumulate) {
    FrameReport report;

    // Line centres and marker discs of both images, four jobs side by side.
    Peaks leftPeaks, rightPeaks;
    std::vector<Blob> leftBlobs, rightBlobs, rings;
    const float contrast = m_peakContrast;
    std::thread a([&] { rightPeaks = findPeaks(right, 24, 16, contrast); });
    std::thread b([&] { leftBlobs = detectMarkers(left); });
    std::thread c([&] { rightBlobs = detectMarkers(right); });
    std::thread d([&] { rings = detectDullMarkers(left); });
    leftPeaks = findPeaks(left, 24, 16, contrast);
    a.join();
    b.join();
    c.join();
    d.join();

    // A dot that was found by its shine is not dull, whatever its ring looks like.
    for (const Blob &ring : rings) {
        bool shines = false;
        for (const Blob &blob : leftBlobs)
            shines |= std::hypot(blob.x - ring.x, blob.y - ring.y) < ring.radius;
        if (!shines)
            report.dullMarkers.push_back(ring);
    }

    // The firmware alternates the two cross families frame by frame; the
    // slant of the lines says which one this frame shows.
    LaserFamily *family = &m_families[0];
    if (m_pattern == Pattern::Cross) {
        const Chains chains = linkRows(leftPeaks, left.rows);
        family = &m_families[chains.slant > 0 ? 0 : 1];
    }
    report.family = family->name;
    LaserFrame laser = m_triangulator.triangulate(leftPeaks, rightPeaks, left.rows, *family);
    report.laserPoints = int(laser.points.size());
    report.laserResidual = laser.residual;
    if (!laser.points.empty()) {
        std::vector<float> depth;
        depth.reserve(laser.points.size());
        for (const auto &p : laser.points)
            depth.push_back(p[2]);
        std::nth_element(depth.begin(), depth.begin() + depth.size() / 2, depth.end());
        report.distance = depth[depth.size() / 2];
    }

    report.markers = stereoMarkers(m_triangulator.rectifier(), leftBlobs, rightBlobs);
    report.markersSeen = int(report.markers.size());

    if (accumulate) {
        const TrackResult track = m_tracker.track(report.markers);
        report.tracked = track.tracked;
        report.relocalised = track.relocalised;
        report.markersMatched = track.matched;
        report.markerRms = track.rms;
        report.pose = track.pose;
        if (track.tracked && !laser.points.empty()) {
            const cv::Matx33f R(track.pose.R);
            const cv::Vec3f t(track.pose.t);
            std::vector<cv::Vec3f> world(laser.points.size());
            for (size_t i = 0; i < world.size(); ++i)
                world[i] = R * laser.points[i] + t;
            m_cloud.add(world, laser.strength, m_frame, t);
        }
        ++m_frame;
    }
    report.laserPixels = std::move(laser.pixels);
    return report;
}

}  // namespace raptor
