#pragma once

// One scan: frames go in, the scanner's pose and the growing point cloud come out.

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "calibration.h"
#include "cloud.h"
#include "laser.h"
#include "markers.h"

namespace raptor {

enum class Pattern { Cross, Parallel };

// How the object's surface returns the laser light. Glossy surfaces throw
// glare and stray reflections on top of the lines, so they are measured with
// stricter tests: fewer points, but fewer false ones.
enum class Surface { Matte, Glossy };

struct FrameReport {
    bool tracked = false;
    bool relocalised = false;
    int markersSeen = 0, markersMatched = 0;
    double markerRms = 0;      // millimetres
    int laserPoints = 0;
    double laserResidual = 0;  // millimetres
    double distance = 0;       // median depth of what the lasers hit, millimetres
    std::string family;
    std::vector<Marker> markers;        // for the overlay
    std::vector<Blob> dullMarkers;      // dots in view that do not shine, in the left image
    std::vector<cv::Point2f> laserPixels;
    Pose pose;
};

class ScanSession {
public:
    ScanSession(const Calibration &calibration, int width, Pattern pattern, float voxel = 0.2f);

    // Measures one frame pair. With `accumulate` the points of a tracked
    // frame are added to the cloud; without, the frame is only inspected.
    FrameReport process(const cv::Mat &left, const cv::Mat &right, bool accumulate);
    void reset();

    void setSurface(Surface surface);
    Surface surface() const { return m_surface; }
    // How many frames must agree on a spot before it is part of the result.
    int support() const { return m_surface == Surface::Glossy ? 4 : 3; }

    PointCloud &cloud() { return m_cloud; }
    const PointCloud &cloud() const { return m_cloud; }
    const MarkerTracker &tracker() const { return m_tracker; }
    Pattern pattern() const { return m_pattern; }
    uint32_t frames() const { return m_frame; }

private:
    Pattern m_pattern;
    Surface m_surface = Surface::Matte;
    float m_peakContrast = 0;
    LaserTriangulator m_triangulator;
    std::vector<LaserFamily> m_families;
    MarkerTracker m_tracker;
    PointCloud m_cloud;
    uint32_t m_frame = 0;
};

}  // namespace raptor
