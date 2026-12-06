#include "cloud.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include <QSaveFile>

namespace raptor {

PointCloud::PointCloud(float voxel) : m_voxel(voxel) {}

void PointCloud::clear() {
    m_index.clear();
    m_neighbourhoods.clear();
    m_position.clear();
    m_normal.clear();
    m_view.clear();
    m_strength.clear();
    m_count.clear();
    m_frames.clear();
    m_lastFrame.clear();
    m_base.reset();
}

// 21 bits per axis: a million voxels either side of the origin, far more than
// a hand-held scan covers at any sensible voxel size.
uint64_t PointCloud::key(int x, int y, int z) {
    const uint64_t mask = (1ull << 21) - 1;
    return ((uint64_t(x) & mask) << 42) | ((uint64_t(y) & mask) << 21) | (uint64_t(z) & mask);
}

void PointCloud::add(const std::vector<cv::Vec3f> &points, const std::vector<uint8_t> &strength, uint32_t frame,
                     const cv::Vec3f &viewpoint) {
    const float scale = 1.0f / m_voxel, coarse = 1.0f / NeighbourhoodSize;
    for (size_t i = 0; i < points.size(); ++i) {
        const cv::Vec3f &p = points[i];
        Neighbourhood &around = m_neighbourhoods[key(int(std::floor(p[0] * coarse)), int(std::floor(p[1] * coarse)),
                                                     int(std::floor(p[2] * coarse)))];
        if (around.frames == 0 || around.lastFrame != frame) {
            around.lastFrame = frame;
            if (around.frames < 65535)
                ++around.frames;
        }
        const uint64_t k = key(int(std::floor(p[0] * scale)), int(std::floor(p[1] * scale)), int(std::floor(p[2] * scale)));
        const auto [it, fresh] = m_index.try_emplace(k, uint32_t(m_position.size()));
        if (fresh) {
            m_position.push_back(p);
            m_view.push_back(viewpoint);
            const cv::Vec3f toCamera = viewpoint - p;
            const float length = float(cv::norm(toCamera));
            m_normal.push_back(length > 0 ? toCamera / length : cv::Vec3f(0, 0, -1));
            m_strength.push_back(i < strength.size() ? strength[i] : 128);
            m_count.push_back(1);
            m_frames.push_back(1);
            m_lastFrame.push_back(frame);
            continue;
        }
        const uint32_t j = it->second;
        if (m_count[j] < 2000) {
            const float n = float(m_count[j]);
            m_position[j] = (m_position[j] * n + p) / (n + 1);
            ++m_count[j];
        }
        if (m_lastFrame[j] != frame) {
            m_lastFrame[j] = frame;
            if (m_frames[j] < 65535)
                ++m_frames[j];
        }
    }
}

int PointCloud::support(size_t i) const {
    const float coarse = 1.0f / NeighbourhoodSize;
    const cv::Vec3f &p = m_position[i];
    const auto it = m_neighbourhoods.find(key(int(std::floor(p[0] * coarse)), int(std::floor(p[1] * coarse)),
                                              int(std::floor(p[2] * coarse))));
    return it == m_neighbourhoods.end() ? 0 : it->second.frames;
}

bool PointCloud::kept(size_t i, int minSupport) const {
    if (m_base && m_base->height(m_position[i]) < BaseClearance)
        return false;
    return support(i) >= minSupport;
}

std::optional<Plane> PointCloud::findBase(int minSupport) const {
    // Work on a thinned-out copy: a plane this large shows in any sample.
    std::vector<uint32_t> sample;
    const size_t stride = std::max<size_t>(1, m_position.size() / 40000);
    for (size_t i = 0; i < m_position.size(); i += stride)
        if (support(i) >= minSupport)
            sample.push_back(uint32_t(i));
    if (sample.size() < 2000)
        return std::nullopt;
    const size_t coarse = std::max<size_t>(1, sample.size() / 6000);
    const float tolerance = 0.5f;

    // Planes through three random points; keep the one most points lie on.
    cv::RNG random(20261115);
    cv::Vec3f bestNormal;
    float bestOffset = 0;
    size_t bestCount = 0;
    for (int attempt = 0; attempt < 2500; ++attempt) {
        const cv::Vec3f &a = m_position[sample[size_t(random.uniform(0, int(sample.size())))]];
        const cv::Vec3f &b = m_position[sample[size_t(random.uniform(0, int(sample.size())))]];
        const cv::Vec3f &c = m_position[sample[size_t(random.uniform(0, int(sample.size())))]];
        cv::Vec3f normal = (b - a).cross(c - a);
        const float length = float(cv::norm(normal));
        // Three points close together or in a line say little about a plane.
        if (length < 100)
            continue;
        normal /= length;
        const float offset = -normal.dot(a);
        size_t count = 0;
        for (size_t i = 0; i < sample.size(); i += coarse)
            count += std::abs(normal.dot(m_position[sample[i]]) + offset) < tolerance;
        if (count > bestCount)
            bestCount = count, bestNormal = normal, bestOffset = offset;
    }
    if (bestCount == 0)
        return std::nullopt;

    // Fit the plane properly to everything near the winner.
    cv::Vec3d mean(0, 0, 0);
    cv::Matx33d spread = cv::Matx33d::zeros();
    size_t near = 0;
    for (const uint32_t i : sample)
        if (std::abs(bestNormal.dot(m_position[i]) + bestOffset) < 1.5f * tolerance) {
            mean += cv::Vec3d(m_position[i]);
            ++near;
        }
    mean /= double(near);
    for (const uint32_t i : sample)
        if (std::abs(bestNormal.dot(m_position[i]) + bestOffset) < 1.5f * tolerance) {
            const cv::Vec3d d = cv::Vec3d(m_position[i]) - mean;
            spread += d * d.t();
        }
    cv::Mat values, vectors;
    cv::eigen(cv::Mat(spread), values, vectors);
    Plane plane;
    plane.normal = cv::Vec3f(float(vectors.at<double>(2, 0)), float(vectors.at<double>(2, 1)), float(vectors.at<double>(2, 2)));
    plane.offset = -plane.normal.dot(cv::Vec3f(mean));

    // A base has the object on one side and next to nothing on the other, and
    // was scanned from the object's side. A flat face of the object itself
    // fails the last test: the scanner looked at it from the empty side.
    size_t on = 0, above = 0, below = 0;
    double scannerSide = 0;
    for (const uint32_t i : sample) {
        const float h = plane.height(m_position[i]);
        if (std::abs(h) < tolerance) {
            ++on;
            scannerSide += plane.height(m_view[i]);
        } else {
            (h > 0 ? above : below) += std::abs(h) > 1.0f;
        }
    }
    if (below > above) {
        plane.normal = -plane.normal;
        plane.offset = -plane.offset;
        std::swap(above, below);
        scannerSide = -scannerSide;
    }
    const bool large = on * 100 >= sample.size() * 6;
    const bool oneSided = below * 100 <= (above + below) * 30;
    if (!large || !oneSided || above == 0 || scannerSide <= 0)
        return std::nullopt;
    return plane;
}

void PointCloud::estimateNormals(float radius) {
    // Bin the points on a grid the size of the search radius, then fit a
    // plane to everything in a point's cell and the 26 around it.
    const float scale = 1.0f / radius;
    std::unordered_map<uint64_t, std::vector<uint32_t>> cells;
    cells.reserve(m_position.size() / 4);
    auto cell = [&](const cv::Vec3f &p, int &x, int &y, int &z) {
        x = int(std::floor(p[0] * scale)), y = int(std::floor(p[1] * scale)), z = int(std::floor(p[2] * scale));
    };
    for (uint32_t i = 0; i < m_position.size(); ++i) {
        int x, y, z;
        cell(m_position[i], x, y, z);
        cells[key(x, y, z)].push_back(i);
    }
    const float r2 = radius * radius;
    for (uint32_t i = 0; i < m_position.size(); ++i) {
        int cx, cy, cz;
        cell(m_position[i], cx, cy, cz);
        const cv::Vec3f &p = m_position[i];
        cv::Vec3d mean(0, 0, 0);
        double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        int count = 0;
        for (int dz = -1; dz <= 1; ++dz)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const auto it = cells.find(key(cx + dx, cy + dy, cz + dz));
                    if (it == cells.end())
                        continue;
                    for (const uint32_t j : it->second) {
                        const cv::Vec3f d = m_position[j] - p;
                        if (d.dot(d) > r2)
                            continue;
                        mean += cv::Vec3d(d);
                        xx += d[0] * d[0], xy += d[0] * d[1], xz += d[0] * d[2];
                        yy += d[1] * d[1], yz += d[1] * d[2], zz += d[2] * d[2];
                        ++count;
                    }
                }
        if (count < 6)
            continue;
        mean /= count;
        const cv::Matx33d covariance(xx / count - mean[0] * mean[0], xy / count - mean[0] * mean[1], xz / count - mean[0] * mean[2],
                                     xy / count - mean[0] * mean[1], yy / count - mean[1] * mean[1], yz / count - mean[1] * mean[2],
                                     xz / count - mean[0] * mean[2], yz / count - mean[1] * mean[2], zz / count - mean[2] * mean[2]);
        cv::Mat values, vectors;
        cv::eigen(cv::Mat(covariance), values, vectors);
        cv::Vec3f normal(float(vectors.at<double>(2, 0)), float(vectors.at<double>(2, 1)), float(vectors.at<double>(2, 2)));
        if (normal.dot(m_view[i] - p) < 0)
            normal = -normal;
        m_normal[i] = normal;
    }
}

PointCloud::Bounds PointCloud::bounds() const {
    Bounds b;
    if (m_position.empty())
        return b;
    // Trim stray points so that one outlier does not shrink the view, and
    // leave out a base that is hidden anyway.
    std::vector<uint32_t> shown;
    for (uint32_t i = 0; i < m_position.size(); ++i)
        if (!m_base || m_base->height(m_position[i]) >= BaseClearance)
            shown.push_back(i);
    if (shown.empty())
        return b;
    std::vector<float> axis(shown.size());
    const size_t lo = shown.size() / 200, hi = shown.size() - 1 - lo;
    for (int a = 0; a < 3; ++a) {
        for (size_t i = 0; i < shown.size(); ++i)
            axis[i] = m_position[shown[i]][a];
        std::nth_element(axis.begin(), axis.begin() + lo, axis.end());
        b.min[a] = axis[lo];
        std::nth_element(axis.begin(), axis.begin() + hi, axis.end());
        b.max[a] = axis[hi];
    }
    b.centre = (b.min + b.max) * 0.5f;
    b.radius = float(cv::norm(b.max - b.min)) * 0.5f;
    return b;
}

size_t PointCloud::savePly(const std::string &path, int minSupport) const {
    size_t count = 0;
    for (size_t i = 0; i < m_position.size(); ++i)
        count += kept(i, minSupport);

    QSaveFile file(QString::fromStdString(path));
    if (!file.open(QIODevice::WriteOnly))
        throw std::runtime_error("cannot write " + path);
    char header[512];
    const int length = std::snprintf(header, sizeof header,
                                     "ply\nformat binary_little_endian 1.0\ncomment omascan3d, millimetres\n"
                                     "element vertex %zu\n"
                                     "property float x\nproperty float y\nproperty float z\n"
                                     "property float nx\nproperty float ny\nproperty float nz\n"
                                     "property uchar red\nproperty uchar green\nproperty uchar blue\n"
                                     "end_header\n",
                                     count);
    file.write(header, length);
#pragma pack(push, 1)
    struct Vertex {
        float p[3], n[3];
        uint8_t c[3];
    };
#pragma pack(pop)
    std::vector<Vertex> block;
    block.reserve(65536);
    auto flush = [&] {
        file.write(reinterpret_cast<const char *>(block.data()), qint64(block.size() * sizeof(Vertex)));
        block.clear();
    };
    for (size_t i = 0; i < m_position.size(); ++i) {
        if (!kept(i, minSupport))
            continue;
        const uint8_t grey = uint8_t(std::clamp(60 + m_strength[i], 0, 255));
        block.push_back({{m_position[i][0], m_position[i][1], m_position[i][2]},
                         {m_normal[i][0], m_normal[i][1], m_normal[i][2]},
                         {grey, grey, grey}});
        if (block.size() == block.capacity())
            flush();
    }
    flush();
    if (!file.commit())
        throw std::runtime_error("cannot write " + path);
    return count;
}

}  // namespace raptor
