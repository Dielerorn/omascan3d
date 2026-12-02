#pragma once

// Laser-line frame pair -> 3D points.
//
// A frame shows one family of near-parallel laser lines. The calibrated cone
// of each line is only used to decide which line a pixel belongs to: a left
// peak is intersected with every candidate cone, the hit is projected into
// the right image, and the candidate survives when a right peak really is
// there. The coordinate itself comes from stereo triangulation of the matched
// peaks, so drift in where the lasers point does not reach the result.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "calibration.h"

namespace raptor {

// Sub-pixel line centres along image rows, sorted by row then column.
struct Peaks {
    std::vector<int> row;
    std::vector<float> x, strength;
    size_t size() const { return row.size(); }
};

// `contrast` is how far, as a fraction of its own height, a peak's brightness
// must fall within a few pixels either side. A laser line always does; the
// broad glare a glossy surface throws back does not. Zero accepts everything.
Peaks findPeaks(const cv::Mat &image, float threshold = 24, float black = 16, float contrast = 0);

// Peaks joined row to row into the line segments they trace.
struct Chains {
    std::vector<int> next, prev, id;
    int count = 0;
    double slant = 0;  // mean column step per row over all links
};

Chains linkRows(const Peaks &peaks, int rows, float tolerance = 2);

struct LaserFamily {
    std::string name;
    std::vector<Cone> cones;
    std::vector<Cone> factory;
    bool refined = false;

    LaserFamily() = default;
    LaserFamily(std::string name, std::vector<Cone> cones)
        : name(std::move(name)), cones(cones), factory(std::move(cones)) {}
};

struct LaserFrame {
    std::vector<cv::Vec3f> points;  // left camera frame, millimetres
    std::vector<uint8_t> line;      // index of the laser line within its family
    std::vector<uint8_t> strength;
    std::vector<cv::Point2f> pixels;
    int leftPeaks = 0, rightPeaks = 0;
    double slant = 0;
    double residual = 0;  // median distance between stereo and the cone, mm
};

class LaserTriangulator {
public:
    explicit LaserTriangulator(const StereoCalibration &calibration);

    const Rectifier &rectifier() const { return m_rectifier; }

    LaserFrame triangulate(const Peaks &left, const Peaks &right, int rows, LaserFamily &family, bool refine = true) const;

    double minDepth = 120, maxDepth = 900;  // millimetres
    double matchRadius = 2.5, coarseRadius = 7;  // pixels
    int minChain = 12;
    double maxResidual = 1.5;  // millimetres from the calibrated cone

private:
    Rectifier m_rectifier;
};

// Distance along a ray (unit depth, from the left camera) to a cone, or NaN.
double intersect(const cv::Vec3d &ray, const Cone &cone);

}  // namespace raptor
