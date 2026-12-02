#pragma once

// The scanner's factory calibration, read from its flash, and the stereo
// geometry derived from it. Units are millimetres; the left camera frame is
// the reference.

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace raptor {

class Device;

struct CameraModel {
    cv::Matx33d K = cv::Matx33d::eye();
    std::vector<double> D;  // OpenCV order: k1 k2 p1 p2 k3 k4 k5 k6
    cv::Size size;
};

struct StereoCalibration {
    std::string name;  // "LAS_L_SCAN" (parallel lines) or "CROSS_LAS_L_SCAN"
    CameraModel left, right, color;
    cv::Matx33d R = cv::Matx33d::eye();  // X_right = R * X_left + T
    cv::Vec3d T;
    cv::Matx33d Rc = cv::Matx33d::eye();  // X_color = Rc * X_left + Tc
    cv::Vec3d Tc;
};

// One laser line: the light leaves the emitter as a cone around `axis`.
struct Cone {
    cv::Vec3d apex;
    cv::Vec3d axis;  // unit
    double halfAngle = 90;  // degrees
};

struct Calibration {
    uint32_t timestamp = 0;
    std::vector<StereoCalibration> stereo;
    std::vector<std::array<double, 4>> planes;  // x = a y^2 + b y + c z + d, the 7 parallel lines
    std::vector<Cone> cones;                    // the two cross families, 11 lines each

    const StereoCalibration &find(const std::string &name, int width) const;
    std::vector<Cone> parallelCones() const;
    std::vector<Cone> crossCones(int family) const;

    static Calibration fromDevice(Device &device);
    static Calibration fromJson(const std::string &path);
    void saveJson(const std::string &path) const;
};

// Rectified stereo geometry: after rectification a point sits on the same row
// in both images and its depth follows from the column difference alone.
class Rectifier {
public:
    explicit Rectifier(const StereoCalibration &calibration);

    // Pixel coordinates -> unit-depth rays in the left camera frame.
    void rays(const std::vector<cv::Point2f> &pixels, std::vector<cv::Vec3d> &out) const;
    // Pixel coordinates -> rectified pixel coordinates of that camera.
    void rectify(const std::vector<cv::Point2f> &pixels, bool right, std::vector<cv::Point2d> &out) const;
    // A point in the left camera frame -> rectified right pixel coordinates.
    cv::Point2d projectRight(const cv::Vec3d &point) const;
    // A rectified left pixel and its right column -> point in the left camera frame.
    cv::Vec3d triangulate(const cv::Point2d &left, double rightX) const;

    double focal() const { return m_f; }
    double baseline() const { return m_B; }
    const StereoCalibration &calibration() const { return m_calibration; }

private:
    StereoCalibration m_calibration;
    cv::Matx33d m_R1, m_R2, m_P1, m_P2, m_M;
    cv::Vec3d m_t;
    double m_f = 0, m_cx1 = 0, m_cx2 = 0, m_cy = 0, m_B = 0;
};

}  // namespace raptor
