#include "calibration.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "protocol.h"

namespace raptor {

namespace {

// Flash sections: type tag and address, from the vendor SDK's section table.
constexpr uint32_t LineLaserType = 0x46447311, LineLaserAddress = 0x200000;
constexpr uint32_t LightPlaneType = 0x46447314, LightPlaneAddress = 0x211000;
constexpr size_t HeaderSize = 48;

template <typename T> T at(const std::vector<uint8_t> &data, size_t offset) {
    T value{};
    if (offset + sizeof(T) <= data.size())
        std::memcpy(&value, data.data() + offset, sizeof(T));
    return value;
}

std::vector<uint8_t> section(Device &device, uint32_t type, uint32_t address, uint32_t *timestamp = nullptr) {
    const auto header = device.flash(address, HeaderSize);
    const uint32_t size = at<uint32_t>(header, 8);
    if (at<uint32_t>(header, 0) != type || at<uint32_t>(header, 12) != address || size == 0 || size > 0x100000)
        throw std::runtime_error("the scanner holds no factory calibration; calibrate it with the vendor software first");
    if (timestamp)
        *timestamp = at<uint32_t>(header, 20);
    return device.flash(address + HeaderSize, size);
}

CameraModel camera(const std::vector<uint8_t> &entry, size_t offset) {
    CameraModel model;
    const float fx = at<float>(entry, offset), fy = at<float>(entry, offset + 4);
    const float cx = at<float>(entry, offset + 8), cy = at<float>(entry, offset + 12);
    model.K = cv::Matx33d(fx, 0, cx, 0, fy, cy, 0, 0, 1);
    model.size = cv::Size(at<uint16_t>(entry, offset + 16), at<uint16_t>(entry, offset + 18));
    float d[8];
    for (int i = 0; i < 8; ++i)
        d[i] = at<float>(entry, offset + 20 + 4 * i);
    // Stored as k1 k2 k3 k4 k5 k6 p1 p2.
    model.D = {d[0], d[1], d[6], d[7], d[2], d[3], d[4], d[5]};
    return model;
}

QJsonArray array(const double *values, int count) {
    QJsonArray out;
    for (int i = 0; i < count; ++i)
        out.append(values[i]);
    return out;
}

QJsonArray matrix(const cv::Matx33d &m) {
    QJsonArray rows;
    for (int r = 0; r < 3; ++r)
        rows.append(array(&m(r, 0), 3));
    return rows;
}

cv::Matx33d matrix(const QJsonValue &value) {
    cv::Matx33d m;
    const auto rows = value.toArray();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            m(r, c) = rows.at(r).toArray().at(c).toDouble();
    return m;
}

cv::Vec3d vector(const QJsonValue &value) {
    const auto a = value.toArray();
    return {a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble()};
}

std::vector<double> numbers(const QJsonValue &value) {
    std::vector<double> out;
    for (const auto &v : value.toArray())
        out.push_back(v.toDouble());
    return out;
}

}  // namespace

const StereoCalibration &Calibration::find(const std::string &name, int width) const {
    for (const auto &s : stereo)
        if (s.name == name && s.left.size.width == width)
            return s;
    throw std::runtime_error("no factory calibration for " + name + " at " + std::to_string(width) + " px");
}

// The stored planes share one emitter: x - b y - c z = d holds there for every
// line, which gives its x and z (its height is not observable and taken as 0).
// The flat central line's normal is the common cone axis, and each line's
// angle to it its cone angle.
std::vector<Cone> Calibration::parallelCones() const {
    const int n = int(planes.size());
    if (n < 3)
        return {};
    cv::Mat A(n, 2, CV_64F), rhs(n, 1, CV_64F);
    for (int i = 0; i < n; ++i) {
        A.at<double>(i, 0) = 1;
        A.at<double>(i, 1) = -planes[i][2];
        rhs.at<double>(i) = planes[i][3];
    }
    cv::Mat solution;
    cv::solve(A, rhs, solution, cv::DECOMP_SVD);
    const cv::Vec3d apex(solution.at<double>(0), 0, solution.at<double>(1));

    std::vector<cv::Vec3d> normals;
    int middle = 0;
    for (int i = 0; i < n; ++i) {
        normals.push_back(cv::normalize(cv::Vec3d(1, -planes[i][1], -planes[i][2])));
        if (std::abs(planes[i][0]) < std::abs(planes[middle][0]))
            middle = i;
    }
    const cv::Vec3d axis = normals[middle];
    // The direction every plane contains: the null space of the normals.
    cv::Mat N(n, 3, CV_64F);
    for (int i = 0; i < n; ++i)
        for (int c = 0; c < 3; ++c)
            N.at<double>(i, c) = normals[i][c];
    cv::SVD svd(N, cv::SVD::FULL_UV);
    const cv::Vec3d fan(svd.vt.at<double>(2, 0), svd.vt.at<double>(2, 1), svd.vt.at<double>(2, 2));

    std::vector<Cone> out;
    for (int i = 0; i < n; ++i) {
        const double s = std::clamp(normals[i].cross(axis).dot(fan), -1.0, 1.0);
        out.push_back({apex, axis, 90.0 - std::asin(s) * 180.0 / CV_PI});
    }
    return out;
}

std::vector<Cone> Calibration::crossCones(int family) const {
    const size_t half = cones.size() / 2;
    return family == 0 ? std::vector<Cone>(cones.begin(), cones.begin() + half)
                       : std::vector<Cone>(cones.begin() + half, cones.end());
}

Calibration Calibration::fromDevice(Device &device) {
    Calibration c;
    const auto lines = section(device, LineLaserType, LineLaserAddress, &c.timestamp);
    const uint32_t count = at<uint32_t>(lines, 4), size = at<uint32_t>(lines, 8);
    for (uint32_t k = 0; k < count && 12 + (k + 1) * size <= lines.size(); ++k) {
        const std::vector<uint8_t> e(lines.begin() + 12 + k * size, lines.begin() + 12 + (k + 1) * size);
        StereoCalibration s;
        s.name = std::memcmp(e.data() + 16, "CROSS", 5) == 0 ? "CROSS_LAS_L_SCAN" : "LAS_L_SCAN";
        s.left = camera(e, 44);
        s.right = camera(e, 96);
        s.color = camera(e, 148);
        for (int i = 0; i < 9; ++i)
            s.R.val[i] = at<float>(e, 200 + 4 * i);
        for (int i = 0; i < 3; ++i)
            s.T[i] = at<float>(e, 236 + 4 * i);
        for (int i = 0; i < 9; ++i)
            s.Rc.val[i] = at<float>(e, 248 + 4 * i);
        for (int i = 0; i < 3; ++i)
            s.Tc[i] = at<float>(e, 284 + 4 * i);
        c.stereo.push_back(s);
    }

    const auto light = section(device, LightPlaneType, LightPlaneAddress);
    const uint32_t entry = at<uint32_t>(light, 8);
    for (size_t offset = 12; offset + 40 <= std::min<size_t>(light.size(), 12 + entry); offset += 40) {
        float v[10];
        bool any = false, tail = false;
        for (int i = 0; i < 10; ++i) {
            v[i] = at<float>(light, offset + 4 * i);
            any |= v[i] != 0;
            tail |= i >= 4 && v[i] != 0;
        }
        if (!any)
            continue;
        if (tail)  // apex, axis, half-angle, 0, 0, fit error
            c.cones.push_back({{v[0], v[1], v[2]}, {v[3], v[4], v[5]}, v[6]});
        else
            c.planes.push_back({v[0], v[1], v[2], v[3]});
    }
    if (c.stereo.empty() || c.planes.empty() || c.cones.empty())
        throw std::runtime_error("the scanner's factory calibration is incomplete");
    return c;
}

// The JSON layout matches the prototype's, so recordings made by either load in both.
Calibration Calibration::fromJson(const std::string &path) {
    QFile file(QString::fromStdString(path));
    if (!file.open(QIODevice::ReadOnly))
        throw std::runtime_error("cannot read " + path);
    const auto root = QJsonDocument::fromJson(file.readAll()).object();
    Calibration c;
    c.timestamp = uint32_t(root.value("timestamp").toDouble());
    for (const auto &value : root.value("stereo").toArray()) {
        const auto o = value.toObject();
        StereoCalibration s;
        s.name = o.value("name").toString().toStdString();
        const auto size = o.value("size").toArray(), colorSize = o.value("color_size").toArray();
        s.left.K = matrix(o.value("Kl"));
        s.left.D = numbers(o.value("Dl"));
        s.right.K = matrix(o.value("Kr"));
        s.right.D = numbers(o.value("Dr"));
        s.color.K = matrix(o.value("Kc"));
        s.color.D = numbers(o.value("Dc"));
        s.left.size = s.right.size = cv::Size(size.at(0).toInt(), size.at(1).toInt());
        s.color.size = cv::Size(colorSize.at(0).toInt(), colorSize.at(1).toInt());
        s.R = matrix(o.value("R"));
        s.T = vector(o.value("T"));
        s.Rc = matrix(o.value("Rc"));
        s.Tc = vector(o.value("Tc"));
        c.stereo.push_back(s);
    }
    for (const auto &value : root.value("planes").toArray()) {
        const auto a = value.toArray();
        c.planes.push_back({a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble(), a.at(3).toDouble()});
    }
    for (const auto &value : root.value("cones").toArray()) {
        const auto a = value.toArray();
        c.cones.push_back({{a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble()},
                           {a.at(3).toDouble(), a.at(4).toDouble(), a.at(5).toDouble()},
                           a.at(6).toDouble()});
    }
    if (c.stereo.empty())
        throw std::runtime_error(path + " holds no calibration");
    return c;
}

void Calibration::saveJson(const std::string &path) const {
    QJsonObject root;
    root["timestamp"] = double(timestamp);
    QJsonArray stereoArray;
    for (const auto &s : stereo) {
        QJsonObject o;
        o["name"] = QString::fromStdString(s.name);
        o["size"] = QJsonArray{s.left.size.width, s.left.size.height};
        o["color_size"] = QJsonArray{s.color.size.width, s.color.size.height};
        o["Kl"] = matrix(s.left.K);
        o["Dl"] = array(s.left.D.data(), int(s.left.D.size()));
        o["Kr"] = matrix(s.right.K);
        o["Dr"] = array(s.right.D.data(), int(s.right.D.size()));
        o["Kc"] = matrix(s.color.K);
        o["Dc"] = array(s.color.D.data(), int(s.color.D.size()));
        o["R"] = matrix(s.R);
        o["T"] = array(s.T.val, 3);
        o["Rc"] = matrix(s.Rc);
        o["Tc"] = array(s.Tc.val, 3);
        stereoArray.append(o);
    }
    root["stereo"] = stereoArray;
    QJsonArray planeArray, coneArray;
    for (const auto &p : planes)
        planeArray.append(array(p.data(), 4));
    for (const auto &k : cones) {
        const double v[7] = {k.apex[0], k.apex[1], k.apex[2], k.axis[0], k.axis[1], k.axis[2], k.halfAngle};
        coneArray.append(array(v, 7));
    }
    root["planes"] = planeArray;
    root["cones"] = coneArray;

    QSaveFile file(QString::fromStdString(path));
    if (!file.open(QIODevice::WriteOnly) || file.write(QJsonDocument(root).toJson()) < 0 || !file.commit())
        throw std::runtime_error("cannot write " + path);
}

Rectifier::Rectifier(const StereoCalibration &calibration) : m_calibration(calibration) {
    cv::Mat R1, R2, P1, P2, Q;
    cv::stereoRectify(cv::Mat(calibration.left.K), calibration.left.D, cv::Mat(calibration.right.K),
                      calibration.right.D, calibration.left.size, cv::Mat(calibration.R),
                      cv::Mat(calibration.T), R1, R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, -1);
    m_R1 = cv::Matx33d(R1.ptr<double>());
    m_R2 = cv::Matx33d(R2.ptr<double>());
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            m_P1(r, c) = P1.at<double>(r, c);
            m_P2(r, c) = P2.at<double>(r, c);
        }
    m_f = P1.at<double>(0, 0);
    m_cx1 = P1.at<double>(0, 2);
    m_cy = P1.at<double>(1, 2);
    m_cx2 = P2.at<double>(0, 2);
    m_B = -P2.at<double>(0, 3) / m_f;
    m_M = m_R2 * calibration.R;
    m_t = m_R2 * calibration.T;
}

void Rectifier::rays(const std::vector<cv::Point2f> &pixels, std::vector<cv::Vec3d> &out) const {
    out.clear();
    if (pixels.empty())
        return;
    std::vector<cv::Point2f> normalized;
    cv::undistortPoints(pixels, normalized, m_calibration.left.K, m_calibration.left.D);
    out.reserve(pixels.size());
    for (const auto &p : normalized)
        out.emplace_back(p.x, p.y, 1.0);
}

void Rectifier::rectify(const std::vector<cv::Point2f> &pixels, bool right, std::vector<cv::Point2d> &out) const {
    out.clear();
    if (pixels.empty())
        return;
    // undistortPoints works in single precision; do the final projection in
    // double so sub-pixel columns survive at x ~ 1900.
    const auto &camera = right ? m_calibration.right : m_calibration.left;
    const auto &R = right ? m_R2 : m_R1;
    const double cx = right ? m_cx2 : m_cx1;
    std::vector<cv::Point2f> normalized;
    cv::undistortPoints(pixels, normalized, camera.K, camera.D);
    out.reserve(pixels.size());
    for (const auto &p : normalized) {
        const cv::Vec3d v = R * cv::Vec3d(p.x, p.y, 1.0);
        out.emplace_back(m_f * v[0] / v[2] + cx, m_f * v[1] / v[2] + m_cy);
    }
}

cv::Point2d Rectifier::projectRight(const cv::Vec3d &point) const {
    const cv::Vec3d v = m_M * point + m_t;
    return {m_f * v[0] / v[2] + m_cx2, m_f * v[1] / v[2] + m_cy};
}

cv::Vec3d Rectifier::triangulate(const cv::Point2d &left, double rightX) const {
    const double disparity = (left.x - m_cx1) - (rightX - m_cx2);
    const double z = m_f * m_B / disparity;
    const cv::Vec3d rectified((left.x - m_cx1) * z / m_f, (left.y - m_cy) * z / m_f, z);
    return m_R1.t() * rectified;
}

}  // namespace raptor
