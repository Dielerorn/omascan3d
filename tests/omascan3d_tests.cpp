#include <cmath>
#include <functional>
#include <map>

#include <QDir>
#include <QFile>
#include <QTemporaryDir>
#include <QtTest>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "backend.h"
#include "calibration.h"
#include "cloud.h"
#include "filepicker.h"
#include "laser.h"
#include "markers.h"
#include "mesh.h"
#include "repair.h"
#include "theme.h"
#include "translator.h"

using namespace raptor;

namespace {

// A stereo pair shaped like the scanner's: 131 mm apart, toed in by 20 degrees.
StereoCalibration sampleStereo() {
    StereoCalibration s;
    s.name = "CROSS_LAS_L_SCAN";
    s.left.K = cv::Matx33d(2096, 0, 964, 0, 2096, 613, 0, 0, 1);
    s.right.K = cv::Matx33d(2090, 0, 970, 0, 2090, 581, 0, 0, 1);
    s.left.D = {-0.066, 0.106, -0.0001, 0.0006, -0.009, 0, 0, 0};
    s.right.D = {-0.074, 0.182, 0.0001, 0.0006, -0.19, 0, 0, 0};
    s.left.size = s.right.size = cv::Size(1920, 1200);
    cv::Mat R;
    cv::Rodrigues(cv::Vec3d(0, 0.351, 0), R);
    s.R = cv::Matx33d(R.ptr<double>());
    s.T = cv::Vec3d(-129.5, 0.45, 22.7);
    return s;
}

cv::Point2f project(const CameraModel &camera, const cv::Vec3d &point) {
    std::vector<cv::Point2d> out;
    cv::projectPoints(std::vector<cv::Point3d>{cv::Point3d(point)}, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), camera.K,
                      camera.D, out);
    return cv::Point2f(float(out[0].x), float(out[0].y));
}

// Eleven cones fanned about a common emitter, like one cross family.
std::vector<Cone> sampleCones() {
    std::vector<Cone> cones;
    const cv::Vec3d axis = cv::normalize(cv::Vec3d(0.97, 0.12, 0.21));
    for (int k = 0; k < 11; ++k)
        cones.push_back({{53, 2, 8}, axis, 76 + 2.6 * k});
    return cones;
}

// A bowl standing on a board, as the scanner would deliver it: outer wall,
// inner wall, floor, rim and the board around it. `radius` gives the outer
// wall at an angle and a height; `broken` says where the wall is missing.
// In scan coordinates up is -z, as when the scanner looks down at a table.
struct Bowl {
    std::function<float(float, float)> radius;
    std::function<bool(float, float)> broken;
    float wall = 5, height = 50;
    cv::Vec3f foot{0, 0, 300};

    cv::Vec3f at(float r, float theta, float z) const {
        return foot + cv::Vec3f(r * std::cos(theta), r * std::sin(theta), -z);
    }

    PointCloud scan() const {
        PointCloud cloud(0.2f);
        const float pitch = 0.4f;
        // Each part is "seen" from a place that faces it, three frames running.
        auto add = [&](const std::vector<cv::Vec3f> &points, const cv::Vec3f &viewpoint) {
            const std::vector<uint8_t> strength(points.size(), 120);
            for (uint32_t frame = 0; frame < 3; ++frame)
                cloud.add(points, strength, frame, viewpoint);
        };
        const int sectors = 12;
        for (int s = 0; s < sectors; ++s) {
            const float from = float(2 * CV_PI) * s / sectors, to = float(2 * CV_PI) * (s + 1) / sectors;
            std::vector<cv::Vec3f> outside;
            for (float z = 1.2f; z <= height; z += pitch)
                for (float theta = from; theta < to; theta += pitch / radius(theta, z))
                    if (!broken(theta, z))
                        outside.push_back(at(radius(theta, z), theta, z));
            add(outside, at(220, 0.5f * (from + to), 140));
        }
        std::vector<cv::Vec3f> inside;
        for (float z = wall; z <= height; z += pitch)
            for (float theta = 0; theta < float(2 * CV_PI); theta += pitch / (radius(theta, z) - wall))
                if (!broken(theta, z))
                    inside.push_back(at(radius(theta, z) - wall, theta, z));
        for (float y = -80; y <= 80; y += pitch)
            for (float x = -80; x <= 80; x += pitch) {
                const float r = std::hypot(x, y), theta = std::atan2(y, x) < 0 ? std::atan2(y, x) + float(2 * CV_PI) : std::atan2(y, x);
                if (r < radius(theta, wall) - wall)
                    inside.push_back(at(r, theta, wall));                          // the floor
                else if (r > radius(theta, 0) + 2 && r < 78)
                    inside.push_back(at(r, theta, 0));                             // the board
            }
        for (float theta = 0; theta < float(2 * CV_PI); theta += pitch / radius(theta, height))
            for (float r = radius(theta, height) - wall; r <= radius(theta, height); r += pitch)
                if (!broken(theta, height))
                    inside.push_back(at(r, theta, height));                        // the rim
        add(inside, at(0, 0, 260));
        cloud.estimateNormals();
        return cloud;
    }

    // Checks a rebuilt piece: a closed solid, inside the break, on the wall.
    void verify(const Piece &piece, double faceTolerance, QString *why) const {
        const Mesh &mesh = piece.mesh;
        std::map<std::pair<uint32_t, uint32_t>, int> uses;
        for (const auto &t : mesh.triangles)
            for (int k = 0; k < 3; ++k)
                ++uses[{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}];
        for (const auto &[edge, n] : uses)
            if (n != 2) {
                *why = QString("an edge is used %1 times: the piece is not closed").arg(n);
                return;
            }
        const size_t half = mesh.vertices.size() / 2;
        double worst = 0;
        QString where;
        for (size_t i = 0; i < mesh.vertices.size(); ++i) {
            const cv::Vec3f d = mesh.vertices[i] - foot;
            const float z = -d[2], r = std::hypot(d[0], d[1]);
            float theta = std::atan2(d[1], d[0]);
            if (theta < 0)
                theta += float(2 * CV_PI);
            if (!broken(theta, std::min(z, height))) {
                *why = QString("a %3 corner at angle %1, height %2, radius %4 is outside the break").arg(theta).arg(z).arg(i < half ? "outer" : "inner").arg(r);
                return;
            }
            if (z > height + 0.6f) {
                *why = QString("a corner at height %1 is above the rim").arg(z);
                return;
            }
            // The top of the piece is the rim: anywhere across the wall there.
            const float edge = radius(theta, std::min(z, height));
            if (z > height - 0.4f && i < half && r > edge - wall && r < edge)
                continue;
            const float face = edge - (i < half ? 0 : wall);
            // Right at the rim's corner the rebuilt wall may be rounded off
            // by up to a grid cell; everywhere else it has to sit on the wall.
            const double miss = std::abs(r - face) * (z > height - 1.5f ? faceTolerance / 1.2 : 1.0);
            if (miss > worst) {
                worst = miss;
                where = QString("%1 face at angle %2, height %3, radius %4 where the wall is at %5")
                            .arg(i < half ? "outer" : "inner").arg(theta).arg(z).arg(r).arg(face);
            }
        }
        if (worst > faceTolerance)
            *why = QString("a face is %1 mm off the wall: %2").arg(worst).arg(where);
    }
};

class FakePicker : public FilePicker {
public:
    void exportScan(const QUrl &url) override { asked = url; }
    QUrl asked;
};

void write(const QString &path, const QByteArray &contents) {
    QFile file(path);
    QVERIFY(file.open(QIODevice::WriteOnly));
    file.write(contents);
}

}  // namespace

class Omascan3DTests : public QObject {
    Q_OBJECT

private slots:
    // --- geometry ---

    void rayMeetsAFlatCone() {
        // A 90 degree cone is the plane through the apex across the axis.
        const Cone plane{{50, 0, 0}, {1, 0, 0}, 90};
        const double t = intersect(cv::Vec3d(0.1, 0.02, 1), plane);
        QVERIFY(std::abs(t - 500) < 1e-6);
        QVERIFY(std::isnan(intersect(cv::Vec3d(-0.1, 0, 1), plane)));
    }

    void rayMeetsACone() {
        const Cone cone{{53, 2, 8}, cv::normalize(cv::Vec3d(0.97, 0.12, 0.21)), 80};
        const cv::Vec3d ray(0.05, -0.1, 1);
        const double t = intersect(ray, cone);
        QVERIFY(t > 0);
        const cv::Vec3d w = ray * t - cone.apex;
        const double angle = std::acos(w.dot(cone.axis) / cv::norm(w)) * 180 / CV_PI;
        QVERIFY(std::abs(angle - 80) < 1e-6);
    }

    void parallelLinesShareOneEmitter() {
        // Planes through an emitter at x 65, z 8.5, fanned 3.4 degrees apart.
        Calibration c;
        for (int k = -3; k <= 3; ++k) {
            const double slope = std::tan((-10 + 3.4 * k) * CV_PI / 180);
            c.planes.push_back({1e-4 * k, 0.02, slope, 65 - slope * 8.5});
        }
        const auto cones = c.parallelCones();
        QCOMPARE(int(cones.size()), 7);
        QVERIFY(std::abs(cones[0].apex[0] - 65) < 1e-6);
        QVERIFY(std::abs(cones[0].apex[2] - 8.5) < 1e-6);
        QVERIFY(std::abs(cones[3].halfAngle - 90) < 1e-9);
        for (int k = 0; k + 1 < 7; ++k)
            QVERIFY(std::abs(std::abs(cones[k + 1].halfAngle - cones[k].halfAngle) - 3.4) < 0.01);
    }

    void rectifiedStereoRecoversAPoint() {
        const StereoCalibration s = sampleStereo();
        const Rectifier rectifier(s);
        const cv::Vec3d point(40, -25, 310);
        std::vector<cv::Point2d> left, right;
        rectifier.rectify({project(s.left, point)}, false, left);
        rectifier.rectify({project(s.right, s.R * point + s.T)}, true, right);
        QVERIFY(std::abs(left[0].y - right[0].y) < 0.01);
        const cv::Vec3d back = rectifier.triangulate(left[0], right[0].x);
        QVERIFY(cv::norm(back - point) < 0.02);
        const cv::Point2d predicted = rectifier.projectRight(point);
        QVERIFY(std::abs(predicted.x - right[0].x) < 0.01);
    }

    // --- laser lines ---

    void peaksAreSubPixel() {
        cv::Mat image(40, 300, CV_8UC1, cv::Scalar(16));
        for (int r = 0; r < image.rows; ++r)
            for (int x = 0; x < image.cols; ++x)
                for (const double centre : {100.3 + 0.1 * r, 200.7})
                    image.at<uint8_t>(r, x) = uint8_t(std::min(255.0, image.at<uint8_t>(r, x) +
                                                      180 * std::exp(-(x - centre) * (x - centre) / (2 * 1.6 * 1.6))));
        const Peaks peaks = findPeaks(image);
        QCOMPARE(int(peaks.size()), 2 * image.rows);
        for (size_t i = 0; i < peaks.size(); i += 2) {
            QVERIFY(std::abs(peaks.x[i] - (100.3 + 0.1 * peaks.row[i])) < 0.08);
            QVERIFY(std::abs(peaks.x[i + 1] - 200.7) < 0.08);
        }
        const Chains chains = linkRows(peaks, image.rows);
        QCOMPARE(chains.count, 2);
        QVERIFY(chains.slant > 0);
    }

    void linesOnAPlaneAreLabelledAndMeasured() {
        // A tilted wall 300 mm away, lit by one cross family. For every image
        // row, find where each laser line shows up in each camera.
        const StereoCalibration s = sampleStereo();
        const cv::Vec3d normal = cv::normalize(cv::Vec3d(0.15, -0.1, -1));
        const double offset = -normal.dot(cv::Vec3d(0, 0, 300));
        const std::vector<Cone> cones = sampleCones();
        const cv::Matx33d Rt = s.R.t();
        auto wallPoint = [&](const CameraModel &camera, bool right, double x, double y) {
            std::vector<cv::Point2d> n;
            cv::undistortPoints(std::vector<cv::Point2d>{{x, y}}, n, camera.K, camera.D);
            cv::Vec3d origin(0, 0, 0), direction(n[0].x, n[0].y, 1);
            if (right) {
                origin = -(Rt * s.T);
                direction = Rt * direction;
            }
            const double t = -(normal.dot(origin) + offset) / normal.dot(direction);
            return origin + direction * t;
        };
        auto coneError = [&](const cv::Vec3d &p, const Cone &cone) {
            const cv::Vec3d w = p - cone.apex;
            return std::acos(w.dot(cone.axis) / cv::norm(w)) * 180 / CV_PI - cone.halfAngle;
        };
        auto trace = [&](const CameraModel &camera, bool right) {
            Peaks peaks;
            for (int row = 300; row < 900; ++row) {
                std::vector<float> xs;
                for (const auto &cone : cones) {
                    // The cone angle falls steadily across the image: bisect.
                    double lo = 5, hi = 1915;
                    double flo = coneError(wallPoint(camera, right, lo, row), cone);
                    const double fhi = coneError(wallPoint(camera, right, hi, row), cone);
                    if (flo * fhi > 0)
                        continue;
                    for (int i = 0; i < 50; ++i) {
                        const double mid = (lo + hi) / 2, fmid = coneError(wallPoint(camera, right, mid, row), cone);
                        if (flo * fmid <= 0)
                            hi = mid;
                        else
                            lo = mid, flo = fmid;
                    }
                    xs.push_back(float((lo + hi) / 2));
                }
                std::sort(xs.begin(), xs.end());
                for (const float x : xs) {
                    peaks.row.push_back(row);
                    peaks.x.push_back(x);
                    peaks.strength.push_back(150);
                }
            }
            return peaks;
        };
        const Peaks left = trace(s.left, false), right = trace(s.right, true);
        QVERIFY(left.size() > 4000);

        const LaserTriangulator triangulator(s);
        LaserFamily family("cross_a", cones);
        const LaserFrame frame = triangulator.triangulate(left, right, 1200, family, false);
        {
            std::vector<int> perLine(cones.size(), 0);
            for (const auto l : frame.line) ++perLine[l];
            QString detail = QString("left %1 right %2 matched %3 per line:").arg(left.size()).arg(right.size()).arg(frame.points.size());
            for (const int n : perLine) detail += QString(" %1").arg(n);
            QVERIFY2(frame.points.size() > 0.9 * left.size(), qPrintable(detail));
        }
        double worst = 0;
        for (size_t i = 0; i < frame.points.size(); ++i) {
            const cv::Vec3d p(frame.points[i]);
            worst = std::max(worst, std::abs(normal.dot(p) + offset));
            QVERIFY(std::abs(coneError(p, cones[frame.line[i]])) < 0.01);
        }
        QVERIFY2(worst < 0.03, qPrintable(QString("worst distance from the wall %1 mm").arg(worst)));
    }

    // --- markers ---

    void alignRecoversAMotion() {
        cv::Mat R;
        cv::Rodrigues(cv::Vec3d(0.2, -0.4, 0.1), R);
        const cv::Matx33d rotation(R.ptr<double>());
        const cv::Vec3d shift(12, -30, 7);
        const std::vector<cv::Vec3d> from{{0, 0, 300}, {40, 5, 310}, {-20, 35, 290}, {10, -40, 330}, {55, 30, 305}};
        std::vector<cv::Vec3d> to;
        for (const auto &p : from)
            to.push_back(rotation * p + shift);
        const Pose pose = align(from, to);
        QVERIFY(cv::norm(pose.R - rotation) < 1e-9);
        QVERIFY(cv::norm(pose.t - shift) < 1e-9);
    }

    void markersAreFound() {
        cv::Mat image(400, 600, CV_8UC1, cv::Scalar(18));
        cv::ellipse(image, cv::RotatedRect(cv::Point2f(150.4f, 120.6f), cv::Size2f(30, 22), 20), 255, -1, cv::LINE_AA);
        cv::circle(image, cv::Point(420, 300), 12, 255, -1, cv::LINE_AA);
        cv::line(image, cv::Point(300, 0), cv::Point(360, 399), 255, 3, cv::LINE_AA);  // a laser line, not a marker
        const auto blobs = detectMarkers(image);
        QCOMPARE(int(blobs.size()), 2);
        const Blob &first = blobs[0].x < blobs[1].x ? blobs[0] : blobs[1];
        QVERIFY(std::abs(first.x - 150.4) < 0.05 && std::abs(first.y - 120.6) < 0.05);
    }

    void aLaserLineAcrossAMarkerDoesNotMoveIt() {
        cv::Mat image(400, 600, CV_8UC1, cv::Scalar(18));
        cv::ellipse(image, cv::RotatedRect(cv::Point2f(150.4f, 120.6f), cv::Size2f(30, 22), 20), 255, -1, cv::LINE_AA);
        // Straight through the disc, off-centre, the way the scanner's lines sweep over the dots.
        cv::line(image, cv::Point(118, 0), cv::Point(182, 260), 255, 3, cv::LINE_AA);
        const auto blobs = detectMarkers(image);
        QCOMPARE(int(blobs.size()), 1);
        QVERIFY2(std::abs(blobs[0].x - 150.4) < 0.15 && std::abs(blobs[0].y - 120.6) < 0.15,
                 qPrintable(QString("found %1 %2").arg(blobs[0].x).arg(blobs[0].y)));
    }

    void faintMarkersAreFoundByTheirRing() {
        // A dot under a thin film of scanning spray: it shines at 60 where a
        // clean one saturates, on a board at 24 over a sensor that reads 16
        // in the dark, with its black ring round it and a laser line across.
        auto scene = [](int disc, bool ring) {
            cv::Mat image(600, 800, CV_8UC1, cv::Scalar(24));
            image.rowRange(520, 600).setTo(16);
            if (ring)
                cv::ellipse(image, cv::RotatedRect(cv::Point2f(400.3f, 200.4f), cv::Size2f(84, 36), 0), 18, -1, cv::LINE_AA);
            cv::ellipse(image, cv::RotatedRect(cv::Point2f(400.3f, 200.4f), cv::Size2f(56, 24), 0), disc, -1, cv::LINE_AA);
            cv::line(image, cv::Point(340, 0), cv::Point(470, 519), 255, 3, cv::LINE_AA);
            return image;
        };
        const auto faint = detectMarkers(scene(60, true));
        QCOMPARE(int(faint.size()), 1);
        QVERIFY2(std::abs(faint[0].x - 400.3) < 0.2 && std::abs(faint[0].y - 200.4) < 0.2,
                 qPrintable(QString("found %1 %2").arg(faint[0].x).arg(faint[0].y)));
        // It is no dull dot, then.
        QVERIFY(detectDullMarkers(scene(60, true)).empty());
        // The same glow with no ring round it is a glint, not a marker.
        QVERIFY(detectMarkers(scene(60, false)).empty());
        // And a bright disc needs no ring, as before.
        QCOMPARE(int(detectMarkers(scene(255, false)).size()), 1);
    }

    void dullMarkersAreNoticed() {
        // A board the ring light shows at 24, over a sensor that reads 16 in
        // the dark, and on it a dot seen from the side with a laser line
        // across: a black ring around a middle that is either no brighter
        // than the board (coated with scanning spray) or shining.
        auto board = [] {
            cv::Mat image(600, 800, CV_8UC1, cv::Scalar(24));
            image.rowRange(520, 600).setTo(16);
            cv::ellipse(image, cv::RotatedRect(cv::Point2f(400, 200), cv::Size2f(84, 36), 0), 18, -1, cv::LINE_AA);
            return image;
        };
        auto scene = [&](int middle, int lineWidth) {
            cv::Mat image = board();
            cv::ellipse(image, cv::RotatedRect(cv::Point2f(400, 200), cv::Size2f(56, 24), 0), middle, -1, cv::LINE_AA);
            cv::line(image, cv::Point(340, 0), cv::Point(470, 519), 255, lineWidth, cv::LINE_AA);
            return image;
        };
        // Against so little contrast a line's glow counts as well: it is broad.
        for (const int lineWidth : {3, 5}) {
            const auto dull = detectDullMarkers(scene(23, lineWidth));
            QCOMPARE(int(dull.size()), 1);
            QVERIFY2(std::abs(dull[0].x - 400) < 3 && std::abs(dull[0].y - 200) < 3,
                     qPrintable(QString("found %1 %2").arg(dull[0].x).arg(dull[0].y)));
            QVERIFY(detectMarkers(scene(23, lineWidth)).empty());
        }

        // Wiped clean it shines: a marker again, and not a dull one.
        QVERIFY(detectDullMarkers(scene(255, 5)).empty());
        QCOMPARE(int(detectMarkers(scene(255, 3)).size()), 1);

        // A dark patch with nothing lit in its middle is not a dot at all.
        QVERIFY(detectDullMarkers(board()).empty());
    }

    void trackerFollowsRelocalisesAndGrows() {
        const std::vector<cv::Vec3d> world{{0, 0, 300},  {41, 6, 312},   {-23, 37, 291}, {12, -44, 333},
                                           {57, 29, 306}, {-48, -18, 322}, {30, 61, 298}};
        auto seenFrom = [&](const cv::Vec3d &rvec, const cv::Vec3d &shift, size_t count) {
            cv::Mat R;
            cv::Rodrigues(rvec, R);
            const cv::Matx33d rotation(R.ptr<double>());
            std::vector<Marker> markers;
            for (size_t i = 0; i < count; ++i)
                markers.push_back({rotation.t() * (world[i] - shift), {}, 3});
            return markers;
        };
        MarkerTracker tracker;
        QVERIFY(!tracker.track(seenFrom({0, 0, 0}, {0, 0, 0}, 3)).tracked);  // four are needed to begin
        QVERIFY(tracker.track(seenFrom({0, 0, 0}, {0, 0, 0}, 5)).tracked);
        QCOMPARE(int(tracker.map().size()), 5);

        // A small step is followed from the last pose, and a new marker joins.
        TrackResult step = tracker.track(seenFrom({0.004, -0.003, 0.002}, {1.5, -1, 0.8}, 6));
        QVERIFY(step.tracked && !step.relocalised);
        QCOMPARE(step.matched, 5);
        QVERIFY(std::abs(step.pose.t[0] - 1.5) < 1e-6);
        QCOMPARE(int(tracker.map().size()), 6);

        // A jump far beyond the prediction radius is found by the pattern.
        TrackResult jump = tracker.track(seenFrom({0.3, -0.5, 0.2}, {60, -35, 20}, 6));
        QVERIFY(jump.tracked && jump.relocalised);
        QCOMPARE(jump.matched, 6);
        QVERIFY(jump.rms < 1e-6);
        QVERIFY(std::abs(jump.pose.t[0] - 60) < 1e-6);

        tracker.reset();
        QVERIFY(tracker.map().empty());
    }

    // --- the scan ---

    void cloudMergesRepeatedPoints() {
        PointCloud cloud(0.2f);
        const std::vector<cv::Vec3f> points{{10.01f, 5.02f, 300.03f}, {10.05f, 5.04f, 300.09f}, {40, 5, 300}};
        cloud.add(points, {200, 100, 50}, 0, {0, 0, 0});
        QCOMPARE(int(cloud.size()), 2);  // the first two share a voxel
        QVERIFY(std::abs(cloud.positions()[0][0] - 10.03f) < 1e-4);
        cloud.add({{40.01f, 5.01f, 300.01f}}, {60}, 1, {0, 0, 0});
        QCOMPARE(int(cloud.size()), 2);
        QCOMPARE(int(cloud.frames()[1]), 2);
        QCOMPARE(int(cloud.frames()[0]), 1);
        QCOMPARE(cloud.support(1), 2);
        QCOMPARE(cloud.support(0), 1);
    }

    void cloudSavesOnlyConfirmedPoints() {
        PointCloud cloud(0.2f);
        std::vector<cv::Vec3f> wall;
        for (int y = 0; y < 30; ++y)
            for (int x = 0; x < 30; ++x)
                wall.emplace_back(x * 0.5f, y * 0.5f, 300.f);
        const std::vector<uint8_t> strength(wall.size(), 120);
        cloud.add(wall, strength, 0, {0, 0, 0});
        cloud.add(wall, strength, 1, {0, 0, 0});
        cloud.add({{500, 500, 500}}, {10}, 2, {0, 0, 0});  // seen once: noise
        cloud.estimateNormals(1.5f);
        QVERIFY(std::abs(std::abs(cloud.normals()[450][2]) - 1) < 1e-3);
        QVERIFY(cloud.normals()[450][2] < 0);  // facing the camera at the origin

        QTemporaryDir dir;
        const QString path = dir.filePath("scan.ply");
        QCOMPARE(int(cloud.savePly(path.toStdString(), 2)), 900);
        QFile file(path);
        QVERIFY(file.open(QIODevice::ReadOnly));
        const QByteArray data = file.readAll();
        QVERIFY(data.startsWith("ply\nformat binary_little_endian 1.0"));
        QVERIFY(data.contains("element vertex 900\n"));
        QCOMPARE(data.size() - data.indexOf("end_header\n") - 11, 900 * 27);
    }

    void theBaseIsFoundAndLeftOut() {
        // A dome standing on a board, scanned from above (the scanner sits at
        // smaller z than everything it sees).
        PointCloud cloud(0.2f);
        std::vector<cv::Vec3f> board, dome;
        for (float y = -60; y <= 60; y += 0.5f)
            for (float x = -60; x <= 60; x += 0.5f)
                if (x * x + y * y > 30 * 30)
                    board.emplace_back(x, y, 300.f + 0.05f * x);  // slightly tilted
        for (double v = -0.95; v <= 0.95; v += 0.01)
            for (double u = -0.95; u <= 0.95; u += 0.01)
                if (u * u + v * v < 0.9)
                    dome.emplace_back(float(30 * u), float(30 * v), 300.f - 30 * float(std::sqrt(1 - u * u - v * v)));
        for (uint32_t frame = 0; frame < 3; ++frame) {
            cloud.add(board, std::vector<uint8_t>(board.size(), 100), frame, {0, 0, 0});
            cloud.add(dome, std::vector<uint8_t>(dome.size(), 100), frame, {0, 0, 0});
        }
        const auto base = cloud.findBase(3);
        QVERIFY(base.has_value());
        QVERIFY(std::abs(base->height({0, 0, 300})) < 0.05);
        QVERIFY(base->height({0, 0, 280}) > 19);  // the dome's side is up
        const size_t all = cloud.savePly(QDir::temp().filePath("omascan3d-test-all.ply").toStdString());
        cloud.setBase(base);
        QTemporaryDir dir;
        const size_t rest = cloud.savePly(dir.filePath("dome.ply").toStdString());
        QFile::remove(QDir::temp().filePath("omascan3d-test-all.ply"));
        QVERIFY(rest > 20000 && rest < all / 2);  // the dome stays, the board goes
        for (size_t i = 0; i < cloud.size(); ++i)
            if (cloud.kept(i, 3))
                QVERIFY(cloud.positions()[i][2] < 299.5f);

        // The dome on its own has no base to find...
        PointCloud alone(0.2f);
        for (uint32_t frame = 0; frame < 3; ++frame)
            alone.add(dome, std::vector<uint8_t>(dome.size(), 100), frame, {0, 0, 0});
        QVERIFY(!alone.findBase(3).has_value());
        // ...and a flat top looked down on is a face of the object, not a base.
        PointCloud block(0.2f);
        std::vector<cv::Vec3f> top, sides;
        for (float y = -40; y <= 40; y += 0.5f)
            for (float x = -40; x <= 40; x += 0.5f)
                top.emplace_back(x, y, 300.f);
        for (float z = 300.5f; z <= 330; z += 0.5f)
            for (float x = -40; x <= 40; x += 0.5f)
                sides.emplace_back(x, 40.f, z);
        for (uint32_t frame = 0; frame < 3; ++frame) {
            block.add(top, std::vector<uint8_t>(top.size(), 100), frame, {0, 0, 0});
            block.add(sides, std::vector<uint8_t>(sides.size(), 100), frame, {0, 0, 0});
        }
        QVERIFY(!block.findBase(3).has_value());
    }

    void meshFollowsTheScannedSurface() {
        // The near side of a 30 mm ball, 300 mm away, as the scanner would see it.
        PointCloud cloud(0.2f);
        const cv::Vec3f centre(0, 0, 300);
        std::vector<cv::Vec3f> ball;
        for (double v = -0.9; v <= 0.9; v += 0.006)
            for (double u = -0.9; u <= 0.9; u += 0.006)
                if (u * u + v * v < 0.8)
                    ball.push_back(centre + 30 * cv::Vec3f(float(u), float(v), -float(std::sqrt(1 - u * u - v * v))));
        const std::vector<uint8_t> strength(ball.size(), 120);
        for (uint32_t frame = 0; frame < 3; ++frame)
            cloud.add(ball, strength, frame, {0, 0, 0});
        cloud.estimateNormals();
        const Mesh mesh = buildMesh(cloud, 0.4f, 3, 100);
        QVERIFY(mesh.triangles.size() > 20000);
        double worst = 0;
        for (const auto &vertex : mesh.vertices)
            worst = std::max(worst, std::abs(cv::norm(vertex - centre) - 30.0));
        QVERIFY2(worst < 0.05, qPrintable(QString("worst distance from the ball %1 mm").arg(worst)));
        // Faces look outwards, towards the scanner.
        const auto &t = mesh.triangles[mesh.triangles.size() / 2];
        const cv::Vec3f normal = (mesh.vertices[t[1]] - mesh.vertices[t[0]]).cross(mesh.vertices[t[2]] - mesh.vertices[t[0]]);
        QVERIFY(normal.dot(mesh.vertices[t[0]] - centre) > 0);

        QTemporaryDir dir;
        const QString path = dir.filePath("ball.stl");
        mesh.saveStl(path.toStdString());
        QCOMPARE(QFileInfo(path).size(), qint64(84 + 50 * mesh.triangles.size()));
    }

    // --- repair ---

    void missingPiecesOfAnUnevenBowl() {
        Bowl bowl;
        bowl.radius = [](float theta, float z) { return 40 + 0.25f * z + 2.5f * std::sin(2 * theta) + 1.5f * std::cos(3 * theta + z / 30); };
        // A bite out of the rim and a hole through the wall.
        bowl.broken = [](float theta, float z) {
            return (theta > 0.5f && theta < 1.0f && z > 32) || (theta > 3.2f && theta < 3.6f && z > 18 && z < 34);
        };
        const PointCloud cloud = bowl.scan();
        RepairOptions options;
        options.shape = Shape::Irregular;
        const Repair repair = findMissingPieces(cloud, options);
        QVERIFY2(repair.problem.empty(), repair.problem.c_str());
        QCOMPARE(int(repair.pieces.size()), 2);
        QVERIFY(repair.thicknessMeasured);
        QVERIFY(std::abs(repair.thickness - 5) < 0.6);
        for (const Piece &piece : repair.pieces) {
            // This bowl's wall wanders in and out by 4 mm; bridging a gap
            // smoothly cannot know what it did in between, only come close.
            QString why;
            bowl.verify(piece, 0.8, &why);
            QVERIFY2(why.isEmpty(), qPrintable(why));
        }
        // The rim bite: about 25 mm wide, 18 tall, 5 thick, less the seam.
        QVERIFY2(repair.pieces[0].volume > 1500 && repair.pieces[0].volume < 2500,
                 qPrintable(QString("rim piece %1 mm3").arg(repair.pieces[0].volume)));
        QVERIFY2(repair.pieces[1].volume > 900 && repair.pieces[1].volume < 1700,
                 qPrintable(QString("wall piece %1 mm3").arg(repair.pieces[1].volume)));

        // A wider seam leaves a smaller piece.
        options.seam = 1.5f;
        const Repair loose = findMissingPieces(cloud, options);
        QCOMPARE(int(loose.pieces.size()), 2);
        QVERIFY(loose.pieces[0].volume < 0.92f * repair.pieces[0].volume);
    }

    void missingPiecesOfARoundBowl() {
        Bowl bowl;
        bowl.foot = cv::Vec3f(7, -4, 300);
        bowl.radius = [](float, float z) { return 40 + 0.25f * z; };
        // Besides the bite and the hole, a third of the upper wall is gone:
        // too wide to bridge, but a round vessel's profile says what was there.
        bowl.broken = [](float theta, float z) {
            return (theta > 0.5f && theta < 1.0f && z > 32) || (theta > 3.2f && theta < 3.6f && z > 18 && z < 34) ||
                   (theta > 4.2f && theta < 6.0f && z > 12);
        };
        const PointCloud cloud = bowl.scan();
        RepairOptions options;
        options.shape = Shape::Round;
        const Repair repair = findMissingPieces(cloud, options);
        QVERIFY2(repair.problem.empty(), repair.problem.c_str());
        QCOMPARE(int(repair.pieces.size()), 3);
        for (const Piece &piece : repair.pieces) {
            QString why;
            bowl.verify(piece, 0.25, &why);
            QVERIFY2(why.isEmpty(), qPrintable(why));
        }
        QVERIFY(repair.pieces[0].volume > 6000);  // the large one
    }

    void aWholeBowlHasNothingMissing() {
        Bowl bowl;
        bowl.radius = [](float theta, float z) { return 40 + 0.25f * z + 2.0f * std::sin(2 * theta); };
        bowl.broken = [](float, float) { return false; };
        const PointCloud cloud = bowl.scan();
        for (const Shape shape : {Shape::Irregular, Shape::Round}) {
            RepairOptions options;
            options.shape = shape;
            const Repair repair = findMissingPieces(cloud, options);
            QVERIFY2(repair.problem.empty(), repair.problem.c_str());
            QCOMPARE(int(repair.pieces.size()), 0);
        }
    }

    void repairNeedsSomethingToStandOn() {
        PointCloud cloud(0.2f);
        std::vector<cv::Vec3f> ball;
        for (double v = -0.9; v <= 0.9; v += 0.01)
            for (double u = -0.9; u <= 0.9; u += 0.01)
                if (u * u + v * v < 0.8)
                    ball.emplace_back(float(30 * u), float(30 * v), 300 - 30 * float(std::sqrt(1 - u * u - v * v)));
        for (uint32_t frame = 0; frame < 3; ++frame)
            cloud.add(ball, std::vector<uint8_t>(ball.size(), 100), frame, {0, 0, 0});
        cloud.estimateNormals();
        const Repair repair = findMissingPieces(cloud);
        QVERIFY(repair.pieces.empty());
        QVERIFY(!repair.problem.empty());
    }

    void calibrationSurvivesJson() {
        Calibration c;
        c.timestamp = 1764742339;
        c.stereo.push_back(sampleStereo());
        c.planes.push_back({1e-4, 0.02, -0.18, 66.6});
        c.cones.push_back({{53, 2, 8}, {0.8, 0.5, 0.2}, 76.5});
        QTemporaryDir dir;
        const std::string path = dir.filePath("calibration.json").toStdString();
        c.saveJson(path);
        const Calibration back = Calibration::fromJson(path);
        QCOMPARE(back.timestamp, c.timestamp);
        QCOMPARE(back.stereo[0].name, c.stereo[0].name);
        QVERIFY(cv::norm(back.stereo[0].R - c.stereo[0].R) < 1e-12);
        QVERIFY(cv::norm(back.stereo[0].T - c.stereo[0].T) < 1e-12);
        QCOMPARE(back.stereo[0].left.size, c.stereo[0].left.size);
        QCOMPARE(back.stereo[0].right.D, c.stereo[0].right.D);
        QCOMPARE(back.planes[0][3], 66.6);
        QCOMPARE(back.cones[0].halfAngle, 76.5);
    }

    // --- the window's backend ---

    void laserPowerMapsToDrive() {
        QCOMPARE(Backend::powerFromCurrent(100000), 0);
        QCOMPARE(Backend::powerFromCurrent(1500000), 100);
        QCOMPARE(Backend::powerFromCurrent(Backend::currentFromPower(37)), 37);
        QCOMPARE(Backend::powerFromCurrent(9e9), 100);
    }

    void exportNameCarriesTheTime() {
        const QUrl url = Backend::suggestedExport("/home/someone/Documents", QDateTime(QDate(2026, 3, 9), QTime(14, 5)));
        QCOMPARE(url.toLocalFile(), QString("/home/someone/Documents/scan-20260309-1405.stl"));
    }

    void nothingToExportAsksNothing() {
        FakePicker picker;
        Backend backend(&picker, false);
        backend.exportScan();
        QVERIFY(picker.asked.isEmpty());
        QVERIFY(!backend.unsaved());
        backend.setLaserPower(250);
        QCOMPARE(backend.laserPower(), 100);
        backend.setMarkerLight(-5);
        QCOMPARE(backend.markerLight(), 0);
    }

    // --- theme and language ---

    void themeFallsBack() {
        QTemporaryDir dir;
        Theme theme(dir.path());
        QCOMPARE(theme.accent(), QString("#FFD60A"));
        QCOMPARE(theme.accentForeground(), QString("black"));
    }

    void themeReadsAccent() {
        QTemporaryDir dir;
        QDir(dir.path()).mkpath("theme");
        write(dir.path() + "/theme/colors.toml", "accent = \"#112233\"\n");
        Theme theme(dir.path());
        QCOMPARE(theme.accent(), QString("#112233"));
        QCOMPARE(theme.accentForeground(), QString("white"));
    }

    void themeFollowsHyprlandRounding() {
        QTemporaryDir dir;
        const QString response = dir.filePath("response.json"), command = dir.filePath("hyprctl");
        write(command, "#!/bin/sh\ncat '" + response.toUtf8() + "'\n");
        QVERIFY(QFile::setPermissions(command, QFile::ReadOwner | QFile::WriteOwner | QFile::ExeOwner));
        write(response, "{\"int\":0}");
        Theme theme(dir.path(), nullptr, command);
        QCOMPARE(theme.radius(), 0);
        write(response, "{\"int\":6}");
        QTRY_COMPARE(theme.radius(), 6);
    }

    void translatorFallsBackToEnglish() {
        QTemporaryDir dir;
        Translator translator(dir.path() + "/language", dir.path());
        QCOMPARE(translator.language(), QString("en"));
        QVERIFY(translator.translate("Main", "Scan").isNull());
    }

    void translatorFollowsTheLanguageFile() {
        QTemporaryDir dir;
        write(dir.path() + "/language", "pt-BR\n");
        write(dir.path() + "/pt.json", R"({"Scan": "Digitalizar", "Export": "Exportar"})");
        write(dir.path() + "/pt-BR.json", R"({"Scan": "Escanear"})");
        Translator translator(dir.path() + "/language", dir.path());
        QCOMPARE(translator.language(), QString("pt-BR"));
        QCOMPARE(translator.translate("Main", "Scan"), QString("Escanear"));
        QCOMPARE(translator.translate("Main", "Export"), QString("Exportar"));
        QVERIFY(translator.translate("Main", "Quit").isNull());
    }

    void translatorPicksPluralForms() {
        QTemporaryDir dir;
        write(dir.path() + "/language", "ru\n");
        write(dir.path() + "/en.json", R"({"%n points": {"one": "%n point", "other": "%n points"}})");
        write(dir.path() + "/ru.json", R"({"%n points": {"one": "%n точка", "few": "%n точки", "many": "%n точек", "other": "%n точки"}})");
        Translator translator(dir.path() + "/language", dir.path());
        QCOMPARE(translator.translate("Main", "%n points", nullptr, 21), QString("%n точка"));
        QCOMPARE(translator.translate("Main", "%n points", nullptr, 22), QString("%n точки"));
        QCOMPARE(translator.translate("Main", "%n points", nullptr, 25), QString("%n точек"));
        QCOMPARE(Translator::pluralCategory("ar", 11), QString("many"));
        QCOMPARE(Translator::pluralCategory("ja", 1), QString("other"));
    }
};

QTEST_MAIN(Omascan3DTests)
#include "omascan3d_tests.moc"
