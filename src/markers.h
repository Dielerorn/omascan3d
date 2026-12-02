#pragma once

// Retro-reflective marker dots: finding them, measuring them in 3D, and
// working out where the scanner is from the ones it recognises.

#include <vector>

#include <opencv2/core.hpp>

#include "calibration.h"

namespace raptor {

struct Blob {
    double x = 0, y = 0;  // sub-pixel centre
    double radius = 0;    // pixels
};

// Finds the shining discs of marker dots: any disc brighter than `level`, and
// fainter ones that are at least twice as bright as their surroundings and
// have a dot's black ring round them.
std::vector<Blob> detectMarkers(const cv::Mat &image, int level = 110);

// Marker dots that are in view but do not shine: a dark ring around a middle
// no brighter than what surrounds the dot. A coat of scanning spray or dust
// does that. They cannot be measured, only pointed out. The radius is that of
// the ring's outside.
std::vector<Blob> detectDullMarkers(const cv::Mat &image);

struct Marker {
    cv::Vec3d position;  // left camera frame, millimetres
    cv::Point2d pixel;   // in the left image
    double radius = 0;   // millimetres
};

// Pairs left and right blobs that share a rectified row and triangulates them.
// A blob with more than one possible partner is left out rather than guessed.
std::vector<Marker> stereoMarkers(const Rectifier &rectifier, const std::vector<Blob> &left,
                                  const std::vector<Blob> &right, double minDepth = 120, double maxDepth = 900);

struct Pose {
    cv::Matx33d R = cv::Matx33d::eye();
    cv::Vec3d t;
    cv::Vec3d apply(const cv::Vec3d &p) const { return R * p + t; }
};

// The rigid motion taking `from` onto `to` (least squares).
Pose align(const std::vector<cv::Vec3d> &from, const std::vector<cv::Vec3d> &to);

struct TrackResult {
    bool tracked = false;
    Pose pose;          // scanner (left camera) -> world
    int seen = 0;       // markers measured in this frame
    int matched = 0;    // of those, how many the map already knew
    double rms = 0;     // millimetres
    bool relocalised = false;
};

// The world is the scanner's position in the first frame that shows four or
// more markers; every later frame is placed by the markers it shares with the
// map, and adds the ones it sees for the first time.
class MarkerTracker {
public:
    TrackResult track(const std::vector<Marker> &markers);
    void reset();

    const std::vector<cv::Vec3d> &map() const { return m_positions; }

    double predictRadius = 5.0;   // how far a marker may move between frames, mm
    double distanceTolerance = 0.35;  // pairwise distance agreement, mm
    double maxRms = 0.5;

private:
    bool fromPrediction(const std::vector<cv::Vec3d> &frame, TrackResult &result, std::vector<std::pair<int, int>> &pairs);
    bool fromConstellation(const std::vector<cv::Vec3d> &frame, TrackResult &result, std::vector<std::pair<int, int>> &pairs);
    std::vector<std::pair<int, int>> nearest(const std::vector<cv::Vec3d> &frame, const Pose &pose, double radius) const;
    bool solve(const std::vector<cv::Vec3d> &frame, const std::vector<std::pair<int, int>> &pairs, Pose &pose, double &rms) const;

    std::vector<cv::Vec3d> m_positions;
    std::vector<int> m_observations;
    Pose m_last;
    bool m_havePose = false;
};

}  // namespace raptor
