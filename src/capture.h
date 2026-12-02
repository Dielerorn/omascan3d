#pragma once

// V4L2 capture of the scanner's two mono cameras as matched stereo pairs.

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace raptor {

class Camera {
public:
    Camera(const std::string &node, int width, int height, int fps);
    ~Camera();
    Camera(const Camera &) = delete;
    Camera &operator=(const Camera &) = delete;

    void start();
    void stop();
    int fd() const { return m_fd; }
    int width() const { return m_width; }
    int height() const { return m_height; }
    void setGain(int value);

    struct Frame {
        double timestamp = 0;
        cv::Mat image;  // owned copy, already un-mirrored
    };
    // Takes one queued frame if there is one. Throws when the device is gone.
    bool read(Frame &frame);

private:
    struct Buffer {
        void *start = nullptr;
        size_t length = 0;
    };
    int m_fd = -1;
    int m_width, m_height;
    bool m_streaming = false;
    std::vector<Buffer> m_buffers;
};

struct StereoPair {
    double timestamp = 0;
    cv::Mat left, right;
};

class StereoCamera {
public:
    StereoCamera(const std::string &leftNode, const std::string &rightNode, int width, int height, int fps);

    void start();
    void stop();
    void setGain(int value);
    // Waits up to timeoutMs for the next pair whose timestamps agree. With
    // latest set, pairs that queued up behind a slow consumer are skipped.
    bool read(StereoPair &pair, int timeoutMs, bool latest = false);
    // Frames the host was too slow to pair or collect.
    int dropped() const { return m_dropped; }

private:
    Camera m_left, m_right;
    std::deque<Camera::Frame> m_leftQueue, m_rightQueue;
    double m_period;
    int m_dropped = 0;
};

}  // namespace raptor
