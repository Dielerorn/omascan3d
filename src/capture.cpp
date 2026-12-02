#include "capture.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace raptor {

namespace {

void control(int fd, unsigned long request, void *argument, const char *what) {
    while (::ioctl(fd, request, argument) < 0) {
        if (errno == EINTR)
            continue;
        throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
    }
}

}  // namespace

Camera::Camera(const std::string &node, int width, int height, int fps) : m_width(width), m_height(height) {
    m_fd = ::open(node.c_str(), O_RDWR | O_NONBLOCK);
    if (m_fd < 0)
        throw std::runtime_error("cannot open " + node + ": " + std::strerror(errno));
    try {
        v4l2_format format{};
        format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width = width;
        format.fmt.pix.height = height;
        format.fmt.pix.pixelformat = V4L2_PIX_FMT_GREY;
        format.fmt.pix.field = V4L2_FIELD_NONE;
        control(m_fd, VIDIOC_S_FMT, &format, "set format");
        if (int(format.fmt.pix.width) != width || int(format.fmt.pix.height) != height ||
            format.fmt.pix.pixelformat != V4L2_PIX_FMT_GREY)
            throw std::runtime_error("the scanner does not offer " + std::to_string(width) + "x" +
                                     std::to_string(height) + " in its current mode");

        v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator = fps;
        control(m_fd, VIDIOC_S_PARM, &parm, "set frame rate");

        v4l2_requestbuffers request{};
        request.count = 6;
        request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        request.memory = V4L2_MEMORY_MMAP;
        control(m_fd, VIDIOC_REQBUFS, &request, "request buffers");
        for (unsigned i = 0; i < request.count; ++i) {
            v4l2_buffer buffer{};
            buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buffer.memory = V4L2_MEMORY_MMAP;
            buffer.index = i;
            control(m_fd, VIDIOC_QUERYBUF, &buffer, "query buffer");
            void *start = ::mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, m_fd, buffer.m.offset);
            if (start == MAP_FAILED)
                throw std::runtime_error(std::string("map buffer: ") + std::strerror(errno));
            m_buffers.push_back({start, buffer.length});
            control(m_fd, VIDIOC_QBUF, &buffer, "queue buffer");
        }
    } catch (...) {
        for (auto &b : m_buffers)
            ::munmap(b.start, b.length);
        ::close(m_fd);
        throw;
    }
}

Camera::~Camera() {
    try {
        stop();
    } catch (const std::exception &) {
        // The scanner may already have left the bus.
    }
    for (auto &b : m_buffers)
        ::munmap(b.start, b.length);
    ::close(m_fd);
}

void Camera::start() {
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    control(m_fd, VIDIOC_STREAMON, &type, "start stream");
    m_streaming = true;
}

void Camera::stop() {
    if (!m_streaming)
        return;
    m_streaming = false;
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    control(m_fd, VIDIOC_STREAMOFF, &type, "stop stream");
}

void Camera::setGain(int value) {
    v4l2_control c{};
    c.id = V4L2_CID_GAIN;
    c.value = value;
    control(m_fd, VIDIOC_S_CTRL, &c, "set gain");
}

bool Camera::read(Frame &frame) {
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(m_fd, VIDIOC_DQBUF, &buffer) < 0) {
        if (errno == EAGAIN || errno == EINTR)
            return false;
        throw std::runtime_error(std::string("scanner stream stopped: ") + std::strerror(errno));
    }
    const bool complete = buffer.bytesused >= size_t(m_width) * m_height && !(buffer.flags & V4L2_BUF_FLAG_ERROR);
    if (complete) {
        frame.timestamp = buffer.timestamp.tv_sec + buffer.timestamp.tv_usec * 1e-6;
        // The firmware mirrors both mono images; the calibration is for the
        // un-mirrored ones, so flip while copying out of the driver's buffer.
        const cv::Mat raw(m_height, m_width, CV_8UC1, m_buffers[buffer.index].start);
        cv::flip(raw, frame.image, 1);
    }
    control(m_fd, VIDIOC_QBUF, &buffer, "queue buffer");
    return complete;
}

StereoCamera::StereoCamera(const std::string &leftNode, const std::string &rightNode, int width, int height, int fps)
    : m_left(leftNode, width, height, fps), m_right(rightNode, width, height, fps), m_period(1.0 / fps) {}

void StereoCamera::start() {
    m_left.start();
    m_right.start();
}

void StereoCamera::stop() {
    m_left.stop();
    m_right.stop();
}

void StereoCamera::setGain(int value) {
    m_left.setGain(value);
    m_right.setGain(value);
}

bool StereoCamera::read(StereoPair &pair, int timeoutMs, bool latest) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;) {
        // Drain whatever both cameras have ready.
        Camera::Frame frame;
        while (m_left.read(frame))
            m_leftQueue.push_back(std::move(frame));
        while (m_right.read(frame))
            m_rightQueue.push_back(std::move(frame));

        while (!m_leftQueue.empty() && !m_rightQueue.empty()) {
            const double dt = m_leftQueue.front().timestamp - m_rightQueue.front().timestamp;
            if (std::abs(dt) < 0.4 * m_period) {
                pair.timestamp = m_leftQueue.front().timestamp;
                pair.left = std::move(m_leftQueue.front().image);
                pair.right = std::move(m_rightQueue.front().image);
                m_leftQueue.pop_front();
                m_rightQueue.pop_front();
                // Anything older than the pair we return is backlog: skip to the
                // newest so a slow consumer sees the present, not a growing past.
                while (latest && !m_leftQueue.empty() && !m_rightQueue.empty()) {
                    const double next = m_leftQueue.front().timestamp - m_rightQueue.front().timestamp;
                    if (std::abs(next) >= 0.4 * m_period)
                        break;
                    pair.timestamp = m_leftQueue.front().timestamp;
                    pair.left = std::move(m_leftQueue.front().image);
                    pair.right = std::move(m_rightQueue.front().image);
                    m_leftQueue.pop_front();
                    m_rightQueue.pop_front();
                    ++m_dropped;
                }
                return true;
            }
            // The older of the two has no partner.
            (dt < 0 ? m_leftQueue : m_rightQueue).pop_front();
            ++m_dropped;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
            return false;
        pollfd fds[2] = {{m_left.fd(), POLLIN, 0}, {m_right.fd(), POLLIN, 0}};
        const int wait = int(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        ::poll(fds, 2, std::max(1, wait));
        if ((fds[0].revents | fds[1].revents) & (POLLERR | POLLHUP | POLLNVAL))
            throw std::runtime_error("scanner disconnected");
    }
}

}  // namespace raptor
