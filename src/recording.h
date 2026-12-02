#pragma once

// Raw stereo sequences on disk: frames.bin (left then right image per pair,
// un-mirrored), index.csv, meta.json and calibration.json in one directory.

#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "calibration.h"
#include "capture.h"
#include "session.h"

namespace raptor {

class Recording {
public:
    explicit Recording(const std::string &directory);
    ~Recording();

    size_t size() const { return m_count; }
    int width() const { return m_width; }
    int height() const { return m_height; }
    Pattern pattern() const { return m_pattern; }
    const Calibration &calibration() const { return m_calibration; }
    bool read(size_t index, cv::Mat &left, cv::Mat &right);

private:
    std::FILE *m_file = nullptr;
    int m_width = 0, m_height = 0;
    size_t m_count = 0;
    Pattern m_pattern = Pattern::Cross;
    Calibration m_calibration;
};

// Writes pairs from its own thread, so a slow disk never stalls the cameras.
class RecordingWriter {
public:
    RecordingWriter(const std::string &directory, const Calibration &calibration, Pattern pattern, int width,
                    int height, int fps);
    ~RecordingWriter();

    void add(StereoPair pair);
    // Flushes everything and writes meta.json. Returns the number of pairs.
    size_t finish();
    size_t queued();

private:
    void run();

    std::string m_directory;
    Pattern m_pattern;
    int m_width, m_height, m_fps;
    std::FILE *m_frames = nullptr, *m_index = nullptr;
    std::deque<StereoPair> m_queue;
    std::mutex m_mutex;
    std::condition_variable m_wake;
    std::thread m_thread;
    bool m_done = false;
    size_t m_written = 0;
};

}  // namespace raptor
