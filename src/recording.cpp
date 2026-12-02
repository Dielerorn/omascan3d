#include "recording.h"

#include <filesystem>
#include <stdexcept>

#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>

namespace raptor {

Recording::Recording(const std::string &directory) {
    QFile meta(QString::fromStdString(directory + "/meta.json"));
    if (!meta.open(QIODevice::ReadOnly))
        throw std::runtime_error(directory + " is not a recording (no meta.json)");
    const auto root = QJsonDocument::fromJson(meta.readAll()).object();
    m_width = root.value("width").toInt();
    m_height = root.value("height").toInt();
    const QString kind = root.value("kind").toString();
    if (kind != "cross" && kind != "parallel")
        throw std::runtime_error("only laser recordings can be processed, this one is \"" + kind.toStdString() + "\"");
    m_pattern = kind == "parallel" ? Pattern::Parallel : Pattern::Cross;
    m_calibration = Calibration::fromJson(directory + "/calibration.json");

    const std::string frames = directory + "/frames.bin";
    m_file = std::fopen(frames.c_str(), "rb");
    if (!m_file || m_width <= 0 || m_height <= 0)
        throw std::runtime_error("cannot read " + frames);
    m_count = std::filesystem::file_size(frames) / (2ull * m_width * m_height);
}

Recording::~Recording() {
    if (m_file)
        std::fclose(m_file);
}

bool Recording::read(size_t index, cv::Mat &left, cv::Mat &right) {
    if (index >= m_count)
        return false;
    const size_t size = size_t(m_width) * m_height;
    left.create(m_height, m_width, CV_8UC1);
    right.create(m_height, m_width, CV_8UC1);
    if (fseeko(m_file, off_t(2 * size * index), SEEK_SET) != 0)
        return false;
    return std::fread(left.data, 1, size, m_file) == size && std::fread(right.data, 1, size, m_file) == size;
}

RecordingWriter::RecordingWriter(const std::string &directory, const Calibration &calibration, Pattern pattern,
                                 int width, int height, int fps)
    : m_directory(directory), m_pattern(pattern), m_width(width), m_height(height), m_fps(fps) {
    std::filesystem::create_directories(directory);
    calibration.saveJson(directory + "/calibration.json");
    m_frames = std::fopen((directory + "/frames.bin").c_str(), "wb");
    m_index = std::fopen((directory + "/index.csv").c_str(), "w");
    if (!m_frames || !m_index)
        throw std::runtime_error("cannot write to " + directory);
    std::fputs("ts\n", m_index);
    m_thread = std::thread([this] { run(); });
}

RecordingWriter::~RecordingWriter() {
    finish();
}

void RecordingWriter::add(StereoPair pair) {
    {
        std::lock_guard lock(m_mutex);
        m_queue.push_back(std::move(pair));
    }
    m_wake.notify_one();
}

size_t RecordingWriter::queued() {
    std::lock_guard lock(m_mutex);
    return m_queue.size();
}

void RecordingWriter::run() {
    for (;;) {
        StereoPair pair;
        {
            std::unique_lock lock(m_mutex);
            m_wake.wait(lock, [this] { return m_done || !m_queue.empty(); });
            if (m_queue.empty())
                return;
            pair = std::move(m_queue.front());
            m_queue.pop_front();
        }
        std::fwrite(pair.left.data, 1, pair.left.total(), m_frames);
        std::fwrite(pair.right.data, 1, pair.right.total(), m_frames);
        std::fprintf(m_index, "%.6f\n", pair.timestamp);
        ++m_written;
    }
}

size_t RecordingWriter::finish() {
    if (!m_thread.joinable())
        return m_written;
    {
        std::lock_guard lock(m_mutex);
        m_done = true;
    }
    m_wake.notify_one();
    m_thread.join();
    std::fclose(m_frames);
    std::fclose(m_index);

    QJsonObject meta;
    meta["kind"] = m_pattern == Pattern::Parallel ? "parallel" : "cross";
    meta["mode"] = "Laser Lines Scan";
    meta["width"] = m_width;
    meta["height"] = m_height;
    meta["fps"] = m_fps;
    meta["frames"] = double(m_written);
    QSaveFile file(QString::fromStdString(m_directory + "/meta.json"));
    if (file.open(QIODevice::WriteOnly)) {
        file.write(QJsonDocument(meta).toJson());
        file.commit();
    }
    return m_written;
}

}  // namespace raptor
