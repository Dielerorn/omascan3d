#include "worker.h"

#include "mesh.h"
#include "recording.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <opencv2/imgproc.hpp>

using namespace raptor;

namespace {

using Clock = std::chrono::steady_clock;

void pause(int milliseconds) {
    std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

}  // namespace

Worker::Worker(QObject *parent) : QObject(parent) {
    qRegisterMetaType<FrameStats>();
}

Worker::~Worker() {
    stop();
}

void Worker::start() {
    if (m_thread.joinable())
        return;
    m_quit = false;
    m_thread = std::thread([this] { m_replay.isEmpty() ? run() : runReplay(); });
}

void Worker::stop() {
    m_quit = true;
    if (m_thread.joinable())
        m_thread.join();
}

void Worker::post(std::function<void()> command) {
    std::lock_guard lock(m_mutex);
    m_commands.push_back(std::move(command));
}

void Worker::drain() {
    std::vector<std::function<void()>> commands;
    {
        std::lock_guard lock(m_mutex);
        commands.swap(m_commands);
    }
    for (auto &command : commands)
        command();
}

void Worker::setScanning(bool scanning) {
    post([this, scanning] {
        m_scanning = scanning;
        m_rebuild = true;
        // More scanning changes what is missing: the pieces have to be found again.
        if (scanning && !m_pieces.empty()) {
            m_pieces.clear();
            publishPieces();
            emit piecesFound(0, QString(), 0, 0);
        }
    });
}

void Worker::resetScan() {
    post([this] {
        if (m_session)
            m_session->reset();
        m_published = 0;
        m_rebuild = true;
        m_pieces.clear();
        publishPieces();
        emit piecesFound(0, QString(), 0, 0);
    });
}

void Worker::setExposure(int microseconds) {
    post([this, microseconds] {
        m_settings.exposure = microseconds;
        if (m_scanner && m_scanner->streaming())
            m_scanner->setExposure(microseconds);
    });
}

void Worker::setCurrent(float current) {
    post([this, current] {
        m_settings.current = current;
        if (m_scanner && m_scanner->streaming())
            m_scanner->setCurrent(current);
    });
}

void Worker::setAutoPower(bool on) {
    post([this, on] { m_autoPower = on; });
}

void Worker::setMarkerLight(int level) {
    post([this, level] {
        m_settings.markerLight = level;
        if (m_scanner && m_scanner->streaming())
            m_scanner->setMarkerLight(level);
    });
}

void Worker::setGlossy(bool glossy) {
    post([this, glossy] {
        m_glossy = glossy;
        if (m_session)
            m_session->setSurface(glossy ? Surface::Glossy : Surface::Matte);
    });
}

void Worker::findPieces(bool round, float seam) {
    post([this, round, seam] {
        m_pieces.clear();
        if (!m_session || m_session->cloud().size() == 0) {
            publishPieces();
            emit piecesFound(0, tr("Scan the piece first."), 0, 0);
            return;
        }
        m_session->cloud().estimateNormals();
        RepairOptions options;
        options.shape = round ? Shape::Round : Shape::Irregular;
        options.seam = seam;
        options.minSupport = m_session->support();
        Repair repair = findMissingPieces(m_session->cloud(), options);
        m_pieces = std::move(repair.pieces);
        publishPieces();
        double largest = 0, total = 0;
        for (const Piece &piece : m_pieces) {
            largest = std::max(largest, double(piece.volume));
            total += piece.volume;
        }
        emit piecesFound(int(m_pieces.size()), QString::fromStdString(repair.problem), largest, total);
    });
}

// Hands the rebuilt pieces to the 3D view, lit from one side so their shape reads.
void Worker::publishPieces() {
    std::lock_guard lock(m_cloud->mutex);
    m_cloud->pieces.clear();
    const cv::Vec3f light = cv::normalize(cv::Vec3f(0.35f, -0.45f, -0.82f));
    for (const Piece &piece : m_pieces)
        for (const auto &t : piece.mesh.triangles) {
            const cv::Vec3f &a = piece.mesh.vertices[t[0]], &b = piece.mesh.vertices[t[1]], &c = piece.mesh.vertices[t[2]];
            cv::Vec3f normal = (b - a).cross(c - a);
            const float length = float(cv::norm(normal));
            const float shade = length > 0 ? 0.25f + 0.75f * std::abs(normal.dot(light)) / length : 0.5f;
            for (const cv::Vec3f *corner : {&a, &b, &c})
                m_cloud->pieces.insert(m_cloud->pieces.end(), {(*corner)[0], (*corner)[1], (*corner)[2], shade});
        }
    ++m_cloud->pieceGeneration;
}

void Worker::setHideBase(bool hide) {
    post([this, hide] {
        m_hideBase = hide;
        applyBase();
        m_rebuild = true;
    });
}

// Looks for the base again: it only becomes findable once enough of it has
// been scanned, and settles as more is.
void Worker::applyBase() {
    if (!m_session)
        return;
    if (!m_hideBase) {
        m_session->cloud().setBase(std::nullopt);
        return;
    }
    const auto base = m_session->cloud().findBase(2);
    m_session->cloud().setBase(base);
    emit baseSought(base.has_value());
}

void Worker::exportScan(const QString &path) {
    post([this, path] {
        const bool mesh = !path.endsWith(".ply", Qt::CaseInsensitive);
        if (!m_session || m_session->cloud().size() == 0) {
            emit exported(false, tr("There is nothing to export yet."), 0, mesh, 0);
            return;
        }
        try {
            applyBase();
            m_session->cloud().estimateNormals();
            const int support = m_session->support();
            qint64 count = 0;
            if (mesh) {
                const Mesh surface = buildMesh(m_session->cloud(), 0.4f, support);
                if (surface.triangles.empty())
                    throw std::runtime_error(tr("The scan is too sparse to build a surface from; export the points instead.").toStdString());
                surface.saveStl(path.toStdString());
                count = qint64(surface.triangles.size());
            } else {
                count = qint64(m_session->cloud().savePly(path.toStdString(), support));
            }
            // Each rebuilt piece goes in a file of its own beside the scan,
            // ready for the slicer: scan.stl, scan-piece-1.stl, ...
            const QString stem = path.left(path.lastIndexOf('.'));
            for (size_t i = 0; i < m_pieces.size(); ++i)
                m_pieces[i].mesh.saveStl(QString("%1-piece-%2.stl").arg(stem).arg(i + 1).toStdString());
            emit exported(true, path, count, mesh, int(m_pieces.size()));
        } catch (const std::exception &error) {
            emit exported(false, QString::fromUtf8(error.what()), 0, mesh, 0);
        }
    });
}

// Keeps the laser lines bright but short of saturation, whatever the surface:
// a white sheet needs a fraction of the power a black shoe does.
void Worker::steerPower(const std::vector<uint8_t> &strength) {
    if (!m_autoPower || strength.size() < 500 || !m_scanner)
        return;
    size_t saturated = 0;
    std::vector<uint8_t> sorted(strength);
    for (const uint8_t s : sorted)
        saturated += s >= 230;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    const double median = sorted[sorted.size() / 2];
    const double share = double(saturated) / sorted.size();
    float current = m_settings.current;
    if (share > 0.08)
        current *= 0.88f;
    else if (median < 70 && share < 0.01)
        current *= 1.12f;
    current = std::clamp(current, 100000.f, 1500000.f);
    if (std::abs(current - m_settings.current) > 1) {
        m_settings.current = current;
        m_scanner->setCurrent(current);
    }
}

QImage Worker::preview(const cv::Mat &left, const FrameReport &report) const {
    const double scale = 0.5;
    cv::Mat small, lifted, colour;
    cv::resize(left, small, cv::Size(), scale, scale, cv::INTER_AREA);
    // The scene is dark between the laser lines; lift it so the object shows.
    small.convertTo(lifted, CV_8U, 3.0, 0);
    cv::cvtColor(lifted, colour, cv::COLOR_GRAY2RGB);
    for (const auto &p : report.laserPixels) {
        const int x = int(p.x * scale), y = int(p.y * scale);
        if (x >= 0 && y >= 0 && x < colour.cols && y < colour.rows)
            colour.at<cv::Vec3b>(y, x) = cv::Vec3b(60, 220, 255);
    }
    const cv::Scalar ring = report.tracked ? cv::Scalar(90, 230, 120) : cv::Scalar(255, 190, 60);
    for (const auto &marker : report.markers)
        cv::circle(colour, cv::Point(int(marker.pixel.x * scale), int(marker.pixel.y * scale)), 11, ring, 2, cv::LINE_AA);
    // Dots that are there but do not shine: no use to the scan until they are wiped.
    for (const auto &dot : report.dullMarkers)
        cv::circle(colour, cv::Point(int(dot.x * scale), int(dot.y * scale)), 11, cv::Scalar(255, 80, 80), 2, cv::LINE_AA);
    return QImage(colour.data, colour.cols, colour.rows, int(colour.step), QImage::Format_RGB888).copy();
}

void Worker::publishCloud(ScanSession &session, const FrameReport &report, bool rebuild) {
    const PointCloud &cloud = session.cloud();
    const auto &positions = cloud.positions();
    const auto &strength = cloud.strength();
    std::lock_guard lock(m_cloud->mutex);
    auto push = [&](size_t i) {
        m_cloud->vertices.insert(m_cloud->vertices.end(),
                                 {positions[i][0], positions[i][1], positions[i][2], strength[i] / 255.f});
    };
    if (rebuild) {
        // A full pass drops points no second frame has confirmed: mostly noise.
        m_cloud->vertices.clear();
        m_cloud->vertices.reserve(positions.size() * 4);
        for (size_t i = 0; i < positions.size(); ++i)
            if (cloud.kept(i, 2))
                push(i);
        ++m_cloud->generation;
        if (!positions.empty()) {
            const auto bounds = cloud.bounds();
            for (int a = 0; a < 3; ++a)
                m_cloud->centre[a] = bounds.centre[a];
            m_cloud->radius = std::max(20.f, bounds.radius);
        }
    } else {
        // Fresh points show at once, unconfirmed, unless they are on a hidden base.
        for (size_t i = m_published; i < positions.size(); ++i)
            if (cloud.kept(i, 0))
                push(i);
    }
    m_published = positions.size();

    // Markers stuck to a hidden base go with it.
    m_cloud->markers.clear();
    for (const auto &p : session.tracker().map()) {
        const cv::Vec3f marker{float(p[0]), float(p[1]), float(p[2])};
        if (cloud.base() && cloud.base()->height(marker) < 3.0f)
            continue;
        m_cloud->markers.insert(m_cloud->markers.end(), {marker[0], marker[1], marker[2]});
    }
    m_cloud->tracked = report.tracked;
    if (report.tracked) {
        const auto &R = report.pose.R;
        const auto &t = report.pose.t;
        const float pose[16] = {float(R(0, 0)), float(R(1, 0)), float(R(2, 0)), 0, float(R(0, 1)), float(R(1, 1)),
                                float(R(2, 1)), 0, float(R(0, 2)), float(R(1, 2)), float(R(2, 2)), 0,
                                float(t[0]),    float(t[1]),    float(t[2]),    1};
        std::copy(pose, pose + 16, m_cloud->scannerPose);
    }
}

// Shows one measured frame: the cloud, the numbers, and the camera picture.
void Worker::publish(const cv::Mat &left, const FrameReport &report, bool scanning, double fps) {
    // New points appear at once; every so often the whole view is rebuilt
    // from the settled positions.
    const auto now = Clock::now();
    bool rebuild = m_rebuild;
    if (scanning && std::chrono::duration<double>(now - m_rebuildMark).count() > 2.0)
        rebuild = true;
    if (rebuild) {
        m_rebuildMark = now;
        m_rebuild = false;
        if (m_hideBase && scanning)
            applyBase();
    }
    if (scanning || rebuild)
        publishCloud(*m_session, report, rebuild);

    FrameStats stats;
    stats.scanning = scanning;
    stats.tracked = report.tracked;
    stats.markersSeen = report.markersSeen;
    stats.markersMatched = report.markersMatched;
    // A ring is not made out in every frame; hold the count for a second so
    // what the window says about it does not flicker.
    if (!report.dullMarkers.empty()) {
        m_dullHeld = int(report.dullMarkers.size());
        m_dullMark = now;
    } else if (std::chrono::duration<double>(now - m_dullMark).count() > 1.0) {
        m_dullHeld = 0;
    }
    stats.markersDull = m_dullHeld;
    stats.mapMarkers = int(m_session->tracker().map().size());
    stats.markerRms = report.markerRms;
    stats.distance = report.distance;
    stats.laserPoints = report.laserPoints;
    stats.cloudPoints = qint64(m_session->cloud().size());
    stats.fps = fps;
    stats.current = m_settings.current;
    emit frameReady(preview(left, report), stats);
}

// A recording stands in for the scanner: the same frames through the same
// pipeline, at about the pace they were taken.
void Worker::runReplay() {
    try {
        Recording recording(m_replay.toStdString());
        m_session = std::make_unique<ScanSession>(recording.calibration(), recording.width(), recording.pattern());
        m_session->setSurface(m_glossy ? Surface::Glossy : Surface::Matte);
        emit connectionChanged(true, tr("Replaying %1").arg(m_replay));
        cv::Mat left, right;
        size_t index = 0;
        while (!m_quit) {
            drain();
            const bool scanning = m_scanning;
            // Idle on the first frame until scanning starts, and on the last
            // one once the recording has run out.
            if (scanning && index + 1 < recording.size())
                ++index;
            if (!recording.read(index, left, right))
                break;
            const FrameReport report = m_session->process(left, right, scanning && index + 1 < recording.size());
            publish(left, report, scanning, 0);
            pause(scanning ? 15 : 120);
        }
    } catch (const std::exception &error) {
        emit connectionChanged(false, QString::fromUtf8(error.what()));
    }
}

void Worker::run() {
    Calibration calibration;
    bool haveCalibration = false;
    bool announced = false, connected = false;
    int silent = 0, frames = 0, powerCheck = 0;
    double fps = 0;
    auto fpsMark = Clock::now();

    auto disconnect = [&](const QString &why) {
        m_scanner.reset();
        if (connected || !announced)
            emit connectionChanged(false, why);
        connected = false;
        announced = true;
    };

    while (!m_quit) {
        drain();
        if (!m_scanner) {
            if (!Scanner::present()) {
                disconnect(QString());
                pause(400);
                continue;
            }
            try {
                m_scanner = std::make_unique<Scanner>();
                const Version version = m_scanner->version();
                if (!haveCalibration) {
                    calibration = m_scanner->calibration();
                    haveCalibration = true;
                }
                if (!m_session) {
                    m_session = std::make_unique<ScanSession>(calibration, m_settings.width, m_settings.pattern);
                    m_session->setSurface(m_glossy ? Surface::Glossy : Surface::Matte);
                }
                m_scanner->start(m_settings);
                silent = 0;
                connected = announced = true;
                emit connectionChanged(true, QString::fromStdString(version.name + " · " + version.serial));
            } catch (const std::exception &error) {
                // Typically the scanner is still settling after it re-joined the bus.
                disconnect(QString::fromUtf8(error.what()));
                pause(1200);
            }
            continue;
        }

        try {
            StereoPair pair;
            if (!m_scanner->read(pair, 400, true)) {
                if (++silent > 8)
                    throw std::runtime_error("the scanner stopped sending frames");
                continue;
            }
            silent = 0;
            const bool scanning = m_scanning;
            FrameReport report = m_session->process(pair.left, pair.right, scanning);

            ++frames;
            const auto now = Clock::now();
            const double since = std::chrono::duration<double>(now - fpsMark).count();
            if (since > 1.0) {
                fps = frames / since;
                frames = 0;
                fpsMark = now;
            }

            publish(pair.left, report, scanning, fps);

            // Now and then, look at how bright the recognised lines are and
            // nudge the laser power.
            if (++powerCheck % 6 == 0) {
                std::vector<uint8_t> strength;
                strength.reserve(report.laserPixels.size());
                for (const auto &p : report.laserPixels) {
                    const int x = int(p.x), y = int(p.y);
                    if (x >= 0 && y >= 0 && x < pair.left.cols && y < pair.left.rows)
                        strength.push_back(pair.left.at<uint8_t>(y, x));
                }
                steerPower(strength);
            }
        } catch (const std::exception &error) {
            disconnect(QString::fromUtf8(error.what()));
            pause(1000);
        }
    }
    m_scanner.reset();
}
