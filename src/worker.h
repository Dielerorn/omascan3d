#pragma once

// The scanning thread: talks to the scanner, measures every frame and keeps
// the scan. The window only ever sees what it publishes.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <QImage>
#include <QObject>
#include <QString>

#include "repair.h"
#include "scanner.h"

// What the 3D view draws, shared between the worker and the renderer.
struct CloudBuffer {
    std::mutex mutex;
    std::vector<float> vertices;  // x y z brightness, appended as the scan grows
    quint64 generation = 0;       // bumped when vertices were rewritten, not appended
    std::vector<float> markers;   // x y z of every marker in the map
    std::vector<float> pieces;    // rebuilt missing pieces: x y z shade per triangle corner
    quint64 pieceGeneration = 0;  // bumped whenever pieces changes
    float centre[3] = {0, 0, 300};
    float radius = 150;
    float scannerPose[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};  // column-major
    bool tracked = false;
};

struct FrameStats {
    bool scanning = false;
    bool tracked = false;
    int markersSeen = 0, markersMatched = 0, mapMarkers = 0;
    int markersDull = 0;  // in view but not shining: coated or dirty
    double markerRms = 0;
    double distance = 0;
    int laserPoints = 0;
    qint64 cloudPoints = 0;
    double fps = 0;
    double current = 0;
};
Q_DECLARE_METATYPE(FrameStats)

class Worker : public QObject {
    Q_OBJECT

public:
    explicit Worker(QObject *parent = nullptr);
    ~Worker() override;

    // Plays a recording back in place of the scanner. Call before start().
    void setReplay(const QString &directory) { m_replay = directory; }
    void start();
    void stop();
    std::shared_ptr<CloudBuffer> cloud() const { return m_cloud; }

    // All of these may be called from the window's thread.
    void setScanning(bool scanning);
    void resetScan();
    void setExposure(int microseconds);
    void setCurrent(float current);
    void setAutoPower(bool on);
    void setMarkerLight(int level);
    // Leaves the flat surface the object stands on out of the view and of exports.
    void setHideBase(bool hide);
    // Matte or glossy: how strictly the laser lines are told from glare.
    void setGlossy(bool glossy);
    // Looks for gaps in the vessel's wall and rebuilds a piece for each.
    void findPieces(bool round, float seam);
    // Saves the points (.ply) or the surface through them (.stl).
    void exportScan(const QString &path);

signals:
    void connectionChanged(bool connected, const QString &detail);
    void frameReady(const QImage &preview, const FrameStats &stats);
    // `count` is points for a PLY and triangles for an STL; `pieces` is how
    // many missing pieces were saved beside it.
    void exported(bool ok, const QString &message, qint64 count, bool mesh, int pieces);
    // The result of a search for missing pieces; `problem` says why there are
    // none when something stood in the way. Volumes are in cubic millimetres.
    void piecesFound(int count, const QString &problem, double largestVolume, double totalVolume);
    // Whether a base was found to hide, each time one was looked for.
    void baseSought(bool found);

private:
    void run();
    void runReplay();
    void publish(const cv::Mat &left, const raptor::FrameReport &report, bool scanning, double fps);
    void post(std::function<void()> command);
    void drain();
    void publishCloud(raptor::ScanSession &session, const raptor::FrameReport &report, bool rebuild);
    QImage preview(const cv::Mat &left, const raptor::FrameReport &report) const;
    void steerPower(const std::vector<uint8_t> &strength);
    void applyBase();
    void publishPieces();

    QString m_replay;
    std::thread m_thread;
    std::atomic<bool> m_quit{false};
    std::atomic<bool> m_scanning{false};
    std::mutex m_mutex;
    std::vector<std::function<void()>> m_commands;
    std::shared_ptr<CloudBuffer> m_cloud = std::make_shared<CloudBuffer>();

    // Owned by the worker thread.
    std::unique_ptr<raptor::Scanner> m_scanner;
    std::unique_ptr<raptor::ScanSession> m_session;
    raptor::ScannerSettings m_settings;
    bool m_autoPower = true;
    bool m_hideBase = false;
    bool m_glossy = false;
    std::vector<raptor::Piece> m_pieces;
    size_t m_published = 0;
    bool m_rebuild = false;
    std::chrono::steady_clock::time_point m_rebuildMark = std::chrono::steady_clock::now();
    int m_dullHeld = 0;  // the last count of dull marker dots, shown for a moment after
    std::chrono::steady_clock::time_point m_dullMark;
};
