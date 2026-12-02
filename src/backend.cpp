#include "backend.h"

#include <cmath>

#include <QDateTime>
#include <QDir>
#include <QLocale>
#include <QStandardPaths>

#include "filepicker.h"
#include "portalfilepicker.h"

namespace {
// The cross lasers take a drive level between these two.
constexpr double MinCurrent = 100000, MaxCurrent = 1500000;
}

int Backend::powerFromCurrent(double current) {
    return int(std::lround(100 * (std::clamp(current, MinCurrent, MaxCurrent) - MinCurrent) / (MaxCurrent - MinCurrent)));
}

float Backend::currentFromPower(int percent) {
    return float(MinCurrent + std::clamp(percent, 0, 100) / 100.0 * (MaxCurrent - MinCurrent));
}

QUrl Backend::suggestedExport(const QString &directory, const QDateTime &when) {
    return QUrl::fromLocalFile(QDir(directory).filePath("scan-" + when.toString("yyyyMMdd-HHmm") + ".stl"));
}

Backend::Backend(FilePicker *picker, bool startWorker, const QString &replay, QObject *parent)
    : QObject(parent), m_picker(picker ? picker : new PortalFilePicker(this)) {
    m_worker.setReplay(replay);
    connect(&m_worker, &Worker::connectionChanged, this, [this](bool connected, const QString &detail) {
        m_connected = connected;
        m_deviceName = connected ? detail : QString();
        m_problem = connected ? QString() : detail;
        emit connectionChanged();
    });
    connect(&m_worker, &Worker::frameReady, this, &Backend::onFrame);
    connect(&m_worker, &Worker::exported, this, [this](bool ok, const QString &message, qint64 count, bool mesh, int pieces) {
        m_exporting = false;
        emit exportingChanged();
        if (!ok) {
            say(tr("Export failed: %1").arg(message));
            return;
        }
        m_unsaved = false;
        emit unsavedChanged();
        QString saved = mesh ? tr("%n triangles saved to %1", "", int(count)).arg(message)
                             : tr("%n points saved to %1", "", int(count)).arg(message);
        if (pieces > 0)
            saved += " " + tr("%n missing pieces saved beside it.", "", pieces);
        say(saved);
    });
    connect(&m_worker, &Worker::baseSought, this, [this](bool found) {
        // Only worth saying when it explains why nothing disappeared.
        const QString missing = tr("No flat surface to hide yet: scan more of what the object stands on.");
        if (!found && m_hideBase && !m_scanning)
            say(missing);
        else if (found && m_notice == missing)
            say(QString());
    });
    connect(&m_worker, &Worker::piecesFound, this, [this](int count, const QString &problem, double largest, double total) {
        const bool searched = m_findingPieces;
        m_findingPieces = false;
        m_pieceCount = count;
        m_largestPiece = largest / 1000;
        m_piecesVolume = total / 1000;
        emit piecesChanged();
        emit cloudChanged();
        if (!searched)
            return;  // the pieces were only cleared, by more scanning or a new scan
        if (!problem.isEmpty())
            say(problem);
        else if (count == 0)
            say(tr("No gaps found in the wall. Scan both sides of the wall around a break."));
        else
            say(tr("%n missing pieces rebuilt. Export saves each as its own STL.", "", count));
    });
    connect(m_picker, &FilePicker::exportSelected, this, [this](const QUrl &url) {
        m_exporting = true;
        emit exportingChanged();
        m_worker.exportScan(url.toLocalFile());
    });
    connect(m_picker, &FilePicker::failed, this, &Backend::say);
    if (startWorker)
        m_worker.start();
}

Backend::~Backend() {
    m_worker.stop();
}

void Backend::onFrame(const QImage &preview, const FrameStats &stats) {
    const bool grew = stats.cloudPoints != m_stats.cloudPoints;
    m_stats = stats;
    if (m_autoPower) {
        const int power = powerFromCurrent(stats.current);
        if (power != m_laserPower) {
            m_laserPower = power;
            emit settingsChanged();
        }
    }
    if (grew && stats.cloudPoints > 0 && !m_unsaved) {
        m_unsaved = true;
        emit unsavedChanged();
    }
    emit statsChanged();
    emit previewChanged(preview);
    emit cloudChanged();
}

void Backend::say(const QString &notice) {
    m_notice = notice;
    emit noticeChanged();
}

void Backend::setExposure(int microseconds) {
    microseconds = std::clamp(microseconds, 100, 3000);
    if (microseconds == m_exposure)
        return;
    m_exposure = microseconds;
    m_worker.setExposure(microseconds);
    emit settingsChanged();
}

void Backend::setLaserPower(int percent) {
    percent = std::clamp(percent, 0, 100);
    if (percent == m_laserPower)
        return;
    m_laserPower = percent;
    m_worker.setCurrent(currentFromPower(percent));
    emit settingsChanged();
}

void Backend::setAutoPower(bool on) {
    if (on == m_autoPower)
        return;
    m_autoPower = on;
    m_worker.setAutoPower(on);
    emit settingsChanged();
}

void Backend::setMarkerLight(int level) {
    level = std::clamp(level, 0, 100);
    if (level == m_markerLight)
        return;
    m_markerLight = level;
    m_worker.setMarkerLight(level);
    emit settingsChanged();
}

void Backend::setHideBase(bool hide) {
    if (hide == m_hideBase)
        return;
    m_hideBase = hide;
    say(QString());
    m_worker.setHideBase(hide);
    emit settingsChanged();
}

void Backend::setGlossy(bool glossy) {
    if (glossy == m_glossy)
        return;
    m_glossy = glossy;
    m_worker.setGlossy(glossy);
    emit settingsChanged();
}

void Backend::setRoundShape(bool round) {
    if (round == m_roundShape)
        return;
    m_roundShape = round;
    emit settingsChanged();
}

void Backend::setSeam(double millimetres) {
    millimetres = std::clamp(millimetres, 0.0, 2.0);
    if (std::abs(millimetres - m_seam) < 1e-6)
        return;
    m_seam = millimetres;
    emit settingsChanged();
}

void Backend::findPieces() {
    if (m_findingPieces || m_exporting || m_stats.cloudPoints == 0)
        return;
    // The search works on what has been scanned so far, so stop adding to it.
    if (m_scanning)
        toggleScan();
    m_findingPieces = true;
    emit piecesChanged();
    say(QString());
    m_worker.findPieces(m_roundShape, float(m_seam));
}

void Backend::toggleScan() {
    if (!m_connected)
        return;
    m_scanning = !m_scanning;
    m_worker.setScanning(m_scanning);
    emit scanningChanged();
    say(QString());
}

void Backend::newScan() {
    if (m_scanning) {
        m_scanning = false;
        m_worker.setScanning(false);
        emit scanningChanged();
    }
    m_worker.resetScan();
    m_stats.cloudPoints = 0;
    m_stats.mapMarkers = 0;
    m_findingPieces = false;
    m_unsaved = false;
    emit unsavedChanged();
    emit statsChanged();
    emit cloudChanged();
    say(QString());
}

void Backend::exportScan() {
    if (m_exporting || m_stats.cloudPoints == 0)
        return;
    // Stop adding points first: the file should hold what is on screen.
    if (m_scanning)
        toggleScan();
    QString directory = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
    if (!QDir(directory).exists())
        directory = QDir::homePath();
    m_picker->exportScan(suggestedExport(directory, QDateTime::currentDateTime()));
}
