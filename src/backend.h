#pragma once

// The window's view of the scanner: what it is doing, and the few things the
// user can ask of it.

#include <memory>

#include <QImage>
#include <QObject>
#include <QUrl>

#include "worker.h"

class FilePicker;

class Backend : public QObject {
    Q_OBJECT
    Q_PROPERTY(bool connected READ connected NOTIFY connectionChanged)
    Q_PROPERTY(QString deviceName READ deviceName NOTIFY connectionChanged)
    Q_PROPERTY(QString problem READ problem NOTIFY connectionChanged)
    Q_PROPERTY(bool scanning READ scanning NOTIFY scanningChanged)
    Q_PROPERTY(bool tracked READ tracked NOTIFY statsChanged)
    Q_PROPERTY(int markersSeen READ markersSeen NOTIFY statsChanged)
    Q_PROPERTY(int markersMatched READ markersMatched NOTIFY statsChanged)
    Q_PROPERTY(int markersDull READ markersDull NOTIFY statsChanged)
    Q_PROPERTY(int mapMarkers READ mapMarkers NOTIFY statsChanged)
    Q_PROPERTY(double distance READ distance NOTIFY statsChanged)
    Q_PROPERTY(double markerError READ markerError NOTIFY statsChanged)
    Q_PROPERTY(int laserPoints READ laserPoints NOTIFY statsChanged)
    Q_PROPERTY(int points READ points NOTIFY statsChanged)
    Q_PROPERTY(double fps READ fps NOTIFY statsChanged)
    Q_PROPERTY(int exposure READ exposure WRITE setExposure NOTIFY settingsChanged)
    Q_PROPERTY(int laserPower READ laserPower WRITE setLaserPower NOTIFY settingsChanged)
    Q_PROPERTY(bool autoPower READ autoPower WRITE setAutoPower NOTIFY settingsChanged)
    Q_PROPERTY(int markerLight READ markerLight WRITE setMarkerLight NOTIFY settingsChanged)
    Q_PROPERTY(bool hideBase READ hideBase WRITE setHideBase NOTIFY settingsChanged)
    Q_PROPERTY(bool glossy READ glossy WRITE setGlossy NOTIFY settingsChanged)
    Q_PROPERTY(bool roundShape READ roundShape WRITE setRoundShape NOTIFY settingsChanged)
    Q_PROPERTY(double seam READ seam WRITE setSeam NOTIFY settingsChanged)
    Q_PROPERTY(int pieceCount READ pieceCount NOTIFY piecesChanged)
    Q_PROPERTY(double largestPiece READ largestPiece NOTIFY piecesChanged)
    Q_PROPERTY(double piecesVolume READ piecesVolume NOTIFY piecesChanged)
    Q_PROPERTY(bool findingPieces READ findingPieces NOTIFY piecesChanged)
    Q_PROPERTY(bool unsaved READ unsaved NOTIFY unsavedChanged)
    Q_PROPERTY(bool exporting READ exporting NOTIFY exportingChanged)
    Q_PROPERTY(QString notice READ notice NOTIFY noticeChanged)

public:
    // Tests pass their own picker and keep the worker from starting.
    explicit Backend(FilePicker *picker = nullptr, bool startWorker = true, const QString &replay = {},
                     QObject *parent = nullptr);
    ~Backend() override;

    bool connected() const { return m_connected; }
    QString deviceName() const { return m_deviceName; }
    QString problem() const { return m_problem; }
    bool scanning() const { return m_scanning; }
    bool tracked() const { return m_stats.tracked; }
    int markersSeen() const { return m_stats.markersSeen; }
    int markersMatched() const { return m_stats.markersMatched; }
    int markersDull() const { return m_stats.markersDull; }
    int mapMarkers() const { return m_stats.mapMarkers; }
    double distance() const { return m_stats.distance; }
    double markerError() const { return m_stats.markerRms; }
    int laserPoints() const { return m_stats.laserPoints; }
    int points() const { return int(m_stats.cloudPoints); }
    double fps() const { return m_stats.fps; }
    int exposure() const { return m_exposure; }
    int laserPower() const { return m_laserPower; }
    bool autoPower() const { return m_autoPower; }
    int markerLight() const { return m_markerLight; }
    bool hideBase() const { return m_hideBase; }
    bool glossy() const { return m_glossy; }
    bool roundShape() const { return m_roundShape; }
    double seam() const { return m_seam; }
    int pieceCount() const { return m_pieceCount; }
    // Cubic centimetres.
    double largestPiece() const { return m_largestPiece; }
    double piecesVolume() const { return m_piecesVolume; }
    bool findingPieces() const { return m_findingPieces; }
    bool unsaved() const { return m_unsaved; }
    bool exporting() const { return m_exporting; }
    QString notice() const { return m_notice; }

    void setExposure(int microseconds);
    void setLaserPower(int percent);
    void setAutoPower(bool on);
    void setMarkerLight(int level);
    void setHideBase(bool hide);
    void setGlossy(bool glossy);
    void setRoundShape(bool round);
    void setSeam(double millimetres);

    Q_INVOKABLE void toggleScan();
    Q_INVOKABLE void newScan();
    Q_INVOKABLE void exportScan();
    Q_INVOKABLE void findPieces();

    std::shared_ptr<CloudBuffer> cloud() const { return m_worker.cloud(); }

    static int powerFromCurrent(double current);
    static float currentFromPower(int percent);
    static QUrl suggestedExport(const QString &directory, const QDateTime &when);

signals:
    void connectionChanged();
    void scanningChanged();
    void statsChanged();
    void settingsChanged();
    void unsavedChanged();
    void exportingChanged();
    void noticeChanged();
    void piecesChanged();
    void previewChanged(const QImage &image);
    void cloudChanged();

private:
    void onFrame(const QImage &preview, const FrameStats &stats);
    void say(const QString &notice);

    Worker m_worker;
    FilePicker *m_picker;
    bool m_connected = false, m_scanning = false, m_unsaved = false, m_exporting = false;
    QString m_deviceName, m_problem, m_notice;
    FrameStats m_stats;
    int m_exposure = 1000, m_laserPower = 21, m_markerLight = 50;
    bool m_autoPower = true, m_hideBase = false;
    bool m_glossy = false, m_roundShape = false, m_findingPieces = false;
    double m_seam = 0.5, m_largestPiece = 0, m_piecesVolume = 0;
    int m_pieceCount = 0;
};
