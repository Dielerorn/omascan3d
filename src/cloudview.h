#pragma once

// The 3D view of the scan: every point drawn with depth-edge shading, the
// marker map, and where the scanner currently is. Drag orbits, the wheel
// zooms, a right or middle drag pans.

#include <memory>

#include <QQuickFramebufferObject>
#include <QVector3D>

struct CloudBuffer;

class CloudView : public QQuickFramebufferObject {
    Q_OBJECT
    Q_PROPERTY(QObject *source READ source WRITE setSource NOTIFY sourceChanged)
    Q_PROPERTY(QColor accent READ accent WRITE setAccent NOTIFY accentChanged)

public:
    explicit CloudView(QQuickItem *parent = nullptr);

    Renderer *createRenderer() const override;

    QObject *source() const { return m_source; }
    void setSource(QObject *source);
    QColor accent() const { return m_accent; }
    void setAccent(const QColor &accent);

    // Frames the whole scan again, seen from where the scan started.
    Q_INVOKABLE void resetView();

    struct Camera {
        float yaw = 0, pitch = 0;   // degrees
        float distance = 0;         // 0: fit to the scan
        QVector3D pan;              // offset from the scan's centre, in view axes
        bool follow = true;         // keep the centre on the scan as it grows
    };
    const Camera &camera() const { return m_camera; }
    std::shared_ptr<CloudBuffer> buffer() const { return m_buffer; }

signals:
    void sourceChanged();
    void accentChanged();

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    QObject *m_source = nullptr;
    std::shared_ptr<CloudBuffer> m_buffer;
    QColor m_accent{"#FFD60A"};
    Camera m_camera;
    QPointF m_last;
    Qt::MouseButton m_button = Qt::NoButton;
};
