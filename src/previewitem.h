#pragma once

// The live camera picture, with what the scanner recognised drawn over it.

#include <QImage>
#include <QQuickPaintedItem>

class PreviewItem : public QQuickPaintedItem {
    Q_OBJECT
    Q_PROPERTY(QObject *source READ source WRITE setSource NOTIFY sourceChanged)

public:
    explicit PreviewItem(QQuickItem *parent = nullptr);

    void paint(QPainter *painter) override;
    QObject *source() const { return m_source; }
    void setSource(QObject *source);

public slots:
    void setImage(const QImage &image);

signals:
    void sourceChanged();

private:
    QObject *m_source = nullptr;
    QImage m_image;
};
