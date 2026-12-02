#include "previewitem.h"

#include <QPainter>

#include "backend.h"

PreviewItem::PreviewItem(QQuickItem *parent) : QQuickPaintedItem(parent) {}

void PreviewItem::setSource(QObject *source) {
    if (source == m_source)
        return;
    m_source = source;
    if (auto *backend = qobject_cast<Backend *>(source))
        connect(backend, &Backend::previewChanged, this, &PreviewItem::setImage);
    emit sourceChanged();
}

void PreviewItem::setImage(const QImage &image) {
    m_image = image;
    update();
}

void PreviewItem::paint(QPainter *painter) {
    if (m_image.isNull())
        return;
    // Fit the whole picture, centred.
    const QSizeF fitted = QSizeF(m_image.size()).scaled(size(), Qt::KeepAspectRatio);
    const QRectF target((width() - fitted.width()) / 2, (height() - fitted.height()) / 2, fitted.width(), fitted.height());
    painter->setRenderHint(QPainter::SmoothPixmapTransform);
    painter->drawImage(target, m_image);
}
