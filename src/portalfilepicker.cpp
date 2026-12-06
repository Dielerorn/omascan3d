// The portal request handling follows Omacut (MIT, David Heinemeier Hansson).
#include "portalfilepicker.h"

#include <QCoreApplication>
#include <QDBusArgument>
#include <QDBusConnection>
#include <QDBusInterface>
#include <QDBusMetaType>
#include <QDBusObjectPath>
#include <QDBusPendingCallWatcher>
#include <QDBusPendingReply>
#include <QFileInfo>
#include <QRandomGenerator>

namespace {

struct PortalFilterRule {
    uint type;
    QString pattern;
};
using PortalFilterRules = QList<PortalFilterRule>;

struct PortalFileFilter {
    QString name;
    PortalFilterRules rules;
};
using PortalFileFilters = QList<PortalFileFilter>;

QDBusArgument &operator<<(QDBusArgument &argument, const PortalFilterRule &rule) {
    argument.beginStructure();
    argument << rule.type << rule.pattern;
    argument.endStructure();
    return argument;
}

const QDBusArgument &operator>>(const QDBusArgument &argument, PortalFilterRule &rule) {
    argument.beginStructure();
    argument >> rule.type >> rule.pattern;
    argument.endStructure();
    return argument;
}

QDBusArgument &operator<<(QDBusArgument &argument, const PortalFileFilter &filter) {
    argument.beginStructure();
    argument << filter.name << filter.rules;
    argument.endStructure();
    return argument;
}

const QDBusArgument &operator>>(const QDBusArgument &argument, PortalFileFilter &filter) {
    argument.beginStructure();
    argument >> filter.name >> filter.rules;
    argument.endStructure();
    return argument;
}

}  // namespace

Q_DECLARE_METATYPE(PortalFilterRule)
Q_DECLARE_METATYPE(PortalFilterRules)
Q_DECLARE_METATYPE(PortalFileFilter)
Q_DECLARE_METATYPE(PortalFileFilters)

namespace {

PortalFileFilter stlFilter() {
    return {QCoreApplication::translate("PortalFilePicker", "Surface mesh (STL)"), {{0, QStringLiteral("*.stl")}}};
}

PortalFileFilter plyFilter() {
    return {QCoreApplication::translate("PortalFilePicker", "Point cloud (PLY)"), {{0, QStringLiteral("*.ply")}}};
}

QByteArray portalPathBytes(const QString &path) {
    QByteArray bytes = path.toUtf8();
    bytes.append('\0');
    return bytes;
}

const QString Service = QStringLiteral("org.freedesktop.portal.Desktop");
const QString RequestInterface = QStringLiteral("org.freedesktop.portal.Request");

}  // namespace

PortalFilePicker::PortalFilePicker(QObject *parent) : FilePicker(parent) {
    qDBusRegisterMetaType<PortalFilterRule>();
    qDBusRegisterMetaType<PortalFilterRules>();
    qDBusRegisterMetaType<PortalFileFilter>();
    qDBusRegisterMetaType<PortalFileFilters>();
}

bool PortalFilePicker::connectToRequestPath(const QString &path) {
    m_pendingPath = path;
    return QDBusConnection::sessionBus().connect(Service, m_pendingPath, RequestInterface, QStringLiteral("Response"),
                                                 this, SLOT(handleResponse(uint,QVariantMap)));
}

void PortalFilePicker::closePendingRequest() {
    if (m_pendingPath.isEmpty())
        return;
    QDBusInterface request(Service, m_pendingPath, RequestInterface, QDBusConnection::sessionBus());
    request.asyncCall(QStringLiteral("Close"));
}

void PortalFilePicker::exportScan(const QUrl &suggestedUrl) {
    // A request whose Response never arrives (the portal crashed with the
    // dialog up) must not wedge every later dialog behind it.
    if (m_pending) {
        closePendingRequest();
        clearPending();
    }

    QDBusConnection bus = QDBusConnection::sessionBus();
    QDBusInterface portal(Service, QStringLiteral("/org/freedesktop/portal/desktop"),
                          QStringLiteral("org.freedesktop.portal.FileChooser"), bus);
    if (!portal.isValid()) {
        emit failed(tr("The XDG desktop portal file chooser is not available."));
        return;
    }

    const QFileInfo target(suggestedUrl.toLocalFile());
    QVariantMap options;
    options.insert(QStringLiteral("accept_label"), tr("Export"));
    options.insert(QStringLiteral("modal"), true);
    options.insert(QStringLiteral("current_folder"), portalPathBytes(target.absolutePath()));
    options.insert(QStringLiteral("current_name"), target.fileName());
    options.insert(QStringLiteral("filters"), QVariant::fromValue(PortalFileFilters{stlFilter(), plyFilter()}));
    options.insert(QStringLiteral("current_filter"), QVariant::fromValue(stlFilter()));

    // Subscribe to the Response signal at the request path the portal will
    // derive from our handle_token before making the call, so a response
    // cannot slip past while the match rule is still being installed.
    const QString token = QStringLiteral("omascan3d_%1").arg(QRandomGenerator::global()->generate());
    options.insert(QStringLiteral("handle_token"), token);
    QString sender = bus.baseService().mid(1);
    sender.replace(QLatin1Char('.'), QLatin1Char('_'));
    const QString predictedPath = QStringLiteral("/org/freedesktop/portal/desktop/request/%1/%2").arg(sender, token);

    m_pending = true;
    if (!connectToRequestPath(predictedPath)) {
        clearPending();
        emit failed(tr("Could not listen for the portal file picker response."));
        return;
    }

    const int generation = ++m_pendingGeneration;
    auto *watcher = new QDBusPendingCallWatcher(
        portal.asyncCall(QStringLiteral("SaveFile"), QString(), tr("Export Scan"), options), this);
    m_pendingWatcher = watcher;
    connect(watcher, &QDBusPendingCallWatcher::finished, this, [this, watcher, generation]() {
        QDBusPendingReply<QDBusObjectPath> reply = *watcher;
        watcher->deleteLater();
        if (m_pendingWatcher == watcher)
            m_pendingWatcher = nullptr;
        // Superseded by a newer request, or already answered.
        if (generation != m_pendingGeneration || !m_pending)
            return;
        if (reply.isError()) {
            clearPending();
            emit failed(tr("The portal file picker failed: %1").arg(reply.error().message()));
            return;
        }
        // Old portal versions can hand back a different request path than
        // the handle_token predicts; move the subscription over if so.
        const QString actualPath = reply.value().path();
        if (actualPath != m_pendingPath) {
            QDBusConnection::sessionBus().disconnect(Service, m_pendingPath, RequestInterface,
                                                     QStringLiteral("Response"), this,
                                                     SLOT(handleResponse(uint,QVariantMap)));
            if (!connectToRequestPath(actualPath)) {
                clearPending();
                emit failed(tr("Could not listen for the portal file picker response."));
            }
        }
    });
}

void PortalFilePicker::handleResponse(uint response, const QVariantMap &results) {
    clearPending();
    if (response != 0)
        return;
    const QStringList uris = results.value(QStringLiteral("uris")).toStringList();
    if (uris.isEmpty())
        return;
    QUrl url(uris.first());
    // The portal returns the name as typed. The extension picks the format:
    // .ply saves the points, anything else the surface as STL.
    if (!url.path().endsWith(QStringLiteral(".ply"), Qt::CaseInsensitive) &&
        !url.path().endsWith(QStringLiteral(".stl"), Qt::CaseInsensitive))
        url.setPath(url.path() + QStringLiteral(".stl"));
    emit exportSelected(url);
}

void PortalFilePicker::clearPending() {
    if (m_pendingWatcher) {
        m_pendingWatcher->deleteLater();
        m_pendingWatcher = nullptr;
    }
    if (!m_pendingPath.isEmpty())
        QDBusConnection::sessionBus().disconnect(Service, m_pendingPath, RequestInterface, QStringLiteral("Response"),
                                                 this, SLOT(handleResponse(uint,QVariantMap)));
    m_pendingPath.clear();
    m_pending = false;
}
