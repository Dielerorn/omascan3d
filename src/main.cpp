// omascan3d — 3D scanning with the Creality Raptor Pro.

#include <cstdio>

#include <QCoreApplication>
#include <QGuiApplication>
#include <QIcon>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>
#include <QQuickWindow>
#include <QStringList>
#include <QSurfaceFormat>
#include <QTimer>
#include <QUrl>

#include "backend.h"
#include "cli.h"
#include "cloudview.h"
#include "previewitem.h"
#include "theme.h"
#include "translator.h"

int main(int argc, char *argv[]) {
    QStringList arguments;
    for (int i = 1; i < argc; ++i)
        arguments << QString::fromLocal8Bit(argv[i]);

    // The headless commands need no display.
    if (cli::handles(arguments)) {
        QCoreApplication app(argc, argv);
        app.setApplicationName("omascan3d");
        return cli::run(arguments);
    }

    // The 3D view draws with OpenGL directly, so the scene graph has to as
    // well, on a core profile new enough for float render targets. Desktop
    // OpenGL has to be asked for by name: on Wayland Qt otherwise takes the
    // version and profile to mean OpenGL ES, and no such context exists.
    QQuickWindow::setGraphicsApi(QSGRendererInterface::OpenGL);
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);

    QGuiApplication app(argc, argv);
    app.setApplicationName("omascan3d");
    app.setApplicationVersion("0.1.0");

    // Matches the window to omascan3d.desktop, so the compositor (Wayland app_id)
    // and the launcher pick up the installed icon.
    app.setDesktopFileName("omascan3d");
    app.setWindowIcon(QIcon::fromTheme("omascan3d"));

    // Without that context Qt aborts when the window first draws. Find out
    // now and say why instead.
    {
        QOpenGLContext probe;
        probe.setFormat(format);
        if (!probe.create()) {
            std::fprintf(stderr, "omascan3d: this display offers no OpenGL 3.3 core context, which the 3D view needs.\n"
                                 "The commands without a window still work: see omascan3d help.\n");
            return 1;
        }
    }

    QQuickStyle::setStyle("Material");

    // Installed before anything is translated, and every qsTr() binding is
    // re-evaluated when the Omarchy language changes.
    Translator translator;
    app.installTranslator(&translator);

    qmlRegisterType<CloudView>("Omascan3D", 1, 0, "CloudView");
    qmlRegisterType<PreviewItem>("Omascan3D", 1, 0, "PreviewItem");

    // `omascan3d open --replay DIR` plays a recording back in place of the
    // scanner; with --screenshot FILE the window saves a picture of itself
    // after --after seconds and quits, which is how the README's is made.
    // --scan, --hide-base, --glossy, --round and --find-pieces-at SECONDS
    // set the window up the way the keys would.
    auto option = [&](const QString &name) {
        const int at = arguments.indexOf(name);
        return at >= 0 && at + 1 < arguments.size() ? arguments.at(at + 1) : QString();
    };
    const QString replay = option("--replay"), screenshot = option("--screenshot");

    Theme theme;
    Backend backend(nullptr, true, replay);

    QQmlApplicationEngine engine;
    QObject::connect(&translator, &Translator::changed, &engine, &QQmlEngine::retranslate);
    engine.rootContext()->setContextProperty("translator", &translator);
    engine.rootContext()->setContextProperty("theme", &theme);
    engine.rootContext()->setContextProperty("backend", &backend);
    engine.load(QUrl("qrc:/Main.qml"));
    if (engine.rootObjects().isEmpty())
        return 1;

    if (arguments.contains("--hide-base"))
        backend.setHideBase(true);
    if (arguments.contains("--glossy"))
        backend.setGlossy(true);
    if (arguments.contains("--round"))
        backend.setRoundShape(true);
    if (!option("--find-pieces-at").isEmpty())
        QTimer::singleShot(int(option("--find-pieces-at").toDouble() * 1000), &backend, &Backend::findPieces);
    if (arguments.contains("--scan"))
        QTimer::singleShot(500, &backend, &Backend::toggleScan);
    if (!screenshot.isEmpty()) {
        const double after = option("--after").isEmpty() ? 5 : option("--after").toDouble();
        // --hover X,Y rests the pointer there first, to get a tooltip in the picture.
        const QStringList hover = option("--hover").split(',');
        if (hover.size() == 2)
            QTimer::singleShot(int(after * 1000) - 1500, &app, [&engine, hover] {
                auto *window = qobject_cast<QQuickWindow *>(engine.rootObjects().first());
                const QPointF at(hover[0].toDouble(), hover[1].toDouble());
                QMouseEvent move(QEvent::MouseMove, at, window->mapToGlobal(at), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
                QCoreApplication::sendEvent(window, &move);
            });
        QTimer::singleShot(int(after * 1000), &app, [&] {
            auto *window = qobject_cast<QQuickWindow *>(engine.rootObjects().first());
            const bool saved = window && window->grabWindow().save(screenshot);
            app.exit(saved ? 0 : 1);
        });
    }

    return app.exec();
}
