QT += core gui qml quick quickcontrols2 dbus opengl

CONFIG += c++17 release
TARGET = omascan3d
TEMPLATE = app

# OpenCV 5 split calib3d into geometry, stereo and calib; link only what the
# scanner maths uses rather than every module pkg-config lists.
CONFIG += link_pkgconfig
packagesExist(opencv5) {
    QMAKE_CXXFLAGS += $$system(pkg-config --cflags opencv5)
    LIBS += -lopencv_core -lopencv_imgproc -lopencv_geometry -lopencv_stereo -lopencv_calib
} else {
    QMAKE_CXXFLAGS += $$system(pkg-config --cflags opencv4)
    LIBS += -lopencv_core -lopencv_imgproc -lopencv_calib3d
}
QMAKE_CXXFLAGS_RELEASE -= -O2
QMAKE_CXXFLAGS_RELEASE += -O3
LIBS += -lpthread

HEADERS += \
    src/backend.h \
    src/calibration.h \
    src/capture.h \
    src/cli.h \
    src/cloud.h \
    src/cloudview.h \
    src/filepicker.h \
    src/laser.h \
    src/markers.h \
    src/mesh.h \
    src/portalfilepicker.h \
    src/previewitem.h \
    src/protocol.h \
    src/recording.h \
    src/repair.h \
    src/scanner.h \
    src/session.h \
    src/theme.h \
    src/translator.h \
    src/worker.h

SOURCES += \
    src/main.cpp \
    src/backend.cpp \
    src/calibration.cpp \
    src/capture.cpp \
    src/cli.cpp \
    src/cloud.cpp \
    src/cloudview.cpp \
    src/laser.cpp \
    src/markers.cpp \
    src/mesh.cpp \
    src/portalfilepicker.cpp \
    src/previewitem.cpp \
    src/protocol.cpp \
    src/recording.cpp \
    src/repair.cpp \
    src/scanner.cpp \
    src/session.cpp \
    src/theme.cpp \
    src/translator.cpp \
    src/worker.cpp

RESOURCES += src/resources.qrc
