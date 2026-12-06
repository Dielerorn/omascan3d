QT += core gui qml quick quickcontrols2 testlib dbus opengl
CONFIG += c++17 testcase
TARGET = omascan3d_tests
TEMPLATE = app

CONFIG += link_pkgconfig
packagesExist(opencv5) {
    QMAKE_CXXFLAGS += $$system(pkg-config --cflags opencv5)
    LIBS += -lopencv_core -lopencv_imgproc -lopencv_geometry -lopencv_stereo -lopencv_calib
} else {
    QMAKE_CXXFLAGS += $$system(pkg-config --cflags opencv4)
    LIBS += -lopencv_core -lopencv_imgproc -lopencv_calib3d
}
LIBS += -lpthread

INCLUDEPATH += ../src

HEADERS += \
    ../src/backend.h \
    ../src/calibration.h \
    ../src/capture.h \
    ../src/cloud.h \
    ../src/filepicker.h \
    ../src/laser.h \
    ../src/markers.h \
    ../src/mesh.h \
    ../src/portalfilepicker.h \
    ../src/protocol.h \
    ../src/recording.h \
    ../src/repair.h \
    ../src/scanner.h \
    ../src/session.h \
    ../src/theme.h \
    ../src/translator.h \
    ../src/worker.h

SOURCES += \
    omascan3d_tests.cpp \
    ../src/backend.cpp \
    ../src/calibration.cpp \
    ../src/capture.cpp \
    ../src/cloud.cpp \
    ../src/laser.cpp \
    ../src/markers.cpp \
    ../src/mesh.cpp \
    ../src/portalfilepicker.cpp \
    ../src/protocol.cpp \
    ../src/recording.cpp \
    ../src/repair.cpp \
    ../src/scanner.cpp \
    ../src/session.cpp \
    ../src/theme.cpp \
    ../src/translator.cpp \
    ../src/worker.cpp
