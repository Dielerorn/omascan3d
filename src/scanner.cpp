#include "scanner.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <thread>

namespace raptor {

namespace {
const char *LaserMode = "Laser Lines Scan";
}

bool Scanner::present() {
    return findNodes().valid();
}

Scanner::Scanner() : m_nodes(findNodes()) {
    if (!m_nodes.valid())
        throw std::runtime_error("no Raptor Pro is connected");
    m_device = std::make_unique<Device>(m_nodes.right);
}

Scanner::~Scanner() {
    try {
        stop();
    } catch (const std::exception &) {
        // Unplugged mid-scan: there is nothing left to switch off.
    }
}

void Scanner::lightsOff() noexcept {
    for (const uint32_t id : {prop::LaserLine, prop::Laser2, prop::Laser3, prop::LightIrBlue})
        m_device->trySet(id, 0);
}

void Scanner::start(const ScannerSettings &settings) {
    stop();
    m_settings = settings;
    if (m_device->currentMode() != LaserMode) {
        m_device->setMode(LaserMode);
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
    }
    const int exposure = std::clamp(settings.exposure, 100, 3000);
    m_device->set(prop::IrExposure, exposure);
    m_device->set(prop::LaserPulseWidth, exposure);
    if (settings.pattern == Pattern::Cross) {
        m_device->set(prop::LineLaserModeSwitch, 1);
        m_device->set(prop::Laser, 0);
        m_device->setFloat(prop::Laser2Current, settings.current);
        m_device->setFloat(prop::Laser3Current, settings.current);
        // With both on, the firmware fires them on alternate frames.
        m_device->set(prop::Laser2, 1);
        m_device->set(prop::Laser3, 1);
    } else {
        m_device->set(prop::LineLaserModeSwitch, 0);
        m_device->set(prop::Laser2, 0);
        m_device->set(prop::Laser3, 0);
        m_device->set(prop::Laser, 1);
    }
    setMarkerLight(settings.markerLight);

    m_camera = std::make_unique<StereoCamera>(m_nodes.left, m_nodes.right, settings.width, settings.height, settings.fps);
    m_camera->setGain(1000);
    m_camera->start();
    m_device->set(prop::LaserLine, 1);
}

void Scanner::stop() {
    if (!m_device)
        return;
    lightsOff();
    m_camera.reset();
}

bool Scanner::read(StereoPair &pair, int timeoutMs, bool latest) {
    if (!m_camera)
        throw std::runtime_error("the scanner is not streaming");
    return m_camera->read(pair, timeoutMs, latest);
}

void Scanner::setExposure(int microseconds) {
    m_settings.exposure = std::clamp(microseconds, 100, 3000);
    m_device->set(prop::IrExposure, m_settings.exposure);
    m_device->set(prop::LaserPulseWidth, m_settings.exposure);
}

void Scanner::setCurrent(float current) {
    m_settings.current = std::clamp(current, 100000.f, 1500000.f);
    m_device->setFloat(prop::Laser2Current, m_settings.current);
    m_device->setFloat(prop::Laser3Current, m_settings.current);
}

void Scanner::setMarkerLight(int level) {
    m_settings.markerLight = std::clamp(level, 0, 100);
    if (m_settings.markerLight > 0) {
        m_device->set(prop::LightIrBlueLevel, m_settings.markerLight);
        m_device->set(prop::LightIrBlue, 1);
    } else {
        m_device->trySet(prop::LightIrBlue, 0);
    }
}

}  // namespace raptor
