#pragma once

// The scanner as the rest of the app uses it: found, configured for a laser
// pattern, streaming matched stereo pairs, and put back to rest afterwards.

#include <memory>
#include <string>

#include "calibration.h"
#include "capture.h"
#include "protocol.h"
#include "session.h"

namespace raptor {

struct ScannerSettings {
    Pattern pattern = Pattern::Cross;
    int width = 1920, height = 1200, fps = 30;
    int exposure = 1000;      // sensor exposure and laser pulse, microseconds (100-3000)
    float current = 400000;   // cross-line laser drive (100000-1500000)
    int markerLight = 50;     // blue LED ring, 0-100
};

class Scanner {
public:
    // Throws when no scanner is connected or it cannot be opened.
    Scanner();
    ~Scanner();

    static bool present();

    Version version() { return m_device->version(); }
    Calibration calibration() { return Calibration::fromDevice(*m_device); }
    Device &device() { return *m_device; }

    void start(const ScannerSettings &settings);
    void stop();
    bool streaming() const { return bool(m_camera); }
    bool read(StereoPair &pair, int timeoutMs, bool latest = false);
    int dropped() const { return m_camera ? m_camera->dropped() : 0; }

    // These take effect on the running stream.
    void setExposure(int microseconds);
    void setCurrent(float current);
    void setMarkerLight(int level);

private:
    void lightsOff() noexcept;

    DeviceNodes m_nodes;
    std::unique_ptr<Device> m_device;
    std::unique_ptr<StereoCamera> m_camera;
    ScannerSettings m_settings;
};

}  // namespace raptor
