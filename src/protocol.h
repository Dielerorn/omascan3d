#pragma once

// The scanner's command channel: Orbbec's host protocol carried over a UVC
// extension unit on the first camera function. See docs/PROTOCOL.md.

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace raptor {

// Property ids answered by firmware 1.4.8; names are the vendor SDK's.
namespace prop {
enum : uint32_t {
    Laser = 3,
    LaserPulseWidth = 4,
    LaserCurrent = 5,
    LaserLine = 151,
    Laser2 = 152,
    Laser3 = 153,
    Laser2Current = 154,
    Laser3Current = 155,
    LightRgbWhite = 156,
    LightIrWhite = 157,
    LightIrBlue = 158,
    LightIrBlueLevel = 161,
    LineLaserModeSwitch = 192,
    IrExposure = 2026,
};
}

struct DeviceNodes {
    std::string right;  // USB interface 0: right mono camera and the command channel
    std::string left;   // USB interface 2: left mono camera
    std::string color;  // USB interface 4
    bool valid() const { return !right.empty() && !left.empty(); }
};

DeviceNodes findNodes();

class DeviceError : public std::runtime_error {
public:
    DeviceError(int code, const std::string &what);
    int code;
};

struct Version {
    std::string firmware, hardware, chip, serial, name;
};

class Device {
public:
    explicit Device(const std::string &node);
    ~Device();
    Device(const Device &) = delete;
    Device &operator=(const Device &) = delete;

    std::array<int32_t, 5> range(uint32_t id);  // current, max, min, default, step
    int32_t get(uint32_t id) { return range(id)[0]; }
    float getFloat(uint32_t id);
    void set(uint32_t id, int32_t value);
    void setFloat(uint32_t id, float value);
    // Like set(), for switches that only matter in some modes.
    bool trySet(uint32_t id, int32_t value) noexcept;

    std::vector<uint8_t> structure(uint32_t id);
    std::vector<uint8_t> list(uint32_t id);
    std::vector<uint8_t> flash(uint32_t address, uint32_t size);

    Version version();
    std::vector<float> temperatures();
    std::vector<std::pair<std::string, std::vector<uint8_t>>> modes();
    std::string currentMode();
    // No stream may be running while the mode changes.
    void setMode(const std::string &name);

private:
    std::pair<int, std::vector<uint8_t>> command(uint16_t opcode, const std::vector<uint8_t> &payload,
                                                 size_t replyLength = 64);
    void query(uint8_t selector, uint8_t request, std::vector<uint8_t> &buffer);

    int m_fd = -1;
    uint16_t m_requestId = 0;
};

}  // namespace raptor
