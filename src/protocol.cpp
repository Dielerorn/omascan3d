#include "protocol.h"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <linux/usb/video.h>
#include <linux/uvcvideo.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace raptor {

namespace {

constexpr uint16_t RequestMagic = 0x4D47, ResponseMagic = 0x4252;
constexpr uint8_t Unit = 4;
constexpr int VendorId = 0x2BC5, ProductId = 0x0C03;

enum Opcode : uint16_t {
    GetProperty = 1,
    SetProperty = 2,
    GetStructure = 3,
    ReadFlash = 25,
    SetStructureV11 = 28,
    InitReadList = 29,
    ReadList = 30,
    FinishReadList = 31,
};

// The three controls of the extension unit, smallest first.
struct Control {
    uint8_t selector;
    size_t size;
};
constexpr Control Controls[] = {{2, 64}, {1, 512}, {3, 1024}};

const Control &controlFor(size_t bytes) {
    for (const auto &c : Controls)
        if (bytes <= c.size)
            return c;
    throw std::length_error("request does not fit a control");
}

template <typename T> void put(std::vector<uint8_t> &out, T value) {
    const auto *p = reinterpret_cast<const uint8_t *>(&value);
    out.insert(out.end(), p, p + sizeof(T));
}

template <typename T> T at(const std::vector<uint8_t> &data, size_t offset) {
    T value{};
    if (offset + sizeof(T) <= data.size())
        std::memcpy(&value, data.data() + offset, sizeof(T));
    return value;
}

std::string text(const std::vector<uint8_t> &data, size_t offset, size_t length) {
    if (offset >= data.size())
        return {};
    length = std::min(length, data.size() - offset);
    const char *begin = reinterpret_cast<const char *>(data.data() + offset);
    return std::string(begin, strnlen(begin, length));
}

std::string readLine(const std::filesystem::path &path) {
    std::ifstream file(path);
    std::string line;
    std::getline(file, line);
    return line;
}

const char *errorName(int code) {
    switch (code) {
    case 1: return "invalid request";
    case 2: return "unsupported";
    case 3: return "busy";
    case 4: return "forbidden";
    case 5: return "command failed";
    case 6: return "not found";
    default: return "unknown";
    }
}

}  // namespace

DeviceError::DeviceError(int code, const std::string &what)
    : std::runtime_error(what + ": " + errorName(code)), code(code) {}

DeviceNodes findNodes() {
    DeviceNodes nodes;
    std::error_code ec;
    for (const auto &entry : std::filesystem::directory_iterator("/sys/class/video4linux", ec)) {
        const auto path = entry.path();
        // Every UVC function has a capture node (index 0) and a metadata node.
        if (readLine(path / "index") != "0")
            continue;
        const auto interface = std::filesystem::canonical(path / "device", ec);
        if (ec)
            continue;
        const auto usb = interface.parent_path();
        try {
            if (std::stoi(readLine(usb / "idVendor"), nullptr, 16) != VendorId ||
                std::stoi(readLine(usb / "idProduct"), nullptr, 16) != ProductId)
                continue;
            const int number = std::stoi(readLine(interface / "bInterfaceNumber"), nullptr, 16);
            const std::string node = "/dev/" + path.filename().string();
            if (number == 0)
                nodes.right = node;
            else if (number == 2)
                nodes.left = node;
            else if (number == 4)
                nodes.color = node;
        } catch (const std::exception &) {
            continue;
        }
    }
    return nodes;
}

Device::Device(const std::string &node) {
    m_fd = ::open(node.c_str(), O_RDWR);
    if (m_fd < 0)
        throw std::runtime_error("cannot open " + node + ": " + std::strerror(errno));
}

Device::~Device() {
    if (m_fd >= 0)
        ::close(m_fd);
}

void Device::query(uint8_t selector, uint8_t request, std::vector<uint8_t> &buffer) {
    uvc_xu_control_query q{};
    q.unit = Unit;
    q.selector = selector;
    q.query = request;
    q.size = static_cast<uint16_t>(buffer.size());
    q.data = buffer.data();
    for (int attempt = 0;; ++attempt) {
        if (::ioctl(m_fd, UVCIOC_CTRL_QUERY, &q) == 0)
            return;
        const bool transient = errno == EAGAIN || errno == EBUSY || errno == EPIPE;
        if (!transient || attempt >= 7)
            throw std::runtime_error(std::string("scanner control transfer failed: ") + std::strerror(errno));
        std::this_thread::sleep_for(std::chrono::milliseconds(10 * (attempt + 1)));
    }
}

std::pair<int, std::vector<uint8_t>> Device::command(uint16_t opcode, const std::vector<uint8_t> &payload,
                                                     size_t replyLength) {
    std::vector<uint8_t> request;
    const size_t padded = payload.size() + (payload.size() & 1);
    put<uint16_t>(request, RequestMagic);
    put<uint16_t>(request, static_cast<uint16_t>(padded / 2));
    put<uint16_t>(request, opcode);
    put<uint16_t>(request, ++m_requestId);
    request.insert(request.end(), payload.begin(), payload.end());
    request.resize(8 + padded, 0);

    const auto &out = controlFor(request.size());
    request.resize(out.size, 0);
    query(out.selector, UVC_SET_CUR, request);

    const auto &in = controlFor(replyLength);
    std::vector<uint8_t> reply(in.size);
    for (int attempt = 0; attempt < 50; ++attempt) {
        std::fill(reply.begin(), reply.end(), 0);
        query(in.selector, UVC_GET_CUR, reply);
        if (at<uint16_t>(reply, 0) != ResponseMagic)
            throw std::runtime_error("scanner did not answer command " + std::to_string(opcode));
        const int error = at<uint16_t>(reply, 8);
        if (error == 3) {  // busy
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        const size_t bytes = at<uint16_t>(reply, 2) * 2u;
        const size_t length = std::min(bytes >= 2 ? bytes - 2 : 0, reply.size() - 10);
        return {error, std::vector<uint8_t>(reply.begin() + 10, reply.begin() + 10 + length)};
    }
    return {3, {}};
}

std::array<int32_t, 5> Device::range(uint32_t id) {
    std::vector<uint8_t> payload;
    put(payload, id);
    auto [error, data] = command(GetProperty, payload);
    if (error)
        throw DeviceError(error, "get property " + std::to_string(id));
    std::array<int32_t, 5> values{};
    for (size_t i = 0; i < values.size(); ++i)
        values[i] = at<int32_t>(data, i * 4);
    return values;
}

float Device::getFloat(uint32_t id) {
    const int32_t raw = get(id);
    float value;
    std::memcpy(&value, &raw, sizeof value);
    return value;
}

void Device::set(uint32_t id, int32_t value) {
    std::vector<uint8_t> payload;
    put(payload, id);
    put(payload, value);
    auto [error, data] = command(SetProperty, payload);
    if (error)
        throw DeviceError(error, "set property " + std::to_string(id));
}

void Device::setFloat(uint32_t id, float value) {
    int32_t raw;
    std::memcpy(&raw, &value, sizeof raw);
    set(id, raw);
}

bool Device::trySet(uint32_t id, int32_t value) noexcept {
    try {
        set(id, value);
        return true;
    } catch (const std::exception &) {
        return false;
    }
}

std::vector<uint8_t> Device::structure(uint32_t id) {
    std::vector<uint8_t> payload;
    put(payload, id);
    auto [error, data] = command(GetStructure, payload, 1024);
    if (error)
        throw DeviceError(error, "get structure " + std::to_string(id));
    return data;
}

std::vector<uint8_t> Device::list(uint32_t id) {
    std::vector<uint8_t> payload;
    put(payload, id);
    auto [error, head] = command(InitReadList, payload);
    if (error)
        throw DeviceError(error, "list " + std::to_string(id));
    const uint32_t size = at<uint32_t>(head, 2);
    std::vector<uint8_t> out;
    std::exception_ptr failure;
    try {
        while (out.size() < size) {
            const uint32_t chunk = std::min<uint32_t>(252, size - out.size());
            std::vector<uint8_t> read;
            put(read, id);
            put(read, static_cast<uint32_t>(out.size()));
            put(read, chunk);
            auto [readError, data] = command(ReadList, read, 1024);
            if (readError)
                throw DeviceError(readError, "list " + std::to_string(id));
            if (data.size() < chunk)
                throw std::runtime_error("scanner sent a short list reply");
            out.insert(out.end(), data.begin(), data.begin() + chunk);
        }
    } catch (...) {
        failure = std::current_exception();
    }
    command(FinishReadList, payload);
    if (failure)
        std::rethrow_exception(failure);
    return out;
}

std::vector<uint8_t> Device::flash(uint32_t address, uint32_t size) {
    std::vector<uint8_t> out;
    while (out.size() < size) {
        uint32_t chunk = std::min<uint32_t>(512, size - out.size());
        chunk += chunk & 1;
        std::vector<uint8_t> payload;
        put(payload, static_cast<uint32_t>(address + out.size()));
        put(payload, static_cast<uint16_t>(chunk / 2));
        auto [error, data] = command(ReadFlash, payload, 1024);
        if (error)
            throw DeviceError(error, "read flash");
        if (data.size() < chunk)
            throw std::runtime_error("scanner sent a short flash reply");
        out.insert(out.end(), data.begin(), data.begin() + chunk);
    }
    out.resize(size);
    return out;
}

Version Device::version() {
    const auto d = structure(1000);
    Version v;
    v.firmware = text(d, 0, 16);
    v.hardware = text(d, 16, 16);
    v.chip = text(d, 48, 16);
    v.serial = text(d, 80, 16);
    // The product name spills from the device-name field into the next one.
    v.name = text(d, 100, 16) + text(d, 116, 16);
    return v;
}

std::vector<float> Device::temperatures() {
    const auto d = structure(1003);
    std::vector<float> out;
    for (size_t i = 0; i + 4 <= d.size(); i += 4)
        out.push_back(at<float>(d, i));
    return out;
}

std::vector<std::pair<std::string, std::vector<uint8_t>>> Device::modes() {
    const auto d = list(4034);
    std::vector<std::pair<std::string, std::vector<uint8_t>>> out;
    for (size_t i = 0; i + 52 <= d.size(); i += 52)
        out.emplace_back(text(d, i + 16, 32), std::vector<uint8_t>(d.begin() + i, d.begin() + i + 52));
    return out;
}

std::string Device::currentMode() {
    return text(structure(1043), 16, 32);
}

void Device::setMode(const std::string &name) {
    for (const auto &[modeName, entry] : modes()) {
        if (modeName != name)
            continue;
        std::vector<uint8_t> payload;
        put<uint32_t>(payload, 1043);
        put<uint16_t>(payload, 0);
        payload.insert(payload.end(), entry.begin(), entry.end());
        auto [error, data] = command(SetStructureV11, payload);
        if (error)
            throw DeviceError(error, "set mode " + name);
        return;
    }
    throw std::runtime_error("scanner has no mode named " + name);
}

}  // namespace raptor
