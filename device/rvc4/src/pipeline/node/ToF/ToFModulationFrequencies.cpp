#include "ToFModulationFrequencies.hpp"

#include <glob.h>
#include <sys/mount.h>
#include <sys/stat.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <numeric>
#include <sstream>
#include <stdexcept>

#include "spdlog/fmt/fmt.h"
#include "utilities/ErrorMacros.hpp"

namespace dai {
namespace gate {
namespace tof {

namespace {

constexpr const char* SENSOR_MODULE_GLOB = "/usr/lib/camera/com.qti.sensormodule.luxonis_vd55h1_cam*.bin";
constexpr const char* STATE_DIR = "/run/depthai-tof-modulation";
constexpr const char* STATE_FILE = "/run/depthai-tof-modulation/frequencies";

// ITOF_CLK_TARGET of the default 1F, 2F and 3F modes of the sensor XML of Luxonis OS
const std::array<std::vector<std::uint32_t>, 3> DEFAULT_FREQUENCIES_HZ{{{20000000}, {80000000, 60000000}, {200000000, 177777780, 133333330}}};

std::vector<std::uint8_t> toBigEndian(const std::vector<std::uint32_t>& values) {
    std::vector<std::uint8_t> bytes;
    for(const auto value : values) {
        for(int shift = 24; shift >= 0; shift -= 8) bytes.push_back(static_cast<std::uint8_t>(value >> shift));
    }
    return bytes;
}

std::vector<std::uint8_t> readFile(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if(!file) throw std::runtime_error(fmt::format("cannot read {}", path));
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

void writeFile(const std::string& path, const void* data, std::size_t size) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    file.write(static_cast<const char*>(data), static_cast<std::streamsize>(size));
    if(!file.flush()) throw std::runtime_error(fmt::format("cannot write {}", path));
}

std::vector<std::string> sensorModules() {
    std::vector<std::string> paths;
    glob_t result{};
    if(glob(SENSOR_MODULE_GLOB, 0, nullptr, &result) == 0) {
        for(std::size_t i = 0; i < result.gl_pathc; ++i) paths.emplace_back(result.gl_pathv[i]);
    }
    globfree(&result);
    return paths;
}

bool isMountPoint(const std::string& path) {
    std::ifstream mountInfo("/proc/self/mountinfo");
    std::string line;
    while(std::getline(mountInfo, line)) {
        std::istringstream fields(line);
        std::string id, parent, device, root, mountPoint;
        if(fields >> id >> parent >> device >> root >> mountPoint && mountPoint == path) return true;
    }
    return false;
}

std::vector<std::uint32_t> readState() {
    std::ifstream file(STATE_FILE);
    std::vector<std::uint32_t> frequenciesHz;
    std::uint32_t value = 0;
    while(file >> value) frequenciesHz.push_back(value);
    return frequenciesHz;
}

void unmountAll(const std::vector<std::string>& modules) {
    for(const auto& path : modules) {
        while(isMountPoint(path)) {
            if(umount2(path.c_str(), MNT_DETACH) != 0) throw std::runtime_error(fmt::format("cannot unmount {}: {}", path, std::strerror(errno)));
        }
    }
    std::remove(STATE_FILE);
}

}  // namespace

const std::vector<std::uint32_t>& defaultModulationFrequencies() {
    return DEFAULT_FREQUENCIES_HZ.back();
}

std::uint32_t crc32(const std::uint8_t* data, std::size_t size) {
    static const auto table = [] {
        std::array<std::uint32_t, 256> t{};
        for(std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t c = i;
            for(int k = 0; k < 8; ++k) c = (c & 1U) ? 0xEDB88320U ^ (c >> 1) : c >> 1;
            t[i] = c;
        }
        return t;
    }();
    std::uint32_t crc = 0xFFFFFFFFU;
    for(std::size_t i = 0; i < size; ++i) crc = table[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
    return crc ^ 0xFFFFFFFFU;
}

std::vector<std::uint8_t> patchSensorModule(const std::vector<std::uint8_t>& stockModule, const std::vector<std::uint32_t>& frequenciesHz) {
    DAI_CHECK_V(!frequenciesHz.empty() && frequenciesHz.size() <= DEFAULT_FREQUENCIES_HZ.size(), "1 to 3 frequencies, not {}", frequenciesHz.size());
    DAI_CHECK_V(stockModule.size() > 4, "the sensor module binary is empty");
    const auto readTrailer = [](const std::vector<std::uint8_t>& module) {
        const auto* p = module.data() + module.size() - 4;
        return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) | (static_cast<std::uint32_t>(p[2]) << 16)
               | (static_cast<std::uint32_t>(p[3]) << 24);
    };
    DAI_CHECK_V(readTrailer(stockModule) == crc32(stockModule.data(), stockModule.size() - 4),
                "the sensor module binary does not end with the CRC-32 of its content: unknown format");

    const auto stock = toBigEndian(DEFAULT_FREQUENCIES_HZ[frequenciesHz.size() - 1]);
    const auto end = stockModule.end() - 4;
    const auto found = std::search(stockModule.begin(), end, stock.begin(), stock.end());
    DAI_CHECK_V(found != end,
                "the sensor module binary has not the default frequencies of the {}-frequency mode ({} MHz)",
                frequenciesHz.size(),
                frequenciesToString(DEFAULT_FREQUENCIES_HZ[frequenciesHz.size() - 1]));
    DAI_CHECK_V(std::search(found + 1, end, stock.begin(), stock.end()) == end,
                "the sensor module binary has the default frequencies of the {}-frequency mode more than once",
                frequenciesHz.size());

    auto module = stockModule;
    const auto requested = toBigEndian(frequenciesHz);
    std::copy(requested.begin(), requested.end(), module.begin() + (found - stockModule.begin()));
    const auto crc = crc32(module.data(), module.size() - 4);
    for(int i = 0; i < 4; ++i) module[module.size() - 4 + i] = static_cast<std::uint8_t>(crc >> (8 * i));
    return module;
}

float unambiguousRangeMm(const std::vector<std::uint32_t>& frequenciesHz) {  // As the phase unwrapping of the depth processing
    constexpr float SPEED_OF_LIGHT = 299792458.0f;
    if(frequenciesHz.empty()) return 0.0f;
    if(frequenciesHz.size() == 1) return SPEED_OF_LIGHT / (2.0f * static_cast<float>(frequenciesHz[0])) * 1000.0f;
    const auto floatGcd = [](float a, float b) {
        a = std::fabs(a);
        b = std::fabs(b);
        const float tolerance = 1e-5f * std::min(a, b) + 1.0f;
        while(b > tolerance) {
            const float r = std::fmod(a, b);
            a = b;
            b = r;
        }
        return a;
    };
    std::vector<float> mhz;
    for(const auto f : frequenciesHz) mhz.push_back(static_cast<float>(f) / 1e6f);
    float fb = floatGcd(mhz[0], mhz[1]);
    if(mhz.size() == 3) fb = floatGcd(fb, mhz[2]);
    const int g = std::gcd(static_cast<int>(mhz[0] / fb), static_cast<int>(mhz[1] / fb));
    return SPEED_OF_LIGHT / (2.0f * fb * 1000.0f) / static_cast<float>(std::max(g, 1));
}

bool applyModulationFrequencies(const std::vector<std::uint32_t>& frequenciesHz) {
    const auto modules = sensorModules();
    if(modules.empty()) {
        DAI_CHECK_V(frequenciesHz.empty(), "ToF: no VD55H1 sensor module binary ({}): cannot set the modulation frequencies", SENSOR_MODULE_GLOB);
        return false;
    }
    const bool mounted = std::any_of(modules.begin(), modules.end(), isMountPoint);
    const auto current = mounted ? readState() : std::vector<std::uint32_t>{};
    const bool allMounted = std::all_of(modules.begin(), modules.end(), isMountPoint);
    if(frequenciesHz == current && (frequenciesHz.empty() || allMounted)) return false;

    unmountAll(modules);
    if(frequenciesHz.empty()) return true;

    try {
        mkdir(STATE_DIR, 0755);
        for(const auto& path : modules) {
            const auto patched = patchSensorModule(readFile(path), frequenciesHz);
            const auto copy = fmt::format("{}/{}", STATE_DIR, path.substr(path.find_last_of('/') + 1));
            writeFile(copy, patched.data(), patched.size());
            if(mount(copy.c_str(), path.c_str(), nullptr, MS_BIND, nullptr) != 0) {
                throw std::runtime_error(fmt::format("cannot bind-mount {} over {}: {}", copy, path, std::strerror(errno)));
            }
        }
        std::string state;
        for(const auto f : frequenciesHz) state += fmt::format("{} ", f);
        state += '\n';
        writeFile(STATE_FILE, state.data(), state.size());
    } catch(...) {
        unmountAll(modules);
        throw;
    }
    return true;
}

std::string frequenciesToString(const std::vector<std::uint32_t>& frequenciesHz) {
    if(frequenciesHz.empty()) return "default";
    std::string text;
    for(const auto f : frequenciesHz) text += fmt::format("{}{:.6g}", text.empty() ? "" : ", ", f / 1e6);
    return text;
}

}  // namespace tof
}  // namespace gate
}  // namespace dai
