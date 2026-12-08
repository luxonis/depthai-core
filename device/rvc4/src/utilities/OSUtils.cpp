#include "OSUtils.hpp"

#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>

namespace fs = std::filesystem;

namespace dai {
namespace gate {

namespace {

constexpr const char* MEMORY_SYSFS_DIR = "/sys/devices/system/memory";

std::optional<std::uint64_t> parseMemoryBlockIndex(const std::string& name) {  // "memory42" -> 42, any other name -> nullopt
    constexpr std::string_view prefix = "memory";
    if(name.size() <= prefix.size() || name.compare(0, prefix.size(), prefix) != 0) {
        return std::nullopt;
    }
    const auto digits = name.substr(prefix.size());
    if(!std::all_of(digits.begin(), digits.end(), [](unsigned char c) { return std::isdigit(c) != 0; })) {
        return std::nullopt;
    }
    try {
        return std::stoull(digits);
    } catch(const std::exception&) {
        return std::nullopt;
    }
}

std::error_code writeSysfs(const fs::path& path, std::string_view value) {  // POSIX I/O: a sysfs store reports its error in write(), an ofstream hides errno
    const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if(fd < 0) {
        return {errno, std::generic_category()};
    }
    const ssize_t written = ::write(fd, value.data(), value.size());
    const int writeErrno = errno;
    ::close(fd);
    if(written < 0) {
        return {writeErrno, std::generic_category()};
    }
    if(static_cast<std::size_t>(written) != value.size()) {
        return std::make_error_code(std::errc::io_error);
    }
    return {};
}

std::string readFirstLine(const fs::path& path) {
    std::ifstream file(path);
    std::string line;
    std::getline(file, line);
    return line;
}

}  // namespace

std::string unquote(std::string value) {
    if(value.size() >= 2 && ((value.front() == '"' && value.back() == '"') || (value.front() == '\'' && value.back() == '\''))) {
        return value.substr(1, value.size() - 2);
    }
    return value;
}

std::string getOSVersionString() {
    const fs::path osVersionFile("/etc/os-release");
    if(!fs::exists(osVersionFile)) {
        throw std::runtime_error("Could not find /etc/os-release file");
    }

    std::ifstream osVersionFileStream(osVersionFile);
    std::string line;

    while(std::getline(osVersionFileStream, line)) {
        const auto separator = line.find('=');
        if(separator == std::string::npos) {
            continue;
        }
        if(line.substr(0, separator) == "VERSION") {
            return unquote(line.substr(separator + 1));
        }
    }

    throw std::runtime_error("Could not parse VERSION from /etc/os-release");
}

dai::Version getOSVersion() {
    const auto osVersion = getOSVersionString();
    std::regex versionRegex(R"((\d+)\.(\d+)(?:\.(\d+))?)");
    std::smatch match;

    if(std::regex_search(osVersion, match, versionRegex)) {
        int major = std::stoi(match[1]);
        int minor = std::stoi(match[2]);
        int patch = match[3].matched ? std::stoi(match[3]) : 0;
        return dai::Version(major, minor, patch);
    }

    throw std::runtime_error("Could not parse OS version from /etc/os-release");
}

DeviceState getDeviceState() {
    bool factoryFileExists = fs::exists("/persist/factory/enabled");
    bool deviceIsConfigured = fs::exists("/etc/agentconfd/.setup_complete");

    if(factoryFileExists) {
        return DeviceState::FACTORY;
    } else if(deviceIsConfigured) {
        return DeviceState::CONFIGURED;
    } else {
        return DeviceState::SETUP;
    }
}

std::optional<std::string> getPowerProfile() {
    std::ifstream file("/run/agentconfd/power_profile");
    std::string name;
    if(!std::getline(file, name) || name.empty()) {
        return std::nullopt;
    }
    return name;
}

std::optional<uint32_t> getLedBrightnessCeiling(const std::string& ledName) {
    std::ifstream file("/sys/class/fsync-stm/fsync-stm:led:" + ledName + "/brightness_ceiling");
    uint32_t ceiling;
    if(!(file >> ceiling) || ceiling > 255) {
        return std::nullopt;
    }
    return ceiling;
}

FileRead readFile(const fs::path& path) {
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if(fd < 0) {
        return errno;
    }
    std::string content;
    std::array<char, 256> buffer;
    ssize_t count;
    while((count = ::read(fd, buffer.data(), buffer.size())) > 0) {
        content.append(buffer.data(), static_cast<std::size_t>(count));
    }
    const int readErrno = errno;
    ::close(fd);
    if(count < 0) {
        return readErrno;
    }
    return content;
}

std::optional<std::string> readDeviceTreeString(const std::filesystem::path& property) {
    std::ifstream file(property, std::ios::binary);
    if(!file) {
        return std::nullopt;
    }
    std::string value{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    return std::string(value.c_str());  // Device tree strings end with a NUL
}

std::string getSerialNumber() {
    const char* serialPath = "/sys/bus/soc/devices/soc0/serial_number";

    std::string serial = "xlink-server";
    try {
        std::ifstream file(serialPath);
        if(!file) {
            throw std::runtime_error("File not found");
        }
        std::string line;
        if(std::getline(file, line)) {
            serial = line.substr(0, line.find('\0'));
        }
    } catch(const std::exception& ex) {
        std::cerr << "Couldn't retrieve device's serial number. Using default 'xlink-server'. Error: " << ex.what() << std::endl;
    }
    return serial;
}

dai::UsbSpeed getUsbSpeed() {
    std::ifstream speedFile("/sys/class/udc/a600000.dwc3/current_speed");
    std::string speed;
    if(!std::getline(speedFile, speed)) return dai::UsbSpeed::UNKNOWN;

    if(speed == "low-speed") return dai::UsbSpeed::LOW;
    if(speed == "full-speed") return dai::UsbSpeed::FULL;
    if(speed == "high-speed") return dai::UsbSpeed::HIGH;
    if(speed == "super-speed") return dai::UsbSpeed::SUPER;
    if(speed == "super-speed-plus") return dai::UsbSpeed::SUPER_PLUS;
    return dai::UsbSpeed::UNKNOWN;
}

int getEthernetLinkSpeed(const std::string& address) {
    ifaddrs* interfaces = nullptr;
    if(getifaddrs(&interfaces) != 0) return 0;
    const std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> guard(interfaces, freeifaddrs);
    for(auto* iface = interfaces; iface != nullptr; iface = iface->ifa_next) {
        if(!iface->ifa_addr || iface->ifa_addr->sa_family != AF_INET || (iface->ifa_flags & IFF_LOOPBACK) != 0) continue;
        std::array<char, NI_MAXHOST> ip{};
        if(getnameinfo(iface->ifa_addr, sizeof(sockaddr_in), ip.data(), ip.size(), nullptr, 0, NI_NUMERICHOST) != 0 || address != ip.data()) continue;

        std::ifstream speedFile(std::string("/sys/class/net/") + iface->ifa_name + "/speed");
        int speedMbps = 0;
        if(speedFile >> speedMbps && speedMbps > 0) return speedMbps;
        return 0;
    }
    return 0;
}

std::optional<int64_t> getProcessMemoryUsage() {
    std::ifstream status("/proc/self/status");
    for(std::string line; std::getline(status, line);) {
        if(line.rfind("VmRSS:", 0) != 0) continue;
        std::istringstream rss(line.substr(6));
        int64_t memory;
        if(rss >> memory && memory >= 0) return memory;
        break;
    }
    return std::nullopt;
}

void enableCrashDump(bool enable) {
    const rlim_t limit = enable ? RLIM_INFINITY : 0;
    const rlimit coreLimit{limit, limit};
    if(setrlimit(RLIMIT_CORE, &coreLimit) == -1) {
        std::cerr << "Error setting core limit" << std::endl;
        return;
    }
    std::cout << "Core limit set" << std::endl;

    const char* path = "/proc/self/coredump_filter";
    const char* value = "0x33\n";
    std::ofstream file(path);
    if(!file) {
        std::cerr << "Failed to open " << path << " for writing.\n";
        return;
    }
    file << value;
    if(file.fail()) {
        std::cerr << "Failed to write to " << path << ".\n";
        return;
    }
    std::cout << "Successfully set coredump_filter to " << value;
}

MemoryOnlineResult downloadMoreRAMdotCom() {
    MemoryOnlineResult result;
    const fs::path memoryDir(MEMORY_SYSFS_DIR);

    std::error_code ec;
    fs::directory_iterator it(memoryDir, ec);
    if(ec) {
        result.errors.push_back(std::string("cannot list ") + MEMORY_SYSFS_DIR + ": " + ec.message());
        return result;
    }

    try {
        result.blockSizeBytes = std::stoull(readFirstLine(memoryDir / "block_size_bytes"), nullptr, 16);
    } catch(const std::exception&) {
        result.blockSizeBytes = 0;
    }

    std::vector<std::uint64_t> blocks;
    for(; it != fs::directory_iterator(); it.increment(ec)) {  // increment(ec) sets the iterator to end on error, so this loop cannot spin
        if(auto index = parseMemoryBlockIndex(it->path().filename().string())) {
            blocks.push_back(*index);
        }
    }
    if(ec) {
        result.errors.push_back(std::string("cannot list ") + MEMORY_SYSFS_DIR + ": " + ec.message());
    }
    std::sort(blocks.begin(), blocks.end());  // Online in ascending order, the same as the reference script (ls | sort -n)
    result.totalBlocks = blocks.size();

    for(const auto index : blocks) {
        const auto blockName = "memory" + std::to_string(index);
        const auto statePath = memoryDir / blockName / "state";
        if(readFirstLine(statePath) != "offline") {
            continue;
        }
        ++result.offlineBlocks;
        if(const auto err = writeSysfs(statePath, "online")) {
            result.errors.push_back(blockName + ": " + err.message());
        } else {
            ++result.onlinedBlocks;
        }
    }
    return result;
}

}  // namespace gate
}  // namespace dai
