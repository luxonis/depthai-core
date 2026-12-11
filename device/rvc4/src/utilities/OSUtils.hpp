#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "depthai/common/UsbSpeed.hpp"
#include "depthai/device/Version.hpp"

namespace dai {
namespace gate {

dai::Version getOSVersion();  // From /etc/os-release; throws std::runtime_error if missing or unparsable

std::string getOSVersionString();  // VERSION of /etc/os-release, e.g. "1.32.0"; throws std::runtime_error if missing or unparsable

enum class DeviceState {
    FACTORY,     // Factory mode, DepthAI can run in this mode
    SETUP,       // Device is in setup mode, DepthAI can not run in this mode
    CONFIGURED,  // Device is configured, DepthAI can run in this mode
    ERROR,       // Device is in error state, DepthAI can not run in this mode
};

DeviceState getDeviceState();

std::optional<std::string> getPowerProfile();

struct MemoryOnlineResult {
    std::size_t totalBlocks = 0;       // Memory blocks found in /sys/devices/system/memory
    std::size_t offlineBlocks = 0;     // Blocks that were offline before the call
    std::size_t onlinedBlocks = 0;     // Offline blocks that the call set online
    std::uint64_t blockSizeBytes = 0;  // Size of one block, 0 if unknown
    std::vector<std::string> errors;   // One message for each failure, the call continues after a failure
};

MemoryOnlineResult downloadMoreRAMdotCom();  // Sets each offline block of /sys/devices/system/memory online, in ascending order; needs root, never throws

std::optional<uint32_t> getLedBrightnessCeiling(const std::string& ledName);  // Ceiling in the range 0-255; std::nullopt if unavailable

using FileRead = std::variant<std::string, int>;  // The content, or the errno of open() or read()

FileRead readFile(const std::filesystem::path& path);  // POSIX I/O: a sysfs show() reports its error in read(), an ifstream hides errno

std::optional<std::string> readDeviceTreeString(const std::filesystem::path& property);  // Up to the first NUL; std::nullopt if unreadable

std::string getSerialNumber();  // "xlink-server" if unavailable

dai::UsbSpeed getUsbSpeed();

int getEthernetLinkSpeed(const std::string& address);  // Link speed in Mbps, 0 if unavailable

std::optional<int64_t> getProcessMemoryUsage();  // RSS in KiB

void enableCrashDump(bool enable);

}  // namespace gate
}  // namespace dai
