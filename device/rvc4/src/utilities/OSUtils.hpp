#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "depthai/common/UsbSpeed.hpp"
#include "depthai/device/Version.hpp"

namespace dai {
namespace gate {

dai::Version getOSVersion();

std::string getOSVersionString();

enum class DeviceState {
    FACTORY,
    SETUP,
    CONFIGURED,
    ERROR,
};

DeviceState getDeviceState();

std::optional<std::string> getPowerProfile();

struct MemoryOnlineResult {
    std::size_t totalBlocks = 0;
    std::size_t offlineBlocks = 0;
    std::size_t onlinedBlocks = 0;
    std::uint64_t blockSizeBytes = 0;
    std::vector<std::string> errors;
};

MemoryOnlineResult downloadMoreRAMdotCom();

std::optional<uint32_t> getLedBrightnessCeiling(const std::string& ledName);

enum M8ConnectorState {
    DISCONNECTED,
    CONNECTED,
};

std::optional<M8ConnectorState> getM8State();

std::optional<std::string> readDeviceTreeString(const std::filesystem::path& property);

std::string getSerialNumber();

dai::UsbSpeed getUsbSpeed();

int getEthernetLinkSpeed(const std::string& address);  // Link speed in Mbps, 0 if unavailable

std::optional<int64_t> getProcessMemoryUsage();  // RSS in KiB

void enableCrashDump(bool enable);

}  // namespace gate
}  // namespace dai
