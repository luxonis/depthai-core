#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "depthai/common/CameraBoardSocket.hpp"

namespace dai {
class DeviceTreeDiscovery {

private:
    std::mutex m_mutex;
    std::map<uint32_t, uint32_t> m_camFsyncMap;
    std::optional<uint32_t> m_extFsyncOut;
    
private:
    DeviceTreeDiscovery();
    ~DeviceTreeDiscovery() = default;

    void EnumerateCams();
    void EnumerateSTMFSync();

public:
    DeviceTreeDiscovery(DeviceTreeDiscovery &) = delete;
    void operator=(const DeviceTreeDiscovery &) = delete;

    static DeviceTreeDiscovery& getInstance();

    std::optional<uint32_t> getFsyncPin(uint32_t cameraSocket);
    std::optional<uint32_t> getExternalFrameSyncPin();

    static std::filesystem::path sensorNode(uint32_t csi);
    static std::optional<uint32_t> csiForSocket(CameraBoardSocket socket);
    static std::map<uint32_t, int> i2cBusesForCsis();  // I2C bus of each camera port's CCI master, by CSI; also ports without a camera
    static std::optional<int> i2cBusForCsi(uint32_t csi);
    static std::optional<std::pair<std::string, unsigned>> resetGpio(const std::filesystem::path& sensorNode);
    static std::optional<uint32_t> readCell(const std::filesystem::path& property, unsigned index = 0);
};
}
