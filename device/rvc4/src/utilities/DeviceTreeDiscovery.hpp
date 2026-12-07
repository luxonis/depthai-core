#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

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

    // The camera slot lookups below map nothing to depthai sockets: they work before camx loads and do not build the instance
    // Sensor node (under /proc/device-tree) of the slot on CSIPHY `csi`: the cam_<n> alias with that csiphy-sd-index, empty if none
    static std::filesystem::path sensorNode(uint32_t csi);
    // I2C adapter of a sensor node's CCI master: /dev/i2c-<n> named cam-cci<CCI cell-index>-m<cci-master>, empty if none
    static std::string i2cDevice(const std::filesystem::path& sensorNode);
    // Reset line of a sensor node (its gpio-reset entry of gpios): label of the gpiochip and line, std::nullopt if none
    static std::optional<std::pair<std::string, unsigned>> resetGpio(const std::filesystem::path& sensorNode);
    // Cell `index` (big-endian u32) of a property, std::nullopt if the property is shorter
    static std::optional<uint32_t> readCell(const std::filesystem::path& property, unsigned index = 0);
};
}
