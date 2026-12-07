#include "DeviceTreeDiscovery.hpp"

#include <mutex>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <map>
#include <mutex>
#include <cassert>
#include <chrono>
#include <thread>
#include <vector>

#include "FsyncController.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/OSUtils.hpp"
#include "camera/LuxonisSidechannel.hpp"
#include <luxonis_sidechannel_data.h>

namespace dai {

DeviceTreeDiscovery& DeviceTreeDiscovery::getInstance()
{
    static std::mutex mutex_;
    std::lock_guard<std::mutex> lock(mutex_);
    static DeviceTreeDiscovery instance_;
    return instance_;
}

DeviceTreeDiscovery::DeviceTreeDiscovery()
:
    m_extFsyncOut(std::nullopt)
{
    EnumerateCams();
    EnumerateSTMFSync();
}

namespace {

constexpr const char* kDeviceTree = "/proc/device-tree";

struct CameraNode {
    int alias;     // n of cam_<n>
    uint32_t csi;  // csiphy-sd-index
    std::filesystem::path path;
};

// Sensor nodes of the cam_<n> aliases
std::vector<CameraNode> cameraNodes() {
    namespace fs = std::filesystem;
    std::vector<CameraNode> nodes;
    std::error_code ec;
    for(const auto& ep : fs::directory_iterator(fs::path(kDeviceTree) / "aliases", ec)) {
        int index = -1;
        if(sscanf(ep.path().filename().c_str(), "cam_%d", &index) != 1) continue;
        const auto absPath = gate::readDeviceTreeString(ep.path());
        if(!absPath) {
            DAI_ERROR("DeviceTreeDiscovery: Error reading alias file for cam_{}!", index);
            continue;
        }
        const fs::path node = std::string(kDeviceTree) + *absPath;
        const auto csiIndex = DeviceTreeDiscovery::readCell(node / "csiphy-sd-index");
        if(!csiIndex) {
            DAI_ERROR("DeviceTreeDiscovery: csiphy-sd-index property not found for cam_{}!", index);
            continue;
        }
        nodes.push_back({index, *csiIndex, node});
    }
    return nodes;
}

}  // namespace

void DeviceTreeDiscovery::EnumerateCams()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    for(const auto& cam : cameraNodes()) {
        const auto fsyncOutput = readCell(cam.path / "fsync-stm-output");
        if (!fsyncOutput) {
            DAI_ERROR("DeviceTreeDiscovery: fsync-stm-output property not found for cam_{}!", cam.alias);
            continue;
        }

        auto cb = LuxonisSidechannel::getInstance().ops.camera_socket_for_csi_get;
        lux_sc_camera_socket_for_csi_get_ret_t result;
        if (cb) {
            result = (lux_sc_camera_socket_for_csi_get_ret_t)cb(cam.csi);
        } else {
            DAI_INFO("DeviceTreeDiscovery: No camera_socket_for_csi_get callback found");
            continue;
        }

        if (!result.found) {
            DAI_ERROR("DeviceTreeDiscovery: Couldn't find socket for CSI index {}", cam.csi);
            continue;
        }

        DAI_LOG("Found mapping for cam_{}: csiIndex CSI{}, fsyncOutput {}, socket {}", cam.alias, cam.csi, *fsyncOutput, result.depthai_socket);

        m_camFsyncMap.emplace(std::make_pair(result.depthai_socket, *fsyncOutput));
    }
}

void DeviceTreeDiscovery::EnumerateSTMFSync()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    namespace fs = std::filesystem;

    std::string deviceTreePath = "/proc/device-tree";
    fs::path fsyncAlias{deviceTreePath + "/aliases/stm_fsync"};

    if (!fs::exists(fsyncAlias)) {
        if (!dai::gate::FsyncController::getInstance().supportsExternalFrameSyncMode()) {
            DAI_INFO("stm_fsync device tree alias not found! OS probably does not support dynamic fsync pin assignment.");
        } else {
            DAI_ERROR("stm_fsync device tree alias not found!");
        }
        return;
    }

    auto absPath = gate::readDeviceTreeString(fsyncAlias);
    if(!absPath) {
        DAI_ERROR("Error reading stm fsync alias file!")
        return;
    }

    std::string extFsyncOutProperty = deviceTreePath + *absPath + "/external-output-pin";

    if (!fs::exists(extFsyncOutProperty)) {
        DAI_ERROR("external-output-pin property not found for stm_fsync!");
        return;
    }

    uint32_t extFsyncOut = 0;
    try {
        std::ifstream(extFsyncOutProperty, std::ios::binary).read(reinterpret_cast<char*>(&extFsyncOut), sizeof(extFsyncOut));
        extFsyncOut = __bswap_32(extFsyncOut);
    } catch(...) {
        DAI_ERROR("Error reading external-output-pin property!")
        return;
    }

    m_extFsyncOut = extFsyncOut;
}

std::optional<uint32_t> DeviceTreeDiscovery::getFsyncPin(uint32_t cameraSocket)
{   
    auto found = m_camFsyncMap.find(cameraSocket);
    if (found == std::end(m_camFsyncMap)) {
        return std::nullopt;
    }

    return std::optional<uint32_t>(found->second);
}

std::optional<uint32_t> DeviceTreeDiscovery::getExternalFrameSyncPin()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    return m_extFsyncOut;
}

std::filesystem::path DeviceTreeDiscovery::sensorNode(uint32_t csi)
{
    for(const auto& cam : cameraNodes()) {
        if(cam.csi == csi) return cam.path;
    }
    return {};
}

std::string DeviceTreeDiscovery::i2cDevice(const std::filesystem::path& sensorNode)
{
    const auto cci = readCell(sensorNode.parent_path() / "cell-index");
    const auto master = readCell(sensorNode / "cci-master");
    if(!cci || !master) return {};
    const std::string adapter = "cam-cci" + std::to_string(*cci) + "-m" + std::to_string(*master);
    std::error_code ec;
    for(const auto& e : std::filesystem::directory_iterator("/sys/bus/i2c/devices", ec)) {
        std::ifstream f(e.path() / "name");
        std::string name;
        if(std::getline(f, name) && name == adapter) return "/dev/" + e.path().filename().string();
    }
    return {};
}

// The controller of the gpios entry is the gpiochip labelled like the platform device of the phandle's node
// <name>@<unit address> under /soc: "<unit address>.<name>"
std::optional<std::pair<std::string, unsigned>> DeviceTreeDiscovery::resetGpio(const std::filesystem::path& sensorNode)
{
    const auto index = readCell(sensorNode / "gpio-reset");
    if(!index) return std::nullopt;
    const auto phandle = readCell(sensorNode / "gpios", *index * 3);
    const auto line = readCell(sensorNode / "gpios", *index * 3 + 1);
    if(!phandle || !line) return std::nullopt;
    std::error_code ec;
    for(const auto& e : std::filesystem::directory_iterator(std::filesystem::path(kDeviceTree) / "soc", ec)) {
        const std::string name = e.path().filename().string();
        const auto at = name.find('@');
        if(at != std::string::npos && readCell(e.path() / "phandle") == *phandle) return std::make_pair(name.substr(at + 1) + "." + name.substr(0, at), *line);
    }
    return std::nullopt;
}

std::optional<uint32_t> DeviceTreeDiscovery::readCell(const std::filesystem::path& property, unsigned index)
{
    std::ifstream f(property, std::ios::binary);
    unsigned char c[4];
    if(!f.seekg(index * sizeof c) || !f.read(reinterpret_cast<char*>(c), sizeof c)) return std::nullopt;
    return uint32_t{c[0]} << 24 | uint32_t{c[1]} << 16 | uint32_t{c[2]} << 8 | uint32_t{c[3]};
}

}