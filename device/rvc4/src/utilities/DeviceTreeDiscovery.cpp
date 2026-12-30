#include "DeviceTreeDiscovery.hpp"

#include <luxonis_sidechannel_data.h>

#include <algorithm>
#include <cassert>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "FsyncController.hpp"
#include "camera/LuxonisSidechannel.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/OSUtils.hpp"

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
        if(!fsyncOutput) {
            DAI_ERROR("DeviceTreeDiscovery: fsync-stm-output property not found for cam_{}!", cam.alias);
            continue;
        }

        auto socketForCsi = LuxonisSidechannel::getInstance().ops.camera_socket_for_csi_get;
        lux_sc_camera_socket_for_csi_get_ret_t result;
        if(socketForCsi) {
            result = (lux_sc_camera_socket_for_csi_get_ret_t)socketForCsi(cam.csi);
        } else {
            DAI_INFO("DeviceTreeDiscovery: No camera_socket_for_csi_get callback found");
            continue;
        }

        if(!result.found) {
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
    } catch(const std::exception&) {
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

std::filesystem::path DeviceTreeDiscovery::sensorNode(uint32_t csi) {
    for(const auto& cam : cameraNodes()) {
        if(cam.csi == csi) return cam.path;
    }
    return {};
}

std::optional<uint32_t> DeviceTreeDiscovery::csiForSocket(CameraBoardSocket socket) {
    auto* sidechannel = LuxonisSidechannel::tryGetInstance();
    const auto socketForCsi = sidechannel != nullptr ? sidechannel->ops.camera_socket_for_csi_get : nullptr;
    if(socketForCsi == nullptr) return std::nullopt;
    for(const auto& cam : cameraNodes()) {
        const auto result = static_cast<lux_sc_camera_socket_for_csi_get_ret_t>(socketForCsi(cam.csi));
        if(result.found && static_cast<CameraBoardSocket>(result.depthai_socket) == socket) return cam.csi;
    }
    return std::nullopt;
}

namespace {

std::optional<std::pair<int, std::string>> parseCciNode(const std::string& cciNodeName) {
    constexpr std::string_view prefix = "qcom,cci";
    const auto prefixPos = cciNodeName.find(prefix);
    const auto atPos = cciNodeName.find('@');
    if(prefixPos == std::string::npos || atPos == std::string::npos || atPos <= prefixPos + prefix.size()) {
        return std::nullopt;
    }

    try {
        const int cciIndex = std::stoi(cciNodeName.substr(prefixPos + prefix.size(), atPos - (prefixPos + prefix.size())));
        return std::pair<int, std::string>{cciIndex, cciNodeName.substr(atPos + 1)};
    } catch(const std::exception&) {
        return std::nullopt;
    }
}

std::vector<int> getI2cBusesForCci(const std::filesystem::path& cciSysPath) {
    std::vector<int> buses;
    if(!std::filesystem::exists(cciSysPath)) {
        return buses;
    }

    for(const auto& entry : std::filesystem::directory_iterator(cciSysPath)) {
        if(!entry.is_directory()) {
            continue;
        }
        const auto name = entry.path().filename().string();
        constexpr std::string_view prefix = "i2c-";
        if(name.rfind(prefix.data(), 0) != 0) {
            continue;
        }
        try {
            buses.push_back(std::stoi(name.substr(prefix.size())));
        } catch(const std::exception&) {
        }
    }

    std::sort(buses.begin(), buses.end());
    return buses;
}

}  // namespace

std::map<uint32_t, int> DeviceTreeDiscovery::i2cBusesForCsis() {
    namespace fs = std::filesystem;

    std::map<uint32_t, int> busesForCsis;
    const fs::path dtSoc = fs::path(kDeviceTree) / "soc";
    if(!fs::exists(dtSoc)) {
        return busesForCsis;
    }

    for(const auto& cciEntry : fs::directory_iterator(dtSoc)) {
        if(!cciEntry.is_directory()) {
            continue;
        }
        const auto parsedCci = parseCciNode(cciEntry.path().filename().string());
        if(!parsedCci.has_value()) {
            continue;
        }

        const auto& [cciIndex, addr] = *parsedCci;
        const fs::path cciSys = fs::path("/sys/devices/platform/soc") / (addr + ".qcom,cci" + std::to_string(cciIndex));
        const auto buses = getI2cBusesForCci(cciSys);
        if(buses.empty()) {
            continue;
        }

        for(const auto& sensorEntry : fs::directory_iterator(cciEntry.path())) {
            if(!sensorEntry.is_directory()) {
                continue;
            }
            const auto sensorName = sensorEntry.path().filename().string();
            if(sensorName.rfind("qcom,cam-sensor", 0) != 0) {
                continue;
            }

            const auto csiIndex = readCell(sensorEntry.path() / "csiphy-sd-index");
            const auto masterIndex = readCell(sensorEntry.path() / "cci-master");
            if(!csiIndex.has_value() || !masterIndex.has_value()) {
                continue;
            }
            if(*masterIndex >= buses.size()) {
                DAI_WARN("CSI{} uses CCI master {} but only found buses {}", *csiIndex, *masterIndex, buses.size());
                continue;
            }
            busesForCsis.emplace(*csiIndex, buses[*masterIndex]);
        }
    }

    return busesForCsis;
}

std::optional<int> DeviceTreeDiscovery::i2cBusForCsi(uint32_t csi) {
    const auto busesForCsis = i2cBusesForCsis();
    const auto entry = busesForCsis.find(csi);
    if(entry == busesForCsis.end()) {
        return std::nullopt;
    }
    return entry->second;
}

std::optional<std::pair<std::string, unsigned>> DeviceTreeDiscovery::resetGpio(const std::filesystem::path& sensorNode) {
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

std::optional<uint32_t> DeviceTreeDiscovery::readCell(const std::filesystem::path& property, unsigned index) {
    std::ifstream f(property, std::ios::binary);
    unsigned char c[4];
    if(!f.seekg(index * sizeof c) || !f.read(reinterpret_cast<char*>(c), sizeof c)) return std::nullopt;
    return uint32_t{c[0]} << 24 | uint32_t{c[1]} << 16 | uint32_t{c[2]} << 8 | uint32_t{c[3]};
}
}