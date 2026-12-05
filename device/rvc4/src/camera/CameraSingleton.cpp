#include "CameraSingleton.hpp"

#include <camera/CameraMetadata.h>
#include <camera/VendorTagDescriptor.h>
#include <color_metadata.h>
#include <cutils/properties.h>
#include <fcntl.h>
#include <gbm_priv.h>
#include <hardware/camera.h>
#include <hardware/camera3.h>
#include <hardware/camera_common.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

#include "LuxonisSidechannel.hpp"
#include "eeprom.h"
#include "utilities/CbaSensorDriver.hpp"
#include "utilities/DeviceModel.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/OSUtils.hpp"
#include "utilities/StereoPairs.hpp"

using namespace android;
using CameraMetadata = android::hardware::camera::common::V1_0::helper::CameraMetadata;
using VendorTagDescriptor = android::hardware::camera::common::V1_0::helper::VendorTagDescriptor;

extern dai::EepromData getCalibration();

#ifdef ENALBE_DEBUG
    #define DEBUG(...) fprintf(stderr, ##__VA_ARGS__)
#else
    #define DEBUG(...)
#endif

namespace {

constexpr float FSYNC_FPS_TOLERANCE = 0.05f;
constexpr std::string_view DT_SOC_PATH = "/sys/firmware/devicetree/base/soc";
constexpr std::string_view DT_ALIASES_PATH = "/sys/firmware/devicetree/base/aliases";
constexpr std::string_view SYS_SOC_PATH = "/sys/devices/platform/soc";

bool fpsClose(float lhs, float rhs) {
    return std::fabs(lhs - rhs) <= FSYNC_FPS_TOLERANCE;
}

bool isStereoPair(const std::vector<dai::StereoPair>& stereoPairs, dai::CameraBoardSocket first, dai::CameraBoardSocket second) {
    return std::find_if(
               stereoPairs.begin(),
               stereoPairs.end(),
               [first, second](const auto& pair) { return (pair.left == first && pair.right == second) || (pair.left == second && pair.right == first); })
           != stereoPairs.end();
}

std::optional<uint32_t> readBe32(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if(!input.is_open()) {
        return std::nullopt;
    }

    std::uint8_t bytes[4] = {};
    input.read(reinterpret_cast<char*>(bytes), sizeof(bytes));
    if(input.gcount() != static_cast<std::streamsize>(sizeof(bytes))) {
        return std::nullopt;
    }

    return (static_cast<uint32_t>(bytes[0]) << 24) | (static_cast<uint32_t>(bytes[1]) << 16) | (static_cast<uint32_t>(bytes[2]) << 8)
           | static_cast<uint32_t>(bytes[3]);
}

std::optional<std::string> readDtString(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if(!input.is_open()) {
        return std::nullopt;
    }

    std::stringstream buffer;
    buffer << input.rdbuf();
    return std::string(buffer.str().c_str());
}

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

std::map<uint32_t, int> findI2cBusesForCsis() {
    namespace fs = std::filesystem;

    std::map<uint32_t, int> busesForCsis;
    const fs::path dtSoc(DT_SOC_PATH);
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
        const fs::path cciSys = fs::path(SYS_SOC_PATH) / (addr + ".qcom,cci" + std::to_string(cciIndex));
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

            const auto csiIndex = readBe32(sensorEntry.path() / "csiphy-sd-index");
            const auto masterIndex = readBe32(sensorEntry.path() / "cci-master");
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

std::map<int, std::vector<uint32_t>> findCsisPerI2cBus() {  // Includes ports without a camera; same-address EEPROMs on a shared bus can't be told apart
    std::map<int, std::vector<uint32_t>> csisPerBus;
    for(const auto& [csi, bus] : findI2cBusesForCsis()) {
        csisPerBus[bus].push_back(csi);
    }
    return csisPerBus;
}

std::optional<int> findI2cBusForCsi(uint32_t targetCsi) {
    const auto busesForCsis = findI2cBusesForCsis();
    const auto entry = busesForCsis.find(targetCsi);
    if(entry == busesForCsis.end()) {
        return std::nullopt;
    }
    return entry->second;
}

std::optional<uint32_t> findCsiForSocket(dai::CameraBoardSocket socket) {
    namespace fs = std::filesystem;

    const fs::path aliases(DT_ALIASES_PATH);
    if(!fs::exists(aliases)) {
        return std::nullopt;
    }

    auto* sidechannel = LuxonisSidechannel::tryGetInstance();
    if(sidechannel == nullptr) {
        return std::nullopt;
    }

    auto cb = sidechannel->ops.camera_socket_for_csi_get;
    if(cb == nullptr) {
        return std::nullopt;
    }

    for(const auto& aliasEntry : fs::directory_iterator(aliases)) {
        if(!aliasEntry.is_regular_file()) {
            continue;
        }
        const auto filename = aliasEntry.path().filename().string();
        if(filename.rfind("cam_", 0) != 0) {
            continue;
        }

        const auto aliasTarget = readDtString(aliasEntry.path());
        if(!aliasTarget.has_value()) {
            continue;
        }

        const auto csiIndex = readBe32(fs::path("/sys/firmware/devicetree/base" + *aliasTarget) / "csiphy-sd-index");
        if(!csiIndex.has_value()) {
            continue;
        }

        const auto result = static_cast<lux_sc_camera_socket_for_csi_get_ret_t>(cb(*csiIndex));
        if(result.found && static_cast<dai::CameraBoardSocket>(result.depthai_socket) == socket) {
            return csiIndex;
        }
    }

    return std::nullopt;
}

std::string cameraSocketNames(const std::vector<uint32_t>& csis) {
    auto* sidechannel = LuxonisSidechannel::tryGetInstance();
    const auto socketForCsi = sidechannel != nullptr ? sidechannel->ops.camera_socket_for_csi_get : nullptr;
    std::string names;
    for(const auto csi : csis) {
        if(!names.empty()) names += ", ";
        if(socketForCsi != nullptr) {
            const auto result = static_cast<lux_sc_camera_socket_for_csi_get_ret_t>(socketForCsi(csi));
            if(result.found) {
                names += dai::toString(static_cast<dai::CameraBoardSocket>(result.depthai_socket));
                continue;
            }
        }
        names += fmt::format("CSI{}", csi);
    }
    return names;
}

void deleteAt24Device(int bus, uint16_t address) {  // A bound at24 driver blocks /dev/i2c access there and exposes every EEPROM of a shared bus
    const auto busPath = std::filesystem::path("/sys/bus/i2c/devices") / fmt::format("i2c-{}", bus);
    if(std::filesystem::exists(busPath / fmt::format("{}-{:04x}", bus, address))) {
        std::ofstream(busPath / "delete_device") << fmt::format("0x{:02x}\n", address);
    }
}

struct SocketEepromsFromCamx {  // What CamX passed to lux_sc_client_eeprom_sensor_select; it runs while CameraSingleton initializes
    std::mutex mtx;
    bool called = false;  // Only a CamX that reads the socket EEPROMs of the device tree calls it
    std::set<uint32_t> csisWithEeprom;
};

SocketEepromsFromCamx& socketEepromsFromCamx() {
    static SocketEepromsFromCamx eeproms;
    return eeproms;
}

enum class I2cEepromProbe { Answers, NoAnswer, TimedOut };

I2cEepromProbe probeI2cEeprom(int bus, uint16_t address) {
    std::string error;
    const int fd = i2c_eeprom_open(bus, address, error);
    if(fd < 0) {
        DAI_LOG("I2C EEPROM probe on bus {} at 0x{:02x} failed: {}", bus, address, error);
        return I2cEepromProbe::NoAnswer;
    }
    uint8_t byte = 0;
    error = i2c_eeprom_read(fd, address, &byte, 1, 0);
    const int readErrno = errno;
    close(fd);
    if(error.empty()) {
        return I2cEepromProbe::Answers;
    }
    return readErrno == ETIMEDOUT ? I2cEepromProbe::TimedOut : I2cEepromProbe::NoAnswer;  // A bus without a pull-up stalls ~3 s per address
}

std::optional<uint16_t> findCbaEepromAddress(int bus, bool& timedOut) {  // Sets timedOut, and gives up, if the bus stalls instead of answering
    for(const auto address : CameraSingleton::CBA_EEPROM_ADDRESSES) {
        deleteAt24Device(bus, address);
        switch(probeI2cEeprom(bus, address)) {
            case I2cEepromProbe::Answers:
                return address;
            case I2cEepromProbe::TimedOut:
                timedOut = true;
                return std::nullopt;
            case I2cEepromProbe::NoAnswer:
                break;
        }
    }
    return std::nullopt;
}

std::optional<dai::EepromData> readBoardConfig(uint32_t csi, const uint8_t* image, size_t size) {  // Runs in CameraSingleton::init(), so no getInstance() here
    constexpr auto socket = dai::CameraBoardSocket::CAM_A;  // No EEPROM can be open yet (eeprom_open needs CameraSingleton), so the CAM_A slot is free
    if(eeprom_open_image(socket, std::vector<uint8_t>(image, image + size)) < 0) {
        return std::nullopt;
    }
    std::optional<dai::EepromData> boardConfig;
    eeprom_area area = EEPROM_AREA_FACTORY;
    if(eeprom_get_board_config_area(area, socket) != EEPROM_OK) {
        DAI_LOG("The {} byte EEPROM that CamX read for CSI{} has no board config", size, csi);
    } else {
        dai::EepromData data;
        const auto status = eeprom_load_config(data, area, socket);
        if(status == EEPROM_OK) {
            boardConfig = std::move(data);
        } else {
            DAI_WARN("Couldn't load the board config of the {} byte EEPROM that CamX read for CSI{}: {}", size, csi, eeprom_status_to_str(status));
        }
    }
    eeprom_close(socket);
    return boardConfig;
}

}  // namespace

extern "C" __attribute__((visibility("default"))) int lux_sc_client_eeprom_sensor_select(uint32_t depthai_socket,
                                                                                         uint32_t csi,
                                                                                         const uint8_t* eeprom,
                                                                                         size_t eeprom_size,
                                                                                         char* sensor_name,
                                                                                         size_t sensor_name_size) {
    try {
        {
            auto& fromCamx = socketEepromsFromCamx();
            std::lock_guard<std::mutex> lock(fromCamx.mtx);
            fromCamx.called = true;
            if(eeprom != nullptr && eeprom_size > 0) {
                fromCamx.csisWithEeprom.insert(csi);
            }
        }
        if(eeprom == nullptr || eeprom_size == 0) {
            DAI_LOG("Not selecting a sensor driver for CSI{}: CamX read no EEPROM for it", csi);
            return 0;
        }
        const auto boardConfig = readBoardConfig(csi, eeprom, eeprom_size);
        if(!boardConfig.has_value()) {
            return 0;
        }
        const auto driver = dai::gate::cbaSensorDriverForBoardConf(boardConfig->boardConf);
        if(!driver.has_value()) {
            DAI_LOG("Not selecting a sensor driver for CSI{}: EEPROM board config '{}' is not a known camera board", csi, boardConfig->boardConf);
            return 0;
        }
        if(driver->size() >= sensor_name_size) {
            DAI_WARN("Sensor driver name {} doesn't fit the {} byte buffer of CamX", *driver, sensor_name_size);
            return 0;
        }
        driver->copy(sensor_name, driver->size());
        sensor_name[driver->size()] = '\0';
        printf("Socket EEPROM of socket %u csi %u: board config %s selects sensor driver %s\n",
               depthai_socket,
               csi,
               boardConfig->boardConf.c_str(),
               sensor_name);
        fflush(stdout);
        return 1;
    } catch(const std::exception& e) {
        DAI_WARN("Not selecting a sensor driver for CSI{}, parsing its EEPROM failed: {}", csi, e.what());
        return 0;
    }
}
#ifdef LUX_SC_CLIENT_EEPROM_SENSOR_SELECT_SYMBOL  // Older build images lack the declaration; CamX finds the callback by its name
static_assert(std::is_same_v<decltype(&lux_sc_client_eeprom_sensor_select), lux_sc_client_eeprom_sensor_select_cb_t>);
#endif

camera_module_t* CameraSingleton::initializeCameraModule() {
    camera_module_t* camM{nullptr};
    vendor_tag_ops_t vendor_tag_ops_;

    auto deviceState = dai::gate::getDeviceState();
    if(deviceState == dai::gate::DeviceState::SETUP || deviceState == dai::gate::DeviceState::ERROR) {
        throw std::runtime_error(
            "The OAK4 has not been setup yet. Please complete the setup by following the instructions at https://setup.luxonis.com/ before using DepthAI.");
    }

    LuxonisSidechannel::earlyInit();
    auto rc = hw_get_module(CAMERA_HARDWARE_MODULE_ID, (const hw_module_t**)&camM);
    if(rc != 0 || camM == nullptr) {
        printf("HW loading failed\n");
        return nullptr;
    }
    DEBUG("Camera Module author: %s, version: %d name: %s\n", camM->common.author, camM->common.hal_api_version, camM->common.name);
    LuxonisSidechannel::initialize(camM->common.dso);
    auto numCameras = camM->get_number_of_cameras();
    DEBUG("Number of cameras: %d\n", numCameras);
    if(NULL != camM->init) {
        auto res = camM->init();
        if(0 != res) {
            printf("Failed to initialize Camera Hal module!");
            return nullptr;
        }
    }
    if(camM->get_vendor_tag_ops) {
        vendor_tag_ops_ = vendor_tag_ops_t();
        camM->get_vendor_tag_ops(&vendor_tag_ops_);

        sp<VendorTagDescriptor> vendor_tag_desc;
        auto err = VendorTagDescriptor::createDescriptorFromOps(&vendor_tag_ops_, vendor_tag_desc);

        if(0 != err) {
            printf(
                "Could not generate descriptor from vendor tag operations,"
                "received error %s (%d). Camera clients will not be able to use"
                "vendor tags",
                strerror(err),
                err);
            return nullptr;
        }

        err = VendorTagDescriptor::setAsGlobalVendorTagDescriptor(vendor_tag_desc);

        if(0 != err) {
            printf(
                "Could not set vendor tag descriptor, "
                "received error %s (%d). \n",
                strerror(-err),
                err);
            return nullptr;
        }
    }
    cameraInfos.resize(numCameras);
    for(int i = 0; i < numCameras; i++) {
        auto rc = camM->get_camera_info(i, &cameraInfos[i]);
        if(!rc) {
            uint32_t tagId = 0;
            char* sensorName;
            sp<VendorTagDescriptor> vTags = VendorTagDescriptor::getGlobalVendorTagDescriptor();
            CameraMetadata::getTagFromName("org.codeaurora.qcamera3.sensorName.sensorName", vTags.get(), &tagId);
            camera_metadata_entry tagEntry = {};
            int ret = find_camera_metadata_entry(const_cast<camera_metadata_t*>(cameraInfos[i].static_camera_characteristics), tagId, &tagEntry);
            if(ret == 0) {
                sensorName = (char*)tagEntry.data.u8;
                DEBUG("Camera: %d face:%d name:%s\n", i, cameraInfos[i].facing, sensorName);
            } else {
                DEBUG("Camera: %d face:%d\n", i, cameraInfos[i].facing);
            }
        } else {
            printf("Error Get Camera:%d Info \n", i);
            return nullptr;
        }
    }
    DEBUG("Hello world 2\n");
    return camM;
}

void CameraSingleton::init() {
    DEBUG("Camera init");
    cameraModule = initializeCameraModule();
    DAI_CHECK_IN(cameraModule);
    probeCbaEeproms();
    checkCcmEepromBuses();
}

void CameraSingleton::registerSensorConfig(dai::CameraBoardSocket socket,
                                           dai::CameraControl::FrameSyncMode frameSyncMode,
                                           const SensorConfigInfo& sensorConfig) {
    std::lock_guard<std::mutex> lock(registeredSensorConfigsMtx);

    const RegisteredSensorConfig newConfig{socket, frameSyncMode, sensorConfig};
    auto existingConfig =
        std::find_if(registeredSensorConfigs.begin(), registeredSensorConfigs.end(), [socket](const auto& config) { return config.socket == socket; });
    if(existingConfig != registeredSensorConfigs.end()) {
        *existingConfig = newConfig;
    } else {
        registeredSensorConfigs.push_back(newConfig);
    }
}

bool CameraSingleton::isFsyncEnabled(dai::CameraBoardSocket socket) {
    std::lock_guard<std::mutex> lock(registeredSensorConfigsMtx);

    auto currentConfig =
        std::find_if(registeredSensorConfigs.begin(), registeredSensorConfigs.end(), [socket](const auto& config) { return config.socket == socket; });
    if(currentConfig == registeredSensorConfigs.end()) {
        throw std::runtime_error("Camera socket was not registered before fsync evaluation.");
    }

    for(const auto& config : registeredSensorConfigs) {
        if(config.frameSyncMode == dai::CameraControl::FrameSyncMode::OUTPUT) {
            throw std::runtime_error("Frame sync OUTPUT mode is unsupported on RVC4. Please contact support if you need this functionality.");
        }
    }

    std::vector<size_t> activeConfigs;
    std::vector<size_t> explicitInputConfigs;
    activeConfigs.reserve(registeredSensorConfigs.size());
    explicitInputConfigs.reserve(registeredSensorConfigs.size());
    for(size_t index = 0; index < registeredSensorConfigs.size(); ++index) {
        const auto mode = registeredSensorConfigs[index].frameSyncMode;
        if(mode == dai::CameraControl::FrameSyncMode::OFF) {
            continue;
        }

        activeConfigs.push_back(index);
        if(mode == dai::CameraControl::FrameSyncMode::INPUT) {
            explicitInputConfigs.push_back(index);
        }
    }

    std::set<size_t> enabledConfigs;
    std::optional<float> selectedFps;
    if(!explicitInputConfigs.empty()) {
        selectedFps = registeredSensorConfigs[explicitInputConfigs.front()].sensorConfig.fps;
        for(const auto index : explicitInputConfigs) {
            if(!fpsClose(registeredSensorConfigs[index].sensorConfig.fps, *selectedFps)) {
                throw std::runtime_error(
                    "This configuration is not supported as only 1 fsync fps is supported for all sensors and they should disable fsync or switch fps to be "
                    "the same.");
            }
            enabledConfigs.insert(index);
        }
    }

    const auto stereoPairs = dai::gate::getStereoPairs(getCalibration());
    struct StereoCandidate {
        size_t firstIndex = 0;
        size_t leftIndex = 0;
        size_t rightIndex = 0;
    };
    std::vector<StereoCandidate> stereoCandidates;
    stereoCandidates.reserve(stereoPairs.size());
    for(size_t leftIndex = 0; leftIndex < activeConfigs.size(); ++leftIndex) {
        for(size_t rightIndex = leftIndex + 1; rightIndex < activeConfigs.size(); ++rightIndex) {
            const auto firstConfigIndex = activeConfigs[leftIndex];
            const auto secondConfigIndex = activeConfigs[rightIndex];
            if(isStereoPair(stereoPairs, registeredSensorConfigs[firstConfigIndex].socket, registeredSensorConfigs[secondConfigIndex].socket)) {
                stereoCandidates.push_back({std::min(firstConfigIndex, secondConfigIndex), firstConfigIndex, secondConfigIndex});
            }
        }
    }
    std::sort(stereoCandidates.begin(), stereoCandidates.end(), [](const auto& first, const auto& second) { return first.firstIndex < second.firstIndex; });

    if(!selectedFps.has_value() && !stereoCandidates.empty()) {
        const auto& prioritizedStereo = stereoCandidates.front();
        const auto leftFps = registeredSensorConfigs[prioritizedStereo.leftIndex].sensorConfig.fps;
        const auto rightFps = registeredSensorConfigs[prioritizedStereo.rightIndex].sensorConfig.fps;
        const auto hasMatchingFpsWithAnotherSensor = [&](size_t candidateIndex) {
            const auto candidateFps = registeredSensorConfigs[candidateIndex].sensorConfig.fps;
            return std::find_if(activeConfigs.begin(),
                                activeConfigs.end(),
                                [&](size_t otherIndex) {
                                    return otherIndex != candidateIndex && fpsClose(candidateFps, registeredSensorConfigs[otherIndex].sensorConfig.fps);
                                })
                   != activeConfigs.end();
        };
        const auto leftHasExternalMatch = hasMatchingFpsWithAnotherSensor(prioritizedStereo.leftIndex);
        const auto rightHasExternalMatch = hasMatchingFpsWithAnotherSensor(prioritizedStereo.rightIndex);

        if(fpsClose(leftFps, rightFps)) {
            selectedFps = leftFps;
            enabledConfigs.insert(prioritizedStereo.leftIndex);
            enabledConfigs.insert(prioritizedStereo.rightIndex);
        } else if(leftHasExternalMatch != rightHasExternalMatch) {
            selectedFps = leftHasExternalMatch ? leftFps : rightFps;
        } else {
            selectedFps = leftFps;
        }
    }

    for(const auto& candidate : stereoCandidates) {
        const auto leftFps = registeredSensorConfigs[candidate.leftIndex].sensorConfig.fps;
        const auto rightFps = registeredSensorConfigs[candidate.rightIndex].sensorConfig.fps;
        if(!fpsClose(leftFps, rightFps)) {
            continue;
        }

        if(!selectedFps.has_value()) {
            selectedFps = leftFps;
        }
        if(fpsClose(leftFps, *selectedFps) && fpsClose(rightFps, *selectedFps)) {
            enabledConfigs.insert(candidate.leftIndex);
            enabledConfigs.insert(candidate.rightIndex);
        }
    }

    for(const auto index : activeConfigs) {
        if(enabledConfigs.count(index) > 0) {
            continue;
        }

        const auto fps = registeredSensorConfigs[index].sensorConfig.fps;
        if(!selectedFps.has_value()) {
            selectedFps = fps;
        }
        if(fpsClose(fps, *selectedFps)) {
            enabledConfigs.insert(index);
        }
    }

    for(const auto index : explicitInputConfigs) {
        if(enabledConfigs.count(index) == 0) {
            throw std::runtime_error(
                "This configuration is not supported as only 1 fsync fps is supported across all sensors. "
                "Disable fsync for some sensors or switch fps to on the sensors to be the same.");
        }
    }

    if(currentConfig->frameSyncMode == dai::CameraControl::FrameSyncMode::OFF) {
        return false;
    }

    const auto currentIndex = static_cast<size_t>(std::distance(registeredSensorConfigs.begin(), currentConfig));
    return enabledConfigs.count(currentIndex) > 0;
}

void CameraSingleton::checkCcmEepromBuses() {
    try {
        for(const auto& [bus, csis] : findCsisPerI2cBus()) {
            deleteAt24Device(bus, CCM_EEPROM_ADDRESS);
            if(csis.size() > 1) {
                DAI_INFO("CCM EEPROM on I2C bus {}, shared by camera sockets {}, is accessible only while one of them is active", bus, cameraSocketNames(csis));
            }
        }
    } catch(const std::exception& ex) {
        DAI_ERROR("CCM EEPROM bus check failed: {}", ex.what());  // Optional EEPROM access must not prevent camera use
    }
}

int CameraSingleton::getCcmEepromBus(dai::CameraBoardSocket socket) {
    const auto csi = findCsiForSocket(socket);
    if(csi.has_value()) {
        for(const auto& [bus, csis] : findCsisPerI2cBus()) {
            if(std::find(csis.begin(), csis.end(), *csi) == csis.end()) {
                continue;
            }
            if(csis.size() > 1) {
                std::vector<uint32_t> activeCsis;  // On a shared bus, 0x50 is the EEPROM of the powered modules, i.e. the active cameras
                for(const auto active : getActiveCameras()) {
                    const auto activeCsi = findCsiForSocket(active);
                    if(activeCsi.has_value() && std::find(csis.begin(), csis.end(), *activeCsi) != csis.end()) {
                        activeCsis.push_back(*activeCsi);
                    }
                }
                if(activeCsis != std::vector<uint32_t>{*csi}) {
                    throw std::runtime_error(
                        fmt::format("CCM EEPROM of {} is not accessible: I2C bus {} is shared by {}, so it must be the only active camera on it (active: {})",
                                    dai::toString(socket),
                                    bus,
                                    cameraSocketNames(csis),
                                    activeCsis.empty() ? "none" : cameraSocketNames(activeCsis)));
                }
            }
            return bus;
        }
    }
    throw std::runtime_error(fmt::format("CCM EEPROM of {} is not accessible: its I2C bus isn't in the device tree", dai::toString(socket)));
}

void CameraSingleton::setCameraActive(dai::CameraBoardSocket socket, bool active) {
    std::lock_guard<std::mutex> lock(activeCamerasMtx);
    if(active) {
        activeCameras.insert(socket);
    } else {
        activeCameras.erase(socket);
    }
}

std::set<dai::CameraBoardSocket> CameraSingleton::getActiveCameras() {
    std::lock_guard<std::mutex> lock(activeCamerasMtx);
    return activeCameras;
}

void CameraSingleton::probeCbaEeproms() {
    std::set<dai::CameraBoardSocket> socketsToProbe;

    auto* sidechannel = LuxonisSidechannel::tryGetInstance();
    if(sidechannel == nullptr) {
        return;
    }

    const auto sensorsGet = sidechannel->ops.sensors_get;
    if(sensorsGet != nullptr) {
        lux_sc_sensors_get_result_t result{};
        if(sensorsGet(&result) == 0) {
            const auto count = std::min<int>(result.sensors_len, LUX_SC_MAX_CAMERA_SOCKETS);
            for(int index = 0; index < count; ++index) {
                const auto socket = static_cast<dai::CameraBoardSocket>(result.sensors[index].socket);
                if(socket != dai::CameraBoardSocket::AUTO) {
                    socketsToProbe.insert(socket);
                }
            }
        } else {
            DAI_WARN("Failed to query sensors for CBA EEPROM probing");
        }
    }

    if(socketsToProbe.empty() && sidechannel->ops.camera_socket_for_csi_get != nullptr) {
        for(int csiIndex = 0; csiIndex < LUX_SC_MAX_CAMERA_SOCKETS; ++csiIndex) {
            const auto result = static_cast<lux_sc_camera_socket_for_csi_get_ret_t>(sidechannel->ops.camera_socket_for_csi_get(csiIndex));
            if(result.found) {
                socketsToProbe.insert(static_cast<dai::CameraBoardSocket>(result.depthai_socket));
            }
        }
    }

    std::set<uint32_t> csisWithEeprom;
    bool camxReadEeproms = false;
    {
        auto& fromCamx = socketEepromsFromCamx();
        std::lock_guard<std::mutex> lock(fromCamx.mtx);
        camxReadEeproms = fromCamx.called;
        csisWithEeprom = fromCamx.csisWithEeprom;
    }
    if(!camxReadEeproms) {
        const auto model = dai::gate::DeviceModel::get();
        if(model != dai::gate::DeviceModel::Model::OAK4_FFC && model != dai::gate::DeviceModel::Model::DEV_KIT) {  // The only boards with CBA connectors
            DAI_LOG("Skipping optional CBA EEPROM probing: CamX read no socket EEPROMs, and this board has no CBA connectors");
            return;
        }
    }

    std::map<int, std::optional<uint16_t>> addressByBus;
    std::set<int> timedOutBuses;  // A bus without a pull-up stalls ~3 s per address instead of NACKing, and the host's first RPC waits only 10 s
    std::string uncheckedSockets;
    for(const auto socket : socketsToProbe) {
        const auto csiIndex = findCsiForSocket(socket);
        if(!csiIndex.has_value()) {
            continue;
        }
        if(camxReadEeproms && csisWithEeprom.count(*csiIndex) == 0) {  // Its bus may have no pull-up while the sensor is off
            DAI_LOG("Skipping optional CBA EEPROM probing for socket {}: the device tree describes no EEPROM that answered", dai::toString(socket));
            continue;
        }

        const auto bus = findI2cBusForCsi(*csiIndex);
        if(!bus.has_value()) {
            DAI_LOG("Skipping optional CBA EEPROM probing for socket {}: couldn't determine I2C bus for CSI{}", dai::toString(socket), *csiIndex);
            continue;
        }

        if(addressByBus.find(*bus) == addressByBus.end()) {
            bool timedOut = false;
            addressByBus[*bus] = findCbaEepromAddress(*bus, timedOut);
            if(timedOut) {
                timedOutBuses.insert(*bus);
            }
        }
        if(timedOutBuses.count(*bus) != 0) {
            uncheckedSockets += fmt::format("{}{} (I2C bus {})", uncheckedSockets.empty() ? "" : ", ", dai::toString(socket), *bus);
            continue;
        }
        const auto address = addressByBus[*bus];
        if(!address.has_value()) {
            DAI_LOG("No optional CBA EEPROM detected for socket {} on bus {}", dai::toString(socket), *bus);
            continue;
        }
        DAI_LOG("CBA EEPROM for socket {} detected at 0x{:02x} on /dev/i2c-{}", dai::toString(socket), *address, *bus);
        std::lock_guard<std::mutex> lock(cbaEepromsMtx);
        cbaEeproms[socket] = {*bus, *address};
    }

    if(!uncheckedSockets.empty()) {
        DAI_WARN("Could not check {} for a CBA EEPROM: the I2C bus timed out instead of answering", uncheckedSockets);
    }
}

std::optional<CameraSingleton::CbaEeprom> CameraSingleton::getCbaEeprom(dai::CameraBoardSocket socket) {
    std::lock_guard<std::mutex> lock(cbaEepromsMtx);
    const auto entry = cbaEeproms.find(socket);
    if(entry == cbaEeproms.end()) {
        return std::nullopt;
    }
    return entry->second;
}
