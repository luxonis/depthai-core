#include <algorithm>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "depthai/beta/device/LocalCalibrationOrigin.hpp"
#include "depthai/beta/device/MultiDeviceCalibrationHandler.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "depthai/pipeline/node/internal/XLinkInHost.hpp"
#include "depthai/pipeline/node/internal/XLinkOutHost.hpp"
#include "pipeline/AsyncStopScope.hpp"
#include "pipeline/PipelineImpl.hpp"
#include "spdlog/fmt/fmt.h"
#include "utility/DistortionRefinementUtils.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"

namespace dai {

std::shared_ptr<Device> PipelineImpl::getAssignedDevice(const std::shared_ptr<Node>& node) {
    if(node->runOnHost()) {
        return nullptr;
    }
    auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(node);
    if(deviceNode == nullptr) {
        return nullptr;
    }
    return deviceNode->getDevice();
}

std::shared_ptr<Device> PipelineImpl::resolvePipelineDevice(const std::shared_ptr<Device>& device) const {
    if(device == nullptr) {
        throw std::invalid_argument("Device is null");
    }
    if(device == defaultDevice || std::find(devices.begin(), devices.end(), device) != devices.end()) {
        return device;
    }
    throw std::invalid_argument("Device is not part of this pipeline - add it with addDevice or use it with a node first");
}

bool PipelineImpl::isHostOnly() const {
    for(const auto& node : nodes) {
        if(!node->runOnHost()) {
            return false;
        }
    }
    return true;
}

std::vector<std::shared_ptr<Device>> PipelineImpl::getAllAssignedDevices() const {
    std::vector<std::shared_ptr<Device>> assigned;
    std::unordered_set<Device*> seen;
    for(const auto& node : getAllNodes()) {
        auto device = getAssignedDevice(node);
        if(device != nullptr && seen.insert(device.get()).second) {
            assigned.push_back(std::move(device));
        }
    }
    return assigned;
}

std::shared_ptr<Device> PipelineImpl::registerDevice(std::shared_ptr<Device> device) {
    if(device == nullptr) {
        throw std::invalid_argument("Device is null");
    }
    if(device == defaultDevice) {
        return device;
    }
    for(const auto& registered : devices) {
        if(registered == device) {
            return device;
        }
    }
    {
        std::lock_guard<std::mutex> lock(lifecycleMtx);
        if(lifecycleState != LifecycleState::IDLE) {
            throw std::runtime_error("Cannot add a device to a running pipeline");
        }
    }
    const auto deviceId = device->getDeviceInfo().getDeviceId();
    auto sameId = [&deviceId](const std::shared_ptr<Device>& other) { return other != nullptr && other->getDeviceInfo().getDeviceId() == deviceId; };
    if(sameId(defaultDevice) || std::any_of(devices.begin(), devices.end(), sameId)) {
        if(deviceId.empty()) {
            throw std::invalid_argument("A Device without a device id is already part of the pipeline - at most one such device can be assigned");
        }
        throw std::invalid_argument(fmt::format("A different Device instance with id '{}' is already part of the pipeline", deviceId));
    }

    if(defaultDevice == nullptr) {
        promoteToMaster(device);
    } else {
        devices.push_back(device);
    }
    return device;
}

void PipelineImpl::promoteToMaster(const std::shared_ptr<Device>& device) {
    defaultDevice = device;

    for(const auto& node : getAllNodes()) {
        if(auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(node)) {
            if(deviceNode->getDevice() == nullptr) {
                deviceNode->setDevice(device);
            }
        }
    }

    if(hostProperties.has_value()) {
        const DeviceProperties defaults{};
        const auto& props = *hostProperties;
        std::optional<EepromData> calibData;
        {
            std::lock_guard<std::mutex> lock(calibMtx);
            calibData = props.calibData;
        }
        if(calibData.has_value()) {
            device->setCalibration(calibData);
        }
        if(props.xlinkChunkSize != defaults.xlinkChunkSize) {
            device->setXLinkChunkSize(props.xlinkChunkSize);
        }
        if(props.sippBufferSize != defaults.sippBufferSize) {
            device->setSippBufferSize(props.sippBufferSize);
        }
        if(props.sippDmaBufferSize != defaults.sippDmaBufferSize) {
            device->setSippDmaBufferSize(props.sippDmaBufferSize);
        }
        if(!props.cameraTuningBlobUri.empty()) {
            device->setCameraTuningBlob(props.cameraTuningBlobUri, props.cameraTuningBlobSize.value_or(0));
        }
        for(const auto& socketUri : props.cameraSocketTuningBlobUri) {
            auto sizeIt = props.cameraSocketTuningBlobSize.find(socketUri.first);
            device->setCameraSocketTuningBlob(socketUri.first, socketUri.second, sizeIt != props.cameraSocketTuningBlobSize.end() ? sizeIt->second : 0);
        }
    }
}

std::vector<std::shared_ptr<Device>> PipelineImpl::getDevices() const {
    std::vector<std::shared_ptr<Device>> result;
    if(defaultDevice != nullptr) {
        result.push_back(defaultDevice);
    }
    result.insert(result.end(), devices.begin(), devices.end());
    return result;
}

GlobalProperties PipelineImpl::getGlobalProperties() const {
    std::lock_guard<std::mutex> lock(multiDeviceCalibMtx);
    return globalProperties;
}

void PipelineImpl::setGlobalProperties(const GlobalProperties& globalProperties) {
    std::lock_guard<std::mutex> lock(multiDeviceCalibMtx);
    this->globalProperties = globalProperties;
}

void PipelineImpl::enableDistortionRefinement(bool enable) {
    DAI_CHECK_V(!isBuilt(), "Cannot change distortion refinement once the pipeline is built.");
    globalProperties.distortionRefinement = enable;
}

void PipelineImpl::validateDistortionRefinement() const {
    if(!globalProperties.distortionRefinement) return;
    static const std::unordered_set<std::string> openCvModelNodes = {
        "BasaltVIO",
        "MultiDeviceCalibration",
        "RTABMapSLAM",
        "RTABMapVIO",
        "ToF",
        "ToFStereoFusion",
    };
    std::string conflict;
    const auto refuse = [&conflict](const std::string& what) {
        if(conflict.empty()) conflict = what;
    };
    bool hasRefinement = false;
    if(const auto eeprom = getEepromData()) {
        hasRefinement = !eeprom->distortionRefinements.empty();
        for(const auto& entry : eeprom->distortionRefinements) utility::findDistortionRefinement(*eeprom, entry.first);
    }
    for(const auto& node : getAllNodes()) {
        if(openCvModelNodes.count(node->getName()) != 0) {
            Logging::getInstance().logger.info("{} uses the OpenCV lens model without the distortion refinements", node->getName());
        }
        if(const auto camera = std::dynamic_pointer_cast<node::Camera>(node)) {
            const auto socket = camera->getBoardSocket();
            const auto device = camera->getDevice() ? camera->getDevice() : defaultDevice;
            DAI_CHECK_V(device != nullptr, "Distortion refinement needs a device to read the calibration of {}", toString(socket));
            if(!utility::findDistortionRefinement(device->getCalibration().getEepromData(), socket)) {
                Logging::getInstance().logger.info("Camera {} has no distortion refinement; its OpenCV model is used as it is", toString(socket));
            } else {
                hasRefinement = true;
            }
        } else if(const auto stereo = std::dynamic_pointer_cast<node::StereoDepth>(node)) {
            if(stereo->properties.mesh.meshSize) refuse("a StereoDepth custom mesh");
            if(stereo->properties.useHomographyRectification.value_or(false))
                refuse("StereoDepth homography rectification (useHomographyRectification, enableDistortionCorrection(false))");
        }
    }
    if(!hasRefinement) {
        Logging::getInstance().logger.warn("Distortion refinement is enabled, but the calibration has none: every camera uses its OpenCV model");
    } else if(!conflict.empty()) {
        throw std::runtime_error(fmt::format(
            "Distortion refinement is enabled, but {} does not apply it. Create the pipeline without it or without enableDistortionRefinement()", conflict));
    }
}

void PipelineImpl::setDefaultDeviceProperties(const DeviceProperties& deviceProperties) {
    if(defaultDevice) {
        defaultDevice->setProperties(deviceProperties);
    } else if(defaultDeviceProperties != nullptr) {
        defaultDeviceProperties->setFrom(deviceProperties);
    }
}

void PipelineImpl::setDefaultDevicePropertiesRef(DeviceProperties* deviceProperties) {
    if(deviceProperties == nullptr) {
        throw std::runtime_error("deviceProperties pointer cannot be null.");
    }
    defaultDeviceProperties = deviceProperties;
}

std::optional<DeviceProperties> PipelineImpl::getDefaultDeviceProperties() const {
    if(defaultDevice) {
        return defaultDevice->getProperties();
    } else if(defaultDeviceProperties != nullptr) {
        return *defaultDeviceProperties;
    }
    return std::nullopt;
}

Device::Config PipelineImpl::getDeviceConfig() const {
    Device::Config config;
    config.board = board;
    return config;
}

Device::Config PipelineImpl::getDeviceConfig(const std::shared_ptr<Device>& device) const {
    resolvePipelineDevice(device);
    Device::Config config;
    config.board = getBoardConfig(device);
    return config;
}

void PipelineImpl::setCameraTuningBlobPath(const fs::path& path) {
    std::string assetKey = "camTuning";

    auto asset = assetManager.set(assetKey, path);

    if(defaultDevice) {
        defaultDevice->setCameraTuningBlob(asset->getRelativeUri(), static_cast<uint32_t>(asset->getSize()));
    } else if(defaultDeviceProperties != nullptr) {
        defaultDeviceProperties->cameraTuningBlobUri = asset->getRelativeUri();
        defaultDeviceProperties->cameraTuningBlobSize = static_cast<uint32_t>(asset->getSize());
    }
}

void PipelineImpl::setCameraTuningBlobPath(CameraBoardSocket socket, const fs::path& path) {
    std::string assetKey = "camTuning";
    assetKey += "_" + std::to_string(static_cast<int>(socket));

    auto asset = assetManager.set(assetKey, path);

    if(defaultDevice) {
        defaultDevice->setCameraSocketTuningBlob(socket, asset->getRelativeUri(), static_cast<uint32_t>(asset->getSize()));
    } else if(defaultDeviceProperties != nullptr) {
        defaultDeviceProperties->cameraSocketTuningBlobUri[socket] = asset->getRelativeUri();
        defaultDeviceProperties->cameraSocketTuningBlobSize[socket] = static_cast<uint32_t>(asset->getSize());
    }
}

void PipelineImpl::setCameraTuningBlobPath(const std::shared_ptr<Device>& device, const fs::path& path) {
    resolvePipelineDevice(device);
    std::string assetKey = "camTuning_" + device->getDeviceInfo().getDeviceId();
    auto asset = assetManager.set(assetKey, path);
    device->setCameraTuningBlob(asset->getRelativeUri(), static_cast<uint32_t>(asset->getSize()));
}

void PipelineImpl::setCameraTuningBlobPath(const std::shared_ptr<Device>& device, CameraBoardSocket socket, const fs::path& path) {
    resolvePipelineDevice(device);
    std::string assetKey = "camTuning_" + device->getDeviceInfo().getDeviceId() + "_" + std::to_string(static_cast<int>(socket));
    auto asset = assetManager.set(assetKey, path);
    device->setCameraSocketTuningBlob(socket, asset->getRelativeUri(), static_cast<uint32_t>(asset->getSize()));
}

void PipelineImpl::setXLinkChunkSize(int sizeBytes) {
    if(defaultDevice) {
        defaultDevice->setXLinkChunkSize(sizeBytes);
    } else if(defaultDeviceProperties != nullptr) {
        defaultDeviceProperties->xlinkChunkSize = sizeBytes;
    }
}

void PipelineImpl::setXLinkChunkSize(const std::shared_ptr<Device>& device, int sizeBytes) {
    resolvePipelineDevice(device)->setXLinkChunkSize(sizeBytes);
}

void PipelineImpl::setSippBufferSize(int sizeBytes) {
    if(defaultDevice) {
        defaultDevice->setSippBufferSize(sizeBytes);
    } else if(defaultDeviceProperties != nullptr) {
        defaultDeviceProperties->sippBufferSize = sizeBytes;
    }
}

void PipelineImpl::setSippBufferSize(const std::shared_ptr<Device>& device, int sizeBytes) {
    resolvePipelineDevice(device)->setSippBufferSize(sizeBytes);
}

void PipelineImpl::setSippDmaBufferSize(int sizeBytes) {
    if(defaultDevice) {
        defaultDevice->setSippDmaBufferSize(sizeBytes);
    } else if(defaultDeviceProperties != nullptr) {
        defaultDeviceProperties->sippDmaBufferSize = sizeBytes;
    }
}

void PipelineImpl::setSippDmaBufferSize(const std::shared_ptr<Device>& device, int sizeBytes) {
    resolvePipelineDevice(device)->setSippDmaBufferSize(sizeBytes);
}

void PipelineImpl::setBoardConfig(BoardConfig boardCfg) {
    board = std::move(boardCfg);
}

void PipelineImpl::setBoardConfig(const std::shared_ptr<Device>& device, const BoardConfig& boardCfg) {
    resolvePipelineDevice(device);
    if(device == defaultDevice) {
        board = boardCfg;
    } else {
        deviceBoardConfigs[device.get()] = boardCfg;
    }
}

BoardConfig PipelineImpl::getBoardConfig() const {
    return board;
}

BoardConfig PipelineImpl::getBoardConfig(const std::shared_ptr<Device>& device) const {
    resolvePipelineDevice(device);
    if(device == defaultDevice) {
        return board;
    }
    auto it = deviceBoardConfigs.find(device.get());
    if(it != deviceBoardConfigs.end()) {
        return it->second;
    }
    return BoardConfig{};
}

void PipelineImpl::setAutoCalibrationMode(PipelineAutoCalibrationMode mode) {
    DAI_CHECK_V(!isBuilt(), "Cannot change auto calibration mode once the pipeline is built.");
    autoCalibrationMode = mode;
    autoCalibrationModeSetByApi = true;
}

PipelineAutoCalibrationMode PipelineImpl::getAutoCalibrationMode() const {
    return autoCalibrationMode;
}

void PipelineImpl::setAutoCalibrationWorldConstraints(const WorldConstraints& constraints) {
    DAI_CHECK_V(!isBuilt(), "Cannot change the auto calibration world constraints once the pipeline is built.");
    constraints.validate();
    if(constraints.empty()) {
        throw std::invalid_argument("Pipeline::setAutoCalibrationWorldConstraints: at least one marker or socket distance is required");
    }
    autoCalibrationWorldConstraints = constraints;
}

void PipelineImpl::clearAutoCalibrationWorldConstraints() {
    DAI_CHECK_V(!isBuilt(), "Cannot change the auto calibration world constraints once the pipeline is built.");
    autoCalibrationWorldConstraints.reset();
}

std::optional<WorldConstraints> PipelineImpl::getAutoCalibrationWorldConstraints() const {
    return autoCalibrationWorldConstraints;
}

void PipelineImpl::setCalibrationData(const CalibrationHandler& calibrationDataHandler) {
    setEepromData(calibrationDataHandler.getEepromData());
}

void PipelineImpl::setCalibrationData(const std::shared_ptr<Device>& device, const CalibrationHandler& calibrationDataHandler) {
    setEepromData(device, calibrationDataHandler.getEepromData());
}

bool PipelineImpl::isCalibrationDataAvailable() const {
    if(defaultDevice) {
        return defaultDevice->isCalibrationAvailable();
    }
    if(defaultDeviceProperties != nullptr) {
        std::lock_guard<std::mutex> lock(calibMtx);
        return defaultDeviceProperties->calibData.has_value();
    }
    return false;
}

bool PipelineImpl::isCalibrationDataAvailable(const std::shared_ptr<Device>& device) const {
    return resolvePipelineDevice(device)->isCalibrationAvailable();
}

CalibrationHandler PipelineImpl::getCalibrationData() const {
    if(defaultDevice) {
        return defaultDevice->getCalibration();
    }
    if(defaultDeviceProperties != nullptr && defaultDeviceProperties->calibData.has_value()) {
        std::lock_guard<std::mutex> lock(calibMtx);
        if(defaultDeviceProperties->calibData.has_value()) {
            return CalibrationHandler(defaultDeviceProperties->calibData.value());
        }
    }
    throw std::runtime_error("No default device properties set in pipeline");
}

CalibrationHandler PipelineImpl::getCalibrationData(const std::shared_ptr<Device>& device) const {
    return resolvePipelineDevice(device)->getCalibration();
}

void PipelineImpl::setEepromData(std::optional<EepromData> eepromData) {
    if(defaultDevice) {
        defaultDevice->setCalibration(eepromData);
    } else if(defaultDeviceProperties != nullptr) {
        std::lock_guard<std::mutex> lock(calibMtx);
        defaultDeviceProperties->calibData = std::move(eepromData);
        defaultDeviceProperties->eepromId += 1;
    }
}

void PipelineImpl::setEepromData(const std::shared_ptr<Device>& device, const std::optional<EepromData>& eepromData) {
    resolvePipelineDevice(device)->setCalibration(eepromData);
}

std::optional<EepromData> PipelineImpl::getEepromData() const {
    if(defaultDevice) {
        if(auto calibration = defaultDevice->tryGetCalibration()) {
            return calibration->getEepromData();
        }
        return std::nullopt;
    }
    if(defaultDeviceProperties != nullptr) {
        std::unique_lock<std::mutex> lock(calibMtx);
        return defaultDeviceProperties->calibData;
    }
    return std::nullopt;
}

std::optional<EepromData> PipelineImpl::getEepromData(const std::shared_ptr<Device>& device) const {
    if(auto calibration = resolvePipelineDevice(device)->tryGetCalibration()) {
        return calibration->getEepromData();
    }
    return std::nullopt;
}

uint32_t PipelineImpl::getEepromId() const {
    if(defaultDevice) {
        return defaultDevice->getProperties().eepromId;
    }
    if(defaultDeviceProperties != nullptr) {
        std::unique_lock<std::mutex> lock(calibMtx);
        return defaultDeviceProperties->eepromId;
    }
    return 0;
}

uint32_t PipelineImpl::getEepromId(const std::shared_ptr<Device>& device) const {
    return resolvePipelineDevice(device)->getProperties().eepromId;
}

void PipelineImpl::setDeviceProperties(const std::shared_ptr<Device>& device, const DeviceProperties& deviceProperties) {
    resolvePipelineDevice(device)->setProperties(deviceProperties);
}

DeviceProperties PipelineImpl::getDeviceProperties(const std::shared_ptr<Device>& device) const {
    return resolvePipelineDevice(device)->getProperties();
}

void PipelineImpl::setMultiDeviceCalibration(std::vector<MultiDeviceExtrinsics> graph) {
    applyMultiDeviceCalibration(std::move(graph));
}

std::optional<std::vector<MultiDeviceExtrinsics>> PipelineImpl::getMultiDeviceCalibration() const {
    std::lock_guard<std::mutex> lock(multiDeviceCalibMtx);
    return globalProperties.multiDeviceCalibration;
}

void PipelineImpl::clearMultiDeviceCalibration() {
    applyMultiDeviceCalibration(std::nullopt);
}

void PipelineImpl::applyMultiDeviceCalibration(std::optional<std::vector<MultiDeviceExtrinsics>> graph) {
    std::optional<beta::MultiDeviceCalibrationHandler> handler;
    if(graph.has_value()) {
        handler.emplace(*graph);
    }

    std::lock_guard<std::mutex> lock(multiDeviceCalibMtx);

    if(!isBuilt()) {
        globalProperties.multiDeviceCalibration = std::move(graph);
        return;
    }

    const auto assignedDevices = getAllAssignedDevices();
    std::vector<std::string> deviceIds;
    deviceIds.reserve(assignedDevices.size());
    for(const auto& device : assignedDevices) {
        deviceIds.push_back(device->getDeviceId());
    }

    if(handler.has_value()) {
        for(size_t i = 0; i < assignedDevices.size(); ++i) {
            const auto& deviceId = deviceIds[i];
            if(!handler->getDeviceSocket(deviceId).has_value()) {
                continue;
            }
            std::optional<EepromData> calibration;
            if(isCalibrationDataAvailable(assignedDevices[i])) {
                calibration = getCalibrationData(assignedDevices[i]).getEepromData();
            }
            handler->validateLocalOrigin(deviceId, beta::describeLocalCalibration(calibration, assignedDevices[i]->getPlatform()));
        }
    }

    const auto previous = globalProperties.multiDeviceCalibration;
    for(size_t i = 0; i < assignedDevices.size(); ++i) {
        try {
            assignedDevices[i]->setMultiDeviceCalibration(graph);
        } catch(const std::exception& ex) {
            std::string rollbackNote;
            for(size_t j = 0; j <= i; ++j) {
                try {
                    assignedDevices[j]->setMultiDeviceCalibration(previous);
                } catch(const std::exception& rollbackEx) {
                    Logging::getInstance().logger.warn(
                        "Failed to restore previous multi-device calibration on device '{}': {}", deviceIds[j], rollbackEx.what());
                    if(j == i) {
                        rollbackNote = " (its multi-device calibration state could not be confirmed)";
                    }
                }
            }
            throw std::runtime_error(fmt::format("Failed to set multi-device calibration on device '{}': {}{}", deviceIds[i], ex.what(), rollbackNote));
        }
    }
    globalProperties.multiDeviceCalibration = std::move(graph);
}

void PipelineImpl::resetConnections(DeviceBase* device) {
    for(auto node : getAllNodes()) {
        auto tmp = std::dynamic_pointer_cast<node::internal::XLinkInHost>(node);
        if(tmp) {
            auto it = bridgeHostDevices.find(tmp->id);
            auto bridgeDevice = it != bridgeHostDevices.end() ? it->second : defaultDevice;
            if(device == nullptr || (bridgeDevice != nullptr && bridgeDevice.get() == device)) {
                if(bridgeDevice == nullptr || bridgeDevice->getConnection() == nullptr) throw std::runtime_error("Connection lost");
                tmp->setConnection(bridgeDevice->getConnection());
            }
        }
        auto tmp2 = std::dynamic_pointer_cast<node::internal::XLinkOutHost>(node);
        if(tmp2) {
            auto it = bridgeHostDevices.find(tmp2->id);
            auto bridgeDevice = it != bridgeHostDevices.end() ? it->second : defaultDevice;
            if(device == nullptr || (bridgeDevice != nullptr && bridgeDevice.get() == device)) {
                if(bridgeDevice == nullptr || bridgeDevice->getConnection() == nullptr) throw std::runtime_error("Connection lost");
                tmp2->setConnection(bridgeDevice->getConnection());
            }
        }
    }

    if(!isHostOnly()) {
        for(const auto& assignedDevice : getAllAssignedDevices()) {
            if(device == nullptr || assignedDevice.get() == device) {
                assignedDevice->startPipeline(Pipeline(shared_from_this()));
            }
        }
    }
}

void PipelineImpl::disconnectXLinkHosts(DeviceBase* device) {
    for(auto node : getAllNodes()) {
        auto tmp = std::dynamic_pointer_cast<node::internal::XLinkInHost>(node);
        if(tmp) {
            auto it = bridgeHostDevices.find(tmp->id);
            auto bridgeDevice = it != bridgeHostDevices.end() ? it->second : defaultDevice;
            if(device == nullptr || (bridgeDevice != nullptr && bridgeDevice.get() == device)) tmp->disconnect();
        }
        auto tmp2 = std::dynamic_pointer_cast<node::internal::XLinkOutHost>(node);
        if(tmp2) {
            auto it = bridgeHostDevices.find(tmp2->id);
            auto bridgeDevice = it != bridgeHostDevices.end() ? it->second : defaultDevice;
            if(device == nullptr || (bridgeDevice != nullptr && bridgeDevice.get() == device)) tmp2->disconnect();
        }
    }
}

void PipelineImpl::onDeviceStateChanged(DeviceBase* device, DeviceState state) {
    std::shared_ptr<Device> devicePtr;
    for(const auto& d : getDevices()) {
        if(static_cast<DeviceBase*>(d.get()) == device) {
            devicePtr = d;
            break;
        }
    }
    if(devicePtr == nullptr) {
        return;
    }

    bool active = false;
    std::function<void(std::shared_ptr<Device>, DeviceState)> callback;
    {
        std::lock_guard<std::mutex> lock(deviceStateMtx);
        deviceStates[device] = state;
        active = isActive();
        if(active) callback = deviceStateCallback;
    }
    if(state == DeviceState::FAILED) {
        disconnectXLinkHosts(device);
    }
    if(!active) return;

    bool shouldStop = false;
    const bool fatal = fatalDevices.count(devicePtr.get()) > 0;
    const bool strict = stopOnDeviceLoss;
    if(state == DeviceState::FAILED) {
        const auto assignedDevices = getAllAssignedDevices();
        bool carriesNodes = false;
        bool anyAlive = false;
        {
            std::lock_guard<std::mutex> lock(deviceStateMtx);
            for(const auto& d : assignedDevices) {
                if(d == devicePtr) carriesNodes = true;
                auto it = deviceStates.find(static_cast<DeviceBase*>(d.get()));
                if(it == deviceStates.end() || it->second != DeviceState::FAILED) {
                    anyAlive = true;
                }
            }
        }
        shouldStop = fatal || (carriesNodes && (strict || !anyAlive));
    }
    if(callback) {
        try {
            const AsyncStopScope asyncStop;
            callback(devicePtr, state);
        } catch(const std::exception& ex) {
            Logging::getInstance().logger.error("Device state callback threw: {}", ex.what());
        }
    }
    if(shouldStop) {
        Logging::getInstance().logger.warn("Stopping pipeline - device {} is gone for good and was {}",
                                           devicePtr->getDeviceInfo().getDeviceId(),
                                           fatal    ? "a fatal device"
                                           : strict ? "running nodes with stopOnDeviceLoss set"
                                                    : "the last device alive");
        requestStop();
    }
}

DeviceState PipelineImpl::getDeviceState(const std::shared_ptr<Device>& device) const {
    resolvePipelineDevice(device);
    std::lock_guard<std::mutex> lock(deviceStateMtx);
    auto it = deviceStates.find(device.get());
    if(it == deviceStates.end()) {
        return DeviceState::RUNNING;
    }
    return it->second;
}

void PipelineImpl::setDeviceStateCallback(std::function<void(std::shared_ptr<Device>, DeviceState)> callback) {
    std::lock_guard<std::mutex> lock(deviceStateMtx);
    deviceStateCallback = std::move(callback);
}

}  // namespace dai
