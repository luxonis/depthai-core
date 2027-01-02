#include <exception>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pipeline/PipelineImpl.hpp"
#include "spdlog/fmt/fmt.h"
#include "utility/Logging.hpp"
#include "utility/Platform.hpp"

namespace dai {

namespace {

fs::path getAbsUri(const fs::path& uri, const fs::path& cwd) {
    const auto uriString = platform::pathToUtf8String(uri);
    const auto cwdString = platform::pathToUtf8String(cwd);
    const auto colonLocation = uriString.find(':');
    const std::string resourceType = uriString.substr(0, colonLocation + 1);
    if(uriString[colonLocation + 1] == '/') {
        return uri;
    }
    return fs::path{resourceType + cwdString + uriString.substr(colonLocation + 1)};
}

}  // namespace

struct Pipeline::Owner {
    std::shared_ptr<PipelineImpl> impl;

    explicit Owner(std::shared_ptr<PipelineImpl> impl) : impl(std::move(impl)) {}

    ~Owner() {
        try {
            impl->shutdown();
        } catch(const std::exception& ex) {
            Logging::getInstance().logger.error("Failed to stop pipeline during destruction: {}", ex.what());
        } catch(...) {
            Logging::getInstance().logger.error("Failed to stop pipeline during destruction: unknown exception");
        }
    }
};

PipelineImpl::PipelineImpl(bool createImplicitDevice) : assetManager("/pipeline/") {
    if(createImplicitDevice) {
        defaultDevice = std::make_shared<Device>();
    } else {
        hostProperties = DeviceProperties();
        defaultDeviceProperties = &hostProperties.value();
    }
}

PipelineImpl::PipelineImpl(std::shared_ptr<Device> device) : assetManager("/pipeline/"), defaultDevice{std::move(device)} {}

Pipeline::Pipeline(bool createImplicitDevice) : pimpl(std::make_shared<PipelineImpl>(createImplicitDevice)), owner(std::make_shared<Owner>(pimpl)) {}

Pipeline::Pipeline(std::shared_ptr<Device> device) : pimpl(std::make_shared<PipelineImpl>(std::move(device))), owner(std::make_shared<Owner>(pimpl)) {}

Pipeline::Pipeline(std::shared_ptr<PipelineImpl> pimpl) : pimpl(std::move(pimpl)) {}

std::vector<std::shared_ptr<Node>> Pipeline::getSourceNodes() {
    return impl()->getSourceNodes();
}

GlobalProperties Pipeline::getGlobalProperties() const {
    return impl()->getGlobalProperties();
}

void Pipeline::setGlobalProperties(GlobalProperties globalProperties) {  // NOLINT(performance-unnecessary-value-param)
    impl()->setGlobalProperties(globalProperties);
}

void Pipeline::enableDistortionRefinement(bool enable) {
    impl()->enableDistortionRefinement(enable);
}

bool Pipeline::isDistortionRefinementEnabled() const {
    return impl()->getGlobalProperties().distortionRefinement;
}

void Pipeline::setDefaultDeviceProperties(DeviceProperties deviceProperties) {  // NOLINT(performance-unnecessary-value-param)
    impl()->setDefaultDeviceProperties(deviceProperties);
}

void Pipeline::setDefaultDevicePropertiesRef(DeviceProperties* deviceProperties) {
    impl()->setDefaultDevicePropertiesRef(deviceProperties);
}

std::optional<DeviceProperties> Pipeline::getDefaultDeviceProperties() const {
    return impl()->getDefaultDeviceProperties();
}

PipelineSchema Pipeline::getPipelineSchema(SerializationType type, bool includePipelineDebugging) const {
    return impl()->getPipelineSchema(type, includePipelineDebugging);
}

PipelineSchema Pipeline::getDevicePipelineSchema(SerializationType type, bool includePipelineDebugging) const {
    return impl()->getDevicePipelineSchema(type, includePipelineDebugging);
}

void Pipeline::serialize(PipelineSchema& schema, Assets& assets, std::vector<std::uint8_t>& assetStorage) const {
    impl()->serialize(schema, assets, assetStorage);
}

nlohmann::json Pipeline::serializeToJson(bool includeAssests) const {
    return impl()->serializeToJson(includeAssests);
}

void Pipeline::add(std::shared_ptr<Node> node) {
    impl()->add(std::move(node));
}

void Pipeline::remove(std::shared_ptr<Node> node) {  // NOLINT(performance-unnecessary-value-param)
    impl()->remove(node);
}

std::vector<std::shared_ptr<Node>> Pipeline::getAllNodes() const {
    return impl()->getAllNodes();
}

std::shared_ptr<const Node> Pipeline::getNode(Node::Id id) const {
    return impl()->getNode(id);
}

std::shared_ptr<Node> Pipeline::getNode(Node::Id id) {
    return impl()->getNode(id);
}

std::vector<Node::Connection> Pipeline::getConnections() const {
    return impl()->getConnections();
}

const AssetManager& Pipeline::getAssetManager() const {
    return impl()->assetManager;
}

AssetManager& Pipeline::getAssetManager() {
    return impl()->assetManager;
}

void Pipeline::setOpenVINOVersion(OpenVINO::Version version) {
    impl()->forceRequiredOpenVINOVersion = version;
}

void Pipeline::setCalibrationData(CalibrationHandler calibrationDataHandler) {  // NOLINT(performance-unnecessary-value-param)
    impl()->setCalibrationData(calibrationDataHandler);
}

CalibrationHandler Pipeline::getCalibrationData() const {
    return impl()->getCalibrationData();
}

bool Pipeline::isCalibrationDataAvailable() const {
    return impl()->isCalibrationDataAvailable();
}

std::optional<EepromData> Pipeline::getEepromData() const {
    return impl()->getEepromData();
}

void Pipeline::setEepromData(std::optional<EepromData> eepromData) {
    impl()->setEepromData(std::move(eepromData));
}

void Pipeline::setMultiDeviceCalibration(std::vector<MultiDeviceExtrinsics> graph) {
    impl()->setMultiDeviceCalibration(std::move(graph));
}

std::optional<std::vector<MultiDeviceExtrinsics>> Pipeline::getMultiDeviceCalibration() const {
    return impl()->getMultiDeviceCalibration();
}

void Pipeline::clearMultiDeviceCalibration() {
    impl()->clearMultiDeviceCalibration();
}

uint32_t Pipeline::getEepromId() const {
    return impl()->getEepromId();
}

void Pipeline::setCameraTuningBlobPath(const fs::path& path) {
    impl()->setCameraTuningBlobPath(path);
}

void Pipeline::setCameraTuningBlobPath(CameraBoardSocket socket, const fs::path& path) {
    impl()->setCameraTuningBlobPath(socket, path);
}

void Pipeline::setXLinkChunkSize(int sizeBytes) {
    impl()->setXLinkChunkSize(sizeBytes);
}

void Pipeline::setSippBufferSize(int sizeBytes) {
    impl()->setSippBufferSize(sizeBytes);
}

void Pipeline::setSippDmaBufferSize(int sizeBytes) {
    impl()->setSippDmaBufferSize(sizeBytes);
}

void Pipeline::setBoardConfig(BoardConfig board) {
    impl()->setBoardConfig(std::move(board));
}

void Pipeline::setAutoCalibrationMode(AutoCalibrationMode mode) {
    impl()->setAutoCalibrationMode(mode);
}

Pipeline::AutoCalibrationMode Pipeline::getAutoCalibrationMode() const {
    return impl()->getAutoCalibrationMode();
}

void Pipeline::setAutoCalibrationWorldConstraints(const WorldConstraints& constraints) {
    impl()->setAutoCalibrationWorldConstraints(constraints);
}

void Pipeline::setAutoCalibrationWorldConstraintsFromJson(const std::string& json) {
    impl()->setAutoCalibrationWorldConstraints(WorldConstraints::fromJsonString(json));
}

void Pipeline::setAutoCalibrationWorldConstraintsFromFile(const std::filesystem::path& path) {
    impl()->setAutoCalibrationWorldConstraints(WorldConstraints::fromFile(path));
}

void Pipeline::clearAutoCalibrationWorldConstraints() {
    impl()->clearAutoCalibrationWorldConstraints();
}

std::optional<WorldConstraints> Pipeline::getAutoCalibrationWorldConstraints() const {
    return impl()->getAutoCalibrationWorldConstraints();
}

BoardConfig Pipeline::getBoardConfig() const {
    return impl()->getBoardConfig();
}

Device::Config Pipeline::getDeviceConfig() const {
    return impl()->getDeviceConfig();
}

bool Pipeline::isRunning() const {
    return impl()->isRunning();
}

bool Pipeline::isBuilt() const {
    return impl()->isBuilt();
}

void Pipeline::build() {
    impl()->build();
}

void Pipeline::buildDevice() {
    impl()->buildingOnHost = false;
    impl()->build();
}

void Pipeline::start() {
    impl()->start();
}

void Pipeline::wait() {
    impl()->wait();
}

void Pipeline::stop() {
    impl()->stop();
}

void Pipeline::processTasks(bool waitForTasks, double timeoutSeconds) {
    impl()->processTasks(waitForTasks, timeoutSeconds);
}

void Pipeline::run() {
    impl()->run();
}

std::shared_ptr<Device> Pipeline::getDefaultDevice() {
    return impl()->defaultDevice;
}

std::shared_ptr<const Device> Pipeline::getDefaultDevice() const {
    return impl()->defaultDevice;
}

std::shared_ptr<Device> Pipeline::addDevice(std::shared_ptr<Device> device) {
    return impl()->registerDevice(std::move(device));
}

std::shared_ptr<Device> Pipeline::addDevice(const DeviceInfo& deviceInfo) {
    return impl()->registerDevice(std::make_shared<Device>(deviceInfo));
}

std::shared_ptr<Device> Pipeline::addDevice(const std::string& idOrIpOrName) {
    return impl()->registerDevice(std::make_shared<Device>(idOrIpOrName));
}

std::vector<std::shared_ptr<Device>> Pipeline::getDevices() const {
    return impl()->getDevices();
}

DeviceState Pipeline::getDeviceState(const std::shared_ptr<Device>& device) const {
    return impl()->getDeviceState(device);
}

void Pipeline::setDeviceStateCallback(std::function<void(std::shared_ptr<Device>, DeviceState)> callback) {
    impl()->setDeviceStateCallback(std::move(callback));
}

void Pipeline::setStopOnDeviceLoss(bool stop) {
    impl()->stopOnDeviceLoss = stop;
}

bool Pipeline::getStopOnDeviceLoss() const {
    return impl()->stopOnDeviceLoss;
}

void Pipeline::setCameraTuningBlobPath(const std::shared_ptr<Device>& device, const fs::path& path) {
    impl()->setCameraTuningBlobPath(device, path);
}

void Pipeline::setCameraTuningBlobPath(const std::shared_ptr<Device>& device, CameraBoardSocket socket, const fs::path& path) {
    impl()->setCameraTuningBlobPath(device, socket, path);
}

void Pipeline::setXLinkChunkSize(const std::shared_ptr<Device>& device, int sizeBytes) {
    impl()->setXLinkChunkSize(device, sizeBytes);
}

void Pipeline::setSippBufferSize(const std::shared_ptr<Device>& device, int sizeBytes) {
    impl()->setSippBufferSize(device, sizeBytes);
}

void Pipeline::setSippDmaBufferSize(const std::shared_ptr<Device>& device, int sizeBytes) {
    impl()->setSippDmaBufferSize(device, sizeBytes);
}

void Pipeline::setBoardConfig(const std::shared_ptr<Device>& device, const BoardConfig& board) {
    impl()->setBoardConfig(device, board);
}

BoardConfig Pipeline::getBoardConfig(const std::shared_ptr<Device>& device) const {
    return impl()->getBoardConfig(device);
}

Device::Config Pipeline::getDeviceConfig(const std::shared_ptr<Device>& device) const {
    return impl()->getDeviceConfig(device);
}

void Pipeline::setCalibrationData(const std::shared_ptr<Device>& device, const CalibrationHandler& calibrationDataHandler) {
    impl()->setCalibrationData(device, calibrationDataHandler);
}

bool Pipeline::isCalibrationDataAvailable(const std::shared_ptr<Device>& device) const {
    return impl()->isCalibrationDataAvailable(device);
}

CalibrationHandler Pipeline::getCalibrationData(const std::shared_ptr<Device>& device) const {
    return impl()->getCalibrationData(device);
}

void Pipeline::setEepromData(const std::shared_ptr<Device>& device, const std::optional<EepromData>& eepromData) {
    impl()->setEepromData(device, eepromData);
}

std::optional<EepromData> Pipeline::getEepromData(const std::shared_ptr<Device>& device) const {
    return impl()->getEepromData(device);
}

uint32_t Pipeline::getEepromId(const std::shared_ptr<Device>& device) const {
    return impl()->getEepromId(device);
}

void Pipeline::setDeviceProperties(const std::shared_ptr<Device>& device, const DeviceProperties& deviceProperties) {
    impl()->setDeviceProperties(device, deviceProperties);
}

DeviceProperties Pipeline::getDeviceProperties(const std::shared_ptr<Device>& device) const {
    return impl()->getDeviceProperties(device);
}

std::string Pipeline::getTelemetryPipelineId() const {
    return impl()->telemetryPipelineId;
}

void Pipeline::addTask(std::function<void()> task) {
    impl()->addTask(std::move(task));
}

void Pipeline::enableHolisticRecord(const RecordConfig& config) {
    impl()->enableHolisticRecord(config);
}

void Pipeline::enableHolisticReplay(const std::string& pathToRecording, std::optional<HolisticReplayOnEnd> onEnd) {
    impl()->enableHolisticReplay(pathToRecording, onEnd);
}

bool Pipeline::isHolisticRecordEnabled() const {
    return impl()->isHolisticRecordEnabled();
}

bool Pipeline::isHolisticReplayEnabled() const {
    return impl()->isHolisticReplayEnabled();
}

void Pipeline::enablePipelineDebugging(bool enable) {
    if(this->isBuilt()) {
        throw std::runtime_error("Cannot change pipeline debugging state after pipeline is built");
    }
    impl()->enablePipelineDebugging = enable;
}

bool Pipeline::isPipelineDebuggingEnabled() const {
    return impl()->enablePipelineDebugging;
}

std::shared_ptr<MessageQueue> Pipeline::getPipelineStateOut() const {
    return impl()->pipelineStateOut;
}

std::shared_ptr<InputQueue> Pipeline::getPipelineStateRequest() const {
    return impl()->pipelineStateRequest;
}

PipelineStateApi Pipeline::getPipelineState() {
    return impl()->getPipelineState();
}

std::vector<uint8_t> PipelineImpl::loadResource(const fs::path& uri) {
    return loadResourceCwd(uri, "/pipeline");
}

std::vector<uint8_t> PipelineImpl::loadResourceCwd(const fs::path& uri, const fs::path& cwd, bool moveAsset) {
    struct ProtocolHandler {
        const char* protocol = nullptr;
        std::function<std::vector<uint8_t>(PipelineImpl&, const fs::path&)> handle = nullptr;
    };

    const std::vector<ProtocolHandler> protocolHandlers = {
        {"asset",
         [moveAsset](PipelineImpl& p, const fs::path& uri) -> std::vector<uint8_t> {
             const auto uriString = platform::pathToUtf8String(uri);
             auto asset = p.assetManager.get(uriString);
             if(asset != nullptr) {
                 if(moveAsset) {
                     p.assetManager.remove(uriString);
                     return std::move(asset->getData());
                 }
                 return asset->getData();
             }
             for(auto& node : p.nodes) {
                 auto& assetManager = node->getAssetManager();
                 auto asset = assetManager.get(uriString);
                 if(asset != nullptr) {
                     if(moveAsset) {
                         assetManager.remove(uriString);
                         return std::move(asset->getData());
                     }
                     return asset->getData();
                 }
             }
             throw std::invalid_argument(fmt::format("No asset with key ({}) found", uri));
         }},
    };

    for(const auto& handler : protocolHandlers) {
        const std::string protocolPrefix = std::string(handler.protocol) + ":";

        const auto uriString = platform::pathToUtf8String(uri);
        if(uriString.find(protocolPrefix) == 0) {
            fs::path path;
            if(protocolPrefix == "asset:") {
                const auto absUri = getAbsUri(uri, cwd);
                path = fs::path(platform::pathToUtf8String(absUri).substr(protocolPrefix.size()));
            } else {
                path = fs::path(uriString.substr(protocolPrefix.size()));
            }
            return handler.handle(*this, path);
        }
    }

    throw std::invalid_argument(fmt::format("No handler specified for following ({}) URI", uri));
}

}  // namespace dai
