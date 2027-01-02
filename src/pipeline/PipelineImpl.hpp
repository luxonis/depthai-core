#pragma once

#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/utility/AtomicBool.hpp"
#include "depthai/utility/LockingQueue.hpp"

namespace dai {

namespace utility {
class Telemetry;
}  // namespace utility

class PipelineImpl : public std::enable_shared_from_this<PipelineImpl> {
    friend class Pipeline;
    friend class Node;
    friend class Node::Input;
    friend class DeviceBase;
    friend class utility::Telemetry;

   public:
    explicit PipelineImpl(bool createImplicitDevice = true);
    explicit PipelineImpl(std::shared_ptr<Device> device);
    PipelineImpl(const PipelineImpl&) = delete;
    PipelineImpl& operator=(const PipelineImpl&) = delete;
    PipelineImpl(PipelineImpl&&) = delete;
    PipelineImpl& operator=(PipelineImpl&&) = delete;
    ~PipelineImpl();

   private:
    using NodeConnectionMap = Node::PipelineConnectionMap;

    enum class LifecycleState { IDLE, STARTING_DEVICES, STARTING_HOST, RUNNING, STOPPING };
    enum class CoordinatorMode { NONE, MONITORING, STOPPING };

    struct RecordPull {
        bool copied = false;
        bool removed = false;
    };

    static std::shared_ptr<Device> getAssignedDevice(const std::shared_ptr<Node>& node);
    static std::string createTelemetryPipelineId();

    template <class N, typename... Args>
    std::shared_ptr<N> create(Args&&... args) {
        return Pipeline(shared_from_this()).create<N>(std::forward<Args>(args)...);
    }

    Node::Id getNextUniqueId();
    std::vector<std::shared_ptr<Node>> getAllNodes() const;
    std::shared_ptr<Node> getNode(Node::Id id) const;
    std::vector<std::shared_ptr<Node>> getSourceNodes();
    void add(std::shared_ptr<Node> node);
    void remove(const std::shared_ptr<Node>& node);
    void adoptSubtree(const std::shared_ptr<Node>& root);
    NodeConnectionMap getConnectionMap() const;
    std::vector<Node::ConnectionInternal> getConnectionsInternal() const;
    std::vector<Node::Connection> getConnections() const;
    std::shared_ptr<Device> getInputSourceDevice(const Node::Input* input) const;
    bool isBuilt() const;
    void build();
    bool hasDynamicCalibration() const;
    std::pair<std::shared_ptr<dai::node::Camera>, std::shared_ptr<dai::node::Camera>> getStereoPair(const std::shared_ptr<Device>& device) const;
    PipelineSchema getPipelineSchema(SerializationType type = DEFAULT_SERIALIZATION_TYPE, bool includePipelineDebugging = true) const;
    PipelineSchema buildPipelineSchema(SerializationType type, bool includePipelineDebugging) const;
    void freezePipelineSchemas();
    void clearFrozenPipelineSchemas();
    PipelineSchema getDevicePipelineSchema(SerializationType type = DEFAULT_SERIALIZATION_TYPE,
                                           bool includePipelineDebugging = true,
                                           std::optional<std::string> deviceId = std::nullopt) const;
    void serialize(PipelineSchema& schema,
                   Assets& assets,
                   std::vector<std::uint8_t>& assetStorage,
                   SerializationType type = DEFAULT_SERIALIZATION_TYPE,
                   std::optional<std::string> deviceId = std::nullopt) const;
    nlohmann::json serializeToJson(bool includeAssets) const;
    void setupPipelineDebuggingPre();
    void setupPipelineDebuggingPost(std::unordered_map<Node::Output*, node::internal::XLinkOutBridge>& bridgesOut,
                                    std::unordered_map<Node::Input*, node::internal::XLinkInBridge>& bridgesIn);
    PipelineStateApi getPipelineState();

    std::shared_ptr<Device> resolvePipelineDevice(const std::shared_ptr<Device>& device) const;
    bool isHostOnly() const;
    std::vector<std::shared_ptr<Device>> getAllAssignedDevices() const;
    std::shared_ptr<Device> registerDevice(std::shared_ptr<Device> device);
    void promoteToMaster(const std::shared_ptr<Device>& device);
    std::vector<std::shared_ptr<Device>> getDevices() const;
    GlobalProperties getGlobalProperties() const;
    void setGlobalProperties(const GlobalProperties& globalProperties);
    void enableDistortionRefinement(bool enable);
    void validateDistortionRefinement() const;
    void setDefaultDeviceProperties(const DeviceProperties& deviceProperties);
    void setDefaultDevicePropertiesRef(DeviceProperties* deviceProperties);
    std::optional<DeviceProperties> getDefaultDeviceProperties() const;
    Device::Config getDeviceConfig() const;
    Device::Config getDeviceConfig(const std::shared_ptr<Device>& device) const;
    void setCameraTuningBlobPath(const fs::path& path);
    void setCameraTuningBlobPath(CameraBoardSocket socket, const fs::path& path);
    void setCameraTuningBlobPath(const std::shared_ptr<Device>& device, const fs::path& path);
    void setCameraTuningBlobPath(const std::shared_ptr<Device>& device, CameraBoardSocket socket, const fs::path& path);
    void setXLinkChunkSize(int sizeBytes);
    void setXLinkChunkSize(const std::shared_ptr<Device>& device, int sizeBytes);
    void setSippBufferSize(int sizeBytes);
    void setSippBufferSize(const std::shared_ptr<Device>& device, int sizeBytes);
    void setSippDmaBufferSize(int sizeBytes);
    void setSippDmaBufferSize(const std::shared_ptr<Device>& device, int sizeBytes);
    void setBoardConfig(BoardConfig board);
    void setBoardConfig(const std::shared_ptr<Device>& device, const BoardConfig& boardCfg);
    BoardConfig getBoardConfig() const;
    BoardConfig getBoardConfig(const std::shared_ptr<Device>& device) const;
    void setAutoCalibrationMode(PipelineAutoCalibrationMode mode);
    PipelineAutoCalibrationMode getAutoCalibrationMode() const;
    void setAutoCalibrationWorldConstraints(const WorldConstraints& constraints);
    void clearAutoCalibrationWorldConstraints();
    std::optional<WorldConstraints> getAutoCalibrationWorldConstraints() const;
    void setCalibrationData(const CalibrationHandler& calibrationDataHandler);
    void setCalibrationData(const std::shared_ptr<Device>& device, const CalibrationHandler& calibrationDataHandler);
    bool isCalibrationDataAvailable() const;
    bool isCalibrationDataAvailable(const std::shared_ptr<Device>& device) const;
    CalibrationHandler getCalibrationData() const;
    CalibrationHandler getCalibrationData(const std::shared_ptr<Device>& device) const;
    void setEepromData(std::optional<EepromData> eepromData);
    void setEepromData(const std::shared_ptr<Device>& device, const std::optional<EepromData>& eepromData);
    std::optional<EepromData> getEepromData() const;
    std::optional<EepromData> getEepromData(const std::shared_ptr<Device>& device) const;
    uint32_t getEepromId() const;
    uint32_t getEepromId(const std::shared_ptr<Device>& device) const;
    void setDeviceProperties(const std::shared_ptr<Device>& device, const DeviceProperties& deviceProperties);
    DeviceProperties getDeviceProperties(const std::shared_ptr<Device>& device) const;
    void setMultiDeviceCalibration(std::vector<MultiDeviceExtrinsics> graph);
    std::optional<std::vector<MultiDeviceExtrinsics>> getMultiDeviceCalibration() const;
    void clearMultiDeviceCalibration();
    void applyMultiDeviceCalibration(std::optional<std::vector<MultiDeviceExtrinsics>> graph);
    void resetConnections(DeviceBase* device = nullptr);
    void disconnectXLinkHosts(DeviceBase* device = nullptr);
    void onDeviceStateChanged(DeviceBase* device, DeviceState state);
    DeviceState getDeviceState(const std::shared_ptr<Device>& device) const;
    void setDeviceStateCallback(std::function<void(std::shared_ptr<Device>, DeviceState)> callback);

    bool isActive() const;
    bool isRunning() const;
    void start();
    void wait();
    void stop();
    void requestStop();
    void executeStop();
    void runAsyncStop();
    void runDeviceMonitor(std::vector<std::shared_ptr<Device>> replayDevices, std::vector<std::shared_ptr<Device>> recordDevices);
    void joinCoordinator();
    void shutdown();
    void run();
    void joinHostNodesBeforeDeviceClose();
    bool onHostNodeThread() const;
    void flushInputQueues();
    void addTask(std::function<void()>&& task);
    void processTasks(bool waitForTasks = false, double timeoutSeconds = -1.0);

    void enableHolisticRecord(const RecordConfig& config);
    void enableHolisticReplay(const std::string& pathToRecording, std::optional<HolisticReplayOnEnd> onEnd);
    bool isHolisticRecordEnabled() const;
    bool isHolisticReplayEnabled() const;
    void setupHolisticRecordAndReplay();
    bool packHolisticRecording();
    void finishHolisticRecordAndReplay();
    void transferRecordings(Device* onlyDevice = nullptr);
    bool deviceRecordingsTransferred(const Device* device);
    void mirrorDeviceReplayRunning(bool active);
    void releaseDeviceReplayNodes();
    void releaseHostReplayNodes();
    void mockDefaultDeviceCameraFeatures(const std::filesystem::path& replayPath);

    std::vector<uint8_t> loadResource(const fs::path& uri);
    std::vector<uint8_t> loadResourceCwd(const fs::path& uri, const fs::path& cwd, bool moveAsset = false);

    Node::Id latestId = 0;
    AssetManager assetManager;
    std::optional<OpenVINO::Version> forceRequiredOpenVINOVersion;
    GlobalProperties globalProperties;
    std::vector<std::shared_ptr<Node>> nodes;
    std::vector<std::pair<int64_t, int64_t>> xlinkBridges;
    std::unordered_map<Node::Id, std::shared_ptr<Device>> bridgeHostDevices;
    std::unordered_map<const Node::Input*, std::vector<std::shared_ptr<Device>>> inputSourceDevices;
    std::vector<std::shared_ptr<MessageQueue>> outputQueues;
    bool buildingOnHost = true;
    AtomicBool isBuild{false};
    mutable std::mutex serializeMtx;
    mutable std::mutex frozenSchemasMtx;
    std::map<std::pair<SerializationType, bool>, PipelineSchema> frozenSchemas;

    BoardConfig board;
    std::unordered_map<const Device*, BoardConfig> deviceBoardConfigs;
    PipelineAutoCalibrationMode autoCalibrationMode = PipelineAutoCalibrationMode::ON_START;
    bool autoCalibrationModeSetByApi = false;
    std::optional<WorldConstraints> autoCalibrationWorldConstraints;
    mutable std::mutex calibMtx;
    mutable std::mutex multiDeviceCalibMtx;
    std::shared_ptr<Device> defaultDevice;
    std::optional<DeviceProperties> hostProperties;
    DeviceProperties* defaultDeviceProperties = nullptr;
    std::vector<std::shared_ptr<Device>> devices;
    mutable std::mutex deviceStateMtx;
    std::unordered_map<const DeviceBase*, DeviceState> deviceStates;
    std::function<void(std::shared_ptr<Device>, DeviceState)> deviceStateCallback;
    std::unordered_set<const Device*> fatalDevices;
    AtomicBool stopOnDeviceLoss{false};

    mutable std::mutex lifecycleMtx;
    std::condition_variable lifecycleCv;
    LifecycleState lifecycleState = LifecycleState::IDLE;
    CoordinatorMode coordinatorMode = CoordinatorMode::NONE;
    bool stopRequestedDuringStart = false;
    std::thread coordinatorThread;
    LockingQueue<std::function<void()>> tasks;

    RecordConfig recordConfig;
    std::optional<HolisticReplayOnEnd> holisticReplayOnEnd;
    bool enableHolisticRecordReplay = false;
    std::unordered_map<std::string, std::filesystem::path> recordReplayFilenames;
    std::filesystem::path replayScratch;
    bool recordTransferFailed = false;
    bool holisticRecordPacked = false;
    bool packRecordingOnWait = false;
    std::string defaultDeviceId;
    std::mutex recordTransferMtx;
    std::unordered_map<const Device*, std::unordered_map<std::string, RecordPull>> pulledRecordings;

    bool enablePipelineDebugging = false;
    std::shared_ptr<MessageQueue> pipelineStateOut;
    std::shared_ptr<InputQueue> pipelineStateRequest;
    std::shared_ptr<MessageQueue> pipelineStateTraceOut;
    std::shared_ptr<InputQueue> pipelineStateTraceRequest;
    std::string telemetryPipelineId{createTelemetryPipelineId()};
    std::optional<std::chrono::steady_clock::time_point> telemetryPipelineStartedAt;
};

}  // namespace dai
