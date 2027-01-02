#include <algorithm>
#include <chrono>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include "common/ExternalFrameSyncRoles.hpp"
#include "depthai/pipeline/node/IMU.hpp"
#include "depthai/pipeline/node/host/Record.hpp"
#include "pipeline/PipelineImpl.hpp"
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "depthai/pipeline/node/host/Replay.hpp"
#endif
#include "depthai/pipeline/node/internal/XLinkInHost.hpp"
#include "depthai/pipeline/node/internal/XLinkOutHost.hpp"
#include "pipeline/AsyncStopScope.hpp"
#include "pipeline/MessageQueueAccess.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/Environment.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"
#include "utility/Telemetry.hpp"
#include "utility/Uuid.hpp"
#include "utility/depthai_nodes_names.hpp"

namespace dai {

namespace {

constexpr auto INPUT_QUEUE_FLUSH_TIMEOUT = std::chrono::seconds(1);

PipelineSchema anonymizeCustomNodesForTelemetry(PipelineSchema schema) {
    for(auto& node : schema.nodes) {
        const auto isDepthaiNodesNode =
            std::find(utility::depthaiNodesNames.begin(), utility::depthaiNodesNames.end(), node.second.name) != utility::depthaiNodesNames.end();
        if(!node.second.builtInNode && !isDepthaiNodesNode) {
            node.second.name = "CUSTOM";
        }
    }
    return schema;
}

bool redactTelemetryNodeProperties(const std::string& nodeName) {
    return nodeName == "CUSTOM" || nodeName == "DetectionParser" || nodeName == "SegmentationParser";
}

nlohmann::json makeTelemetrySchemaJson(PipelineSchema schema) {
    auto telemetrySchema = nlohmann::json(anonymizeCustomNodesForTelemetry(std::move(schema)));
    for(auto& node : telemetrySchema["nodes"]) {
        auto& nodeInfo = node.at(1);
        const auto nodeName = nodeInfo.value("name", std::string{});
        if(redactTelemetryNodeProperties(nodeName)) {
            nodeInfo["properties"] = "REDACTED";
        }
    }
    return telemetrySchema;
}

nlohmann::json makeTelemetryNodePropertiesJson(const nlohmann::json& properties) {
    if(properties.is_string() && properties.get<std::string>() == "REDACTED") {
        return nlohmann::json{{"redacted", true}};
    }
    if(properties.is_object()) {
        return properties;
    }
    if(!properties.is_array() || properties.empty()) {
        return nlohmann::json::object();
    }

    try {
        const auto propertyBytes = properties.get<std::vector<std::uint8_t>>();
        if(propertyBytes.empty()) {
            return nlohmann::json::object();
        }
        auto parsedProperties = nlohmann::json::parse(propertyBytes.begin(), propertyBytes.end());
        if(parsedProperties.is_object()) {
            return parsedProperties;
        }
    } catch(const std::exception& ex) {
        logger::debug("Failed to parse node telemetry properties as JSON: {}", ex.what());
    }
    return nlohmann::json::object();
}

void emitTelemetryNodeCreatedEvents(const PipelineImpl& pipeline, const nlohmann::json& telemetrySchema) {
    for(const auto& node : telemetrySchema.at("nodes")) {
        const auto& nodeInfo = node.at(1);
        dai::utility::Telemetry::getInstance().event(pipeline,
                                                     "depthai_node_created",
                                                     nlohmann::json{
                                                         {"name", nodeInfo.value("name", std::string{})},
                                                         {"properties", makeTelemetryNodePropertiesJson(nodeInfo.value("properties", nlohmann::json{}))},
                                                     });
    }
}

}  // namespace

std::string PipelineImpl::createTelemetryPipelineId() {
    return utility::generateUuidV7();
}

bool PipelineImpl::isActive() const {
    std::lock_guard<std::mutex> lock(lifecycleMtx);
    return (lifecycleState == LifecycleState::RUNNING || lifecycleState == LifecycleState::STARTING_HOST) && !stopRequestedDuringStart;
}

bool PipelineImpl::isRunning() const {
    LifecycleState currentState;
    {
        std::lock_guard<std::mutex> lock(lifecycleMtx);
        currentState = lifecycleState;
    }
    if(currentState == LifecycleState::RUNNING || currentState == LifecycleState::STARTING_HOST) {
        return true;
    }
    if(currentState == LifecycleState::STOPPING) {
        return !onHostNodeThread();
    }
    return false;
}

void PipelineImpl::start() {
    const AsyncStopScope asyncStop;
    {
        std::unique_lock<std::mutex> lock(lifecycleMtx);
        lifecycleCv.wait(lock, [this]() {
            return lifecycleState != LifecycleState::STARTING_DEVICES && lifecycleState != LifecycleState::STARTING_HOST
                   && lifecycleState != LifecycleState::STOPPING;
        });
        DAI_CHECK_V(lifecycleState == LifecycleState::IDLE, "Pipeline is already running");
        lifecycleState = LifecycleState::STARTING_DEVICES;
        coordinatorMode = CoordinatorMode::NONE;
        stopRequestedDuringStart = false;
    }

    struct StartGuard {
        PipelineImpl& self;
        bool active = true;
        ~StartGuard() {
            if(!active) return;
            bool startedHost = false;
            {
                std::lock_guard<std::mutex> lock(self.lifecycleMtx);
                startedHost = (self.lifecycleState == LifecycleState::STARTING_HOST);
            }
            if(!startedHost) {
                self.clearFrozenPipelineSchemas();
            }
            std::lock_guard<std::mutex> lock(self.lifecycleMtx);
            if(self.lifecycleState == LifecycleState::STARTING_DEVICES) {
                self.lifecycleState = LifecycleState::IDLE;
            } else if(self.lifecycleState == LifecycleState::STARTING_HOST) {
                self.lifecycleState = LifecycleState::RUNNING;
            }
            self.stopRequestedDuringStart = false;
            self.lifecycleCv.notify_all();
        }
    } startGuard{*this};

    joinCoordinator();
    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) node->wait();
    }
    if(tasks.isDestroyed()) {
        tasks = LockingQueue<std::function<void()>>();
    }
    {
        std::lock_guard<std::mutex> transferLock(recordTransferMtx);
        pulledRecordings.clear();
        holisticRecordPacked = false;
        recordTransferFailed = false;
    }

    for(const auto& node : getAllNodes()) {
        if(auto* threaded = dynamic_cast<ThreadedNode*>(node.get())) threaded->pimpl->useProcessLogPool();
    }

    build();
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    validateDistortionRefinement();
#endif

    for(const auto& node : getAllNodes()) {
        node->postBuildStage();
    }

    freezePipelineSchemas();

    if(Logging::getInstance().logger.should_log(spdlog::level::debug)) {
        Logging::getInstance().logger.debug("Full schema dump: {}", nlohmann::json(getPipelineSchema(SerializationType::JSON, false)).dump());
    }

    const auto assignedDevices = getAllAssignedDevices();
    std::vector<std::shared_ptr<Device>> pipelineDevices = getDevices();
    for(const auto& device : assignedDevices) {
        if(std::find(pipelineDevices.begin(), pipelineDevices.end(), device) == pipelineDevices.end()) {
            pipelineDevices.push_back(device);
        }
    }
    {
        const auto weak = std::weak_ptr<PipelineImpl>(shared_from_this());
        for(const auto& device : pipelineDevices) {
            device->pipelinePtr = weak;
            auto imuNode = nlohmann::json::object();
            for(const auto& node : getAllNodes()) {
                const auto imu = std::dynamic_pointer_cast<node::IMU>(node);
                if(imu && imu->getDevice() == device) {
                    std::vector<int> sensorIds;
                    for(const auto& sensor : imu->properties.imuSensors) {
                        sensorIds.push_back(static_cast<int>(sensor.sensorId));
                    }
                    imuNode = {
                        {"node_id", imu->id}, {"enable_firmware_update", imu->properties.enableFirmwareUpdate.value_or(false)}, {"sensor_ids", sensorIds}};
                }
            }
            device->setActiveTelemetryPipeline(telemetryPipelineId, std::move(imuNode));
        }
    }

    if(!isHostOnly()) {
        std::vector<std::shared_ptr<dai::Device>> masterDevices;
        std::vector<std::shared_ptr<dai::Device>> slaveDevices;

        for(auto d : assignedDevices) {
            auto role = dai::ExternalFrameSyncRole::AUTO_DETECT;

            if(d->getPlatform() != dai::Platform::RVC4) {
                role = dai::ExternalFrameSyncRole::MASTER;
            } else {
                role = d->getExternalFrameSyncRole();
            }

            if(role == dai::ExternalFrameSyncRole::MASTER || role == dai::ExternalFrameSyncRole::ISOLATED) {
                masterDevices.push_back(d);
            } else if(role == dai::ExternalFrameSyncRole::SLAVE) {
                slaveDevices.push_back(d);
            } else if(role == dai::ExternalFrameSyncRole::AUTO_DETECT) {
                masterDevices.push_back(d);
            } else {
                throw std::runtime_error("Unknown external frame sync role");
            }
        }

        DAI_CHECK_V(!assignedDevices.empty(), "No devices are assigned to device nodes");
        DAI_CHECK_V(slaveDevices.size() + masterDevices.size() == assignedDevices.size(),
                    "Number of devices assigned to device nodes does not match the number of master and slave devices");
        std::vector<uint8_t> masterStarted(masterDevices.size(), 0);
        std::vector<uint8_t> slaveStarted(slaveDevices.size(), 0);

        auto startDevices = [this](const std::vector<std::shared_ptr<dai::Device>>& targetDevices, std::vector<uint8_t>& started) {
            std::vector<std::thread> startThreads;
            std::vector<std::exception_ptr> startErrors(targetDevices.size());
            startThreads.reserve(targetDevices.size());
            try {
                for(std::size_t i = 0; i < targetDevices.size(); i++) {
                    startThreads.emplace_back([this, &targetDevices, &startErrors, &started, i]() {
                        try {
                            targetDevices[i]->startPipeline(Pipeline(shared_from_this()));
                            if(targetDevices[i]->isClosing) {
                                throw std::runtime_error("Device " + targetDevices[i]->getDeviceInfo().getDeviceId() + " was closed during the pipeline start");
                            }
                            started[i] = true;
                        } catch(...) {
                            startErrors[i] = std::current_exception();
                        }
                    });
                }
            } catch(...) {
                for(auto& thread : startThreads) {
                    thread.join();
                }
                throw;
            }
            for(auto& thread : startThreads) {
                thread.join();
            }
            for(const auto& error : startErrors) {
                if(error) {
                    std::rethrow_exception(error);
                }
            }
        };

        try {
            startDevices(masterDevices, masterStarted);
            startDevices(slaveDevices, slaveStarted);
        } catch(...) {
            auto closeStartedDevices = [](const std::vector<std::shared_ptr<dai::Device>>& targetDevices, const std::vector<uint8_t>& started) {
                for(std::size_t i = 0; i < targetDevices.size(); i++) {
                    if(!started[i]) continue;
                    try {
                        targetDevices[i]->close();
                    } catch(const std::exception& ex) {
                        Logging::getInstance().logger.error(
                            "Failed to close device {} during startup rollback: {}", targetDevices[i]->getDeviceInfo().getDeviceId(), ex.what());
                    } catch(...) {
                        Logging::getInstance().logger.error("Failed to close device {} during startup rollback: unknown exception",
                                                            targetDevices[i]->getDeviceInfo().getDeviceId());
                    }
                }
            };
            closeStartedDevices(slaveDevices, slaveStarted);
            closeStartedDevices(masterDevices, masterStarted);
            throw;
        }
    }

    std::vector<std::shared_ptr<Device>> failedDuringStart;
    {
        std::lock_guard<std::mutex> stateLock(deviceStateMtx);
        for(const auto& device : pipelineDevices) {
            auto it = deviceStates.find(device.get());
            if(it == deviceStates.end()) {
                deviceStates[device.get()] = DeviceState::RUNNING;
            } else if(it->second == DeviceState::FAILED) {
                failedDuringStart.push_back(device);
            }
        }
        {
            std::lock_guard<std::mutex> lifecycleLock(lifecycleMtx);
            lifecycleState = LifecycleState::STARTING_HOST;
        }
        lifecycleCv.notify_all();
    }

    for(const auto& device : failedDuringStart) {
        onDeviceStateChanged(device.get(), DeviceState::FAILED);
    }

    mirrorDeviceReplayRunning(true);

    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) {
            node->start();
        }
    }

    telemetryPipelineStartedAt = std::chrono::steady_clock::now();

    const auto telemetrySchema = makeTelemetrySchemaJson(getPipelineSchema(SerializationType::JSON, false));
    emitTelemetryNodeCreatedEvents(*this, telemetrySchema);
    dai::utility::Telemetry::getInstance().event(*this,
                                                 "depthai_pipeline_start",
                                                 nlohmann::json{
                                                     {"host_only", isHostOnly()},
                                                     {"pipeline_schema", telemetrySchema},
                                                 });

    if(buildingOnHost && utility::getEnvAs<bool>("DEPTHAI_PIPELINE_DEBUGGING", false)) {
        if(pipelineStateTraceOut && !pipelineStateTraceOut->isClosed()) {
            PipelineEventAggregationConfig cfg;
            cfg.repeatIntervalSeconds = 1;
            cfg.setTimestamp(std::chrono::steady_clock::now());
            pipelineStateTraceRequest->send(std::make_shared<PipelineEventAggregationConfig>(cfg));

            pipelineStateTraceOut->addCallback([](const std::shared_ptr<ADatatype>& data) {
                if(data) {
                    auto state = std::dynamic_pointer_cast<const PipelineState>(data);
                    if(state) Logging::getInstance().logger.trace("Pipeline state update: {}", state->toJson().dump());
                }
            });
        }
    }

    std::vector<std::shared_ptr<Device>> replayDevices;
    std::vector<std::shared_ptr<Device>> recordDevices;
    const bool monitorDevices = buildingOnHost && !getAllAssignedDevices().empty();
    if(monitorDevices) {
        auto addDevice = [](std::vector<std::shared_ptr<Device>>& target, std::shared_ptr<Device> device) {
            if(device && std::find(target.begin(), target.end(), device) == target.end()) target.push_back(std::move(device));
        };
        for(const auto& node : getAllNodes()) {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
            if(!node->runOnHost()
               && (std::dynamic_pointer_cast<node::ReplayVideo>(node) != nullptr || std::dynamic_pointer_cast<node::ReplayMetadataOnly>(node) != nullptr)) {
                addDevice(replayDevices, getAssignedDevice(node));
            }
#endif
#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT) || defined(DEPTHAI_CORE_RECORD_SUPPORT)
            if(std::dynamic_pointer_cast<node::RecordVideo>(node) != nullptr) addDevice(recordDevices, getAssignedDevice(node));
#endif
        }
    }

    {
        std::lock_guard<std::mutex> lock(lifecycleMtx);
        if(stopRequestedDuringStart) {
            stopRequestedDuringStart = false;
            lifecycleState = LifecycleState::STOPPING;
            coordinatorMode = CoordinatorMode::STOPPING;
            coordinatorThread = std::thread([self = shared_from_this()]() { self->runAsyncStop(); });
        } else {
            lifecycleState = LifecycleState::RUNNING;
            if(monitorDevices) {
                coordinatorMode = CoordinatorMode::MONITORING;
                coordinatorThread =
                    std::thread([self = shared_from_this(), replayDevices = std::move(replayDevices), recordDevices = std::move(recordDevices)]() mutable {
                        self->runDeviceMonitor(std::move(replayDevices), std::move(recordDevices));
                    });
            }
        }
        startGuard.active = false;
        lifecycleCv.notify_all();
    }
}

void PipelineImpl::runDeviceMonitor(std::vector<std::shared_ptr<Device>> replayDevices, std::vector<std::shared_ptr<Device>> recordDevices) {
    bool shouldRunStop = false;
    {
        auto pipelineStopped = [this](const std::shared_ptr<Device>& device, const char* purpose) {
            if(!isActive()) return false;
            if(!device || device->isClosed() || device->getDeviceState() != DeviceState::RUNNING) return false;
            try {
                if(device->isPipelineRunning()) return false;
            } catch(const std::exception& ex) {
                Logging::getInstance().logger.debug("Could not query {} pipeline state: {}", purpose, ex.what());
                return false;
            }
            return !device->isClosed() && device->getDeviceState() == DeviceState::RUNNING && isActive();
        };

        std::unordered_set<const Device*> recordTransferStarted;
        constexpr int OTHER_DEVICE_CHECK_PERIOD = 10;
        for(int iteration = 0;; ++iteration) {
            {
                std::unique_lock<std::mutex> lock(lifecycleMtx);
                if(iteration > 0) {
                    lifecycleCv.wait_for(lock, std::chrono::milliseconds(100), [this]() { return lifecycleState != LifecycleState::RUNNING; });
                }
                if(lifecycleState != LifecycleState::RUNNING) {
                    shouldRunStop = (coordinatorMode == CoordinatorMode::STOPPING);
                    if(!shouldRunStop) {
                        coordinatorMode = CoordinatorMode::NONE;
                    }
                    break;
                }
            }

            for(const auto& device : recordDevices) {
                if(!isActive()) break;
                if(recordTransferStarted.count(device.get()) != 0 || !pipelineStopped(device, "record")) continue;
                try {
                    transferRecordings(device.get());
                } catch(const std::exception& ex) {
                    Logging::getInstance().logger.error("Failed to download recordings after device pipeline stop: {}", ex.what());
                }
                if(deviceRecordingsTransferred(device.get())) recordTransferStarted.insert(device.get());
            }

            bool deviceTriggerStop = false;
            for(const auto& device : replayDevices) {
                if(!isActive()) break;
                if(pipelineStopped(device, "replay")) {
                    deviceTriggerStop = true;
                    break;
                }
            }
            if(!deviceTriggerStop && iteration % OTHER_DEVICE_CHECK_PERIOD == 0) {
                for(const auto& device : getAllAssignedDevices()) {
                    if(!isActive()) break;
                    if(std::find(replayDevices.begin(), replayDevices.end(), device) != replayDevices.end()
                       || std::find(recordDevices.begin(), recordDevices.end(), device) != recordDevices.end()) {
                        continue;
                    }
                    if(pipelineStopped(device, "device")) {
                        Logging::getInstance().logger.error("The pipeline on device {} stopped, see the device log for the reason. Stopping the pipeline.",
                                                            device->getDeviceId());
                        deviceTriggerStop = true;
                        break;
                    }
                }
            }

            if(deviceTriggerStop) {
                std::lock_guard<std::mutex> lock(lifecycleMtx);
                if(lifecycleState == LifecycleState::RUNNING) {
                    lifecycleState = LifecycleState::STOPPING;
                    coordinatorMode = CoordinatorMode::STOPPING;
                    shouldRunStop = true;
                    lifecycleCv.notify_all();
                } else {
                    shouldRunStop = (coordinatorMode == CoordinatorMode::STOPPING);
                    if(!shouldRunStop) {
                        coordinatorMode = CoordinatorMode::NONE;
                    }
                }
                break;
            }
        }
    }

    if(shouldRunStop) {
        runAsyncStop();
    }
}

void PipelineImpl::joinCoordinator() {
    std::thread thread;
    {
        std::lock_guard<std::mutex> lock(lifecycleMtx);
        if(!coordinatorThread.joinable()) {
            return;
        }
        if(coordinatorThread.get_id() == std::this_thread::get_id()) {
            coordinatorThread.detach();
            return;
        }
        thread = std::move(coordinatorThread);
    }
    thread.join();
}

void PipelineImpl::wait() {
    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) {
            node->wait();
        }
    }
    joinCoordinator();
    {
        std::unique_lock<std::mutex> lock(lifecycleMtx);
        lifecycleCv.wait(lock, [this]() { return lifecycleState != LifecycleState::STOPPING; });
    }
    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) {
            node->wait();
        }
    }
    if(packRecordingOnWait) {
        packHolisticRecording();
        packRecordingOnWait = false;
    }
}

void PipelineImpl::requestStop() {
    std::lock_guard<std::mutex> lock(lifecycleMtx);
    if(lifecycleState == LifecycleState::STARTING_DEVICES || lifecycleState == LifecycleState::STARTING_HOST) {
        stopRequestedDuringStart = true;
        lifecycleCv.notify_all();
        return;
    }
    if(lifecycleState != LifecycleState::RUNNING) {
        return;
    }
    lifecycleState = LifecycleState::STOPPING;
    const bool alreadyMonitoring = (coordinatorMode == CoordinatorMode::MONITORING);
    coordinatorMode = CoordinatorMode::STOPPING;
    if(!alreadyMonitoring) {
        coordinatorThread = std::thread([self = shared_from_this()]() { self->runAsyncStop(); });
    }
    lifecycleCv.notify_all();
}

void PipelineImpl::runAsyncStop() {
    try {
        executeStop();
    } catch(const std::exception& ex) {
        Logging::getInstance().logger.error("Failed to stop pipeline: {}", ex.what());
    }
    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) node->wait();
    }
}

void PipelineImpl::joinHostNodesBeforeDeviceClose() {
    for(const auto& node : getAllNodes()) {
        if(!node->runOnHost()) continue;
        if(!buildingOnHost) {
#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT) || defined(DEPTHAI_CORE_RECORD_SUPPORT) || defined(DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
            if(!std::dynamic_pointer_cast<node::RecordVideo>(node)) continue;
#else
            continue;
#endif
        } else if(std::dynamic_pointer_cast<node::internal::XLinkInHost>(node) || std::dynamic_pointer_cast<node::internal::XLinkOutHost>(node)) {
            continue;
        }
        Logging::getInstance().logger.debug("Pipeline stop: waiting for node {} (id {})", node->getName(), node->id);
        node->wait();
    }
}

bool PipelineImpl::onHostNodeThread() const {
    const ThreadedNode* current = ThreadedNode::Impl::current();
    if(current == nullptr) return false;
    for(const auto& node : getAllNodes()) {
        if(node.get() == current) return true;
    }
    return false;
}

void PipelineImpl::flushInputQueues() {
    std::vector<std::shared_ptr<InputQueue::InputQueueNode>> feeders;
    for(const auto& node : getAllNodes()) {
        if(auto feeder = std::dynamic_pointer_cast<InputQueue::InputQueueNode>(node)) feeders.push_back(std::move(feeder));
    }
    for(const auto& feeder : feeders) feeder->stop();
    const auto deadline = std::chrono::steady_clock::now() + INPUT_QUEUE_FLUSH_TIMEOUT;
    size_t dropped = 0;
    for(const auto& feeder : feeders) {
        while(!feeder->finished && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if(!feeder->finished) {
            dropped += 1 + feeder->input.getSize();
            continue;
        }
        feeder->wait();
        while(auto message = MessageQueueAccess::popQueued(feeder->input)) {
            bool delivered = true;
            for(auto* target : feeder->output.connectedInputs) {
                const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
                try {
                    delivered &= target->send(message, std::max(left, std::chrono::milliseconds(0)));
                } catch(const MessageQueue::QueueException&) {
                    delivered = false;
                }
            }
            if(!delivered) {
                dropped += 1 + feeder->input.getSize();
                break;
            }
        }
    }
    if(dropped > 0) {
        Logging::getInstance().logger.warn("Pipeline stop dropped {} message(s) sent through an input queue: the linked node did not take them in time",
                                           dropped);
    }
}

void PipelineImpl::stop() {
    if(ThreadedNode::Impl::current() != nullptr || AsyncStopScope::active()) {
        requestStop();
        return;
    }

    {
        std::unique_lock<std::mutex> lock(lifecycleMtx);
        lifecycleCv.wait(lock, [this]() { return lifecycleState != LifecycleState::STARTING_DEVICES && lifecycleState != LifecycleState::STARTING_HOST; });
        if(lifecycleState == LifecycleState::IDLE) {
            return;
        }
        if(lifecycleState == LifecycleState::STOPPING) {
            lifecycleCv.wait(lock, [this]() { return lifecycleState == LifecycleState::IDLE; });
            return;
        }
        lifecycleState = LifecycleState::STOPPING;
        lifecycleCv.notify_all();
    }

    executeStop();
}

void PipelineImpl::executeStop() {
    const AsyncStopScope asyncStop;
    struct FinishStop {
        PipelineImpl& self;
        ~FinishStop() {
            self.clearFrozenPipelineSchemas();
            std::lock_guard<std::mutex> lock(self.lifecycleMtx);
            self.lifecycleState = LifecycleState::IDLE;
            self.coordinatorMode = CoordinatorMode::NONE;
            self.stopRequestedDuringStart = false;
            self.lifecycleCv.notify_all();
        }
    } finishStop{*this};

    if(telemetryPipelineStartedAt.has_value()) {
        const auto durationMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - *telemetryPipelineStartedAt).count();
        nlohmann::json properties{
            {"host_only", isHostOnly()},
            {"pipeline_id", telemetryPipelineId},
            {"duration_ms", durationMs},
        };
        try {
            if(defaultDevice) {
                properties["device_id"] = defaultDevice->getTemporaryTelemetryDeviceId();
            }
            dai::utility::Telemetry::getInstance().event("depthai_pipeline_stop", std::move(properties));
        } catch(const std::exception& ex) {
            Logging::getInstance().logger.debug("Failed to emit pipeline stop telemetry: {}", ex.what());
        }
        telemetryPipelineStartedAt.reset();
    }

    transferRecordings();

    releaseDeviceReplayNodes();

    disconnectXLinkHosts();

    mirrorDeviceReplayRunning(false);

    flushInputQueues();

    for(const auto& node : getAllNodes()) {
        if(node->runOnHost()) {
            try {
                node->stop();
            } catch(const std::exception& ex) {
                Logging::getInstance().logger.error("Failed to stop node {} (id {}): {}", node->getName(), node->id, ex.what());
            } catch(...) {
                Logging::getInstance().logger.error("Failed to stop node {} (id {}): unknown exception", node->getName(), node->id);
            }
        }
    }

    for(auto& queue : outputQueues) {
        queue->close();
    }

    joinHostNodesBeforeDeviceClose();

    releaseHostReplayNodes();

    tasks.destruct();

    auto devicesToClose = getDevices();
    for(const auto& device : getAllAssignedDevices()) {
        if(std::find(devicesToClose.begin(), devicesToClose.end(), device) == devicesToClose.end()) {
            devicesToClose.push_back(device);
        }
    }
    std::vector<std::thread> closeThreads;
    closeThreads.reserve(devicesToClose.size());
    for(const auto& device : devicesToClose) {
        closeThreads.emplace_back([device]() noexcept {
            try {
                device->close();
            } catch(const std::exception& ex) {
                Logging::getInstance().logger.error("Failed to close device {}: {}", device->getDeviceInfo().getDeviceId(), ex.what());
            } catch(...) {
                Logging::getInstance().logger.error("Failed to close device {}: unknown exception", device->getDeviceInfo().getDeviceId());
            }
        });
    }
    for(auto& thread : closeThreads) {
        thread.join();
    }

    if(recordConfig.state == RecordConfig::RecordReplayState::RECORD) packRecordingOnWait = true;
}

void PipelineImpl::shutdown() {
    if(onHostNodeThread() || AsyncStopScope::active()) {
        requestStop();
        return;
    }
    stop();
    wait();
}

PipelineImpl::~PipelineImpl() {
    stop();
    wait();
    finishHolisticRecordAndReplay();
}

void PipelineImpl::run() {
    start();
    while(isActive()) {
        processTasks(true);
    }
    wait();
}

void PipelineImpl::addTask(std::function<void()>&& task) {
    tasks.push(std::move(task));
}

void PipelineImpl::processTasks(bool waitForTasks, double timeoutSeconds) {
    const bool timeoutSet = timeoutSeconds >= 0.0;
    if(waitForTasks) {
        std::function<void()> task;
        bool success;
        if(timeoutSet) {
            success = tasks.tryWaitAndPop(task, std::chrono::duration<double>(timeoutSeconds));
        } else {
            success = tasks.waitAndPop(task);
        }
        if(!success) {
            return;
        }
        task();
    }
    while(!tasks.empty()) {
        std::function<void()> task;
        const bool success = tasks.tryPop(task);
        if(!success) {
            break;
        }
        task();
    }
}

}  // namespace dai
