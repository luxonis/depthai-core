#include "depthai/pipeline/node/Sync.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/ColorCamera.hpp"
#include "depthai/pipeline/node/MonoCamera.hpp"
#include "depthai/pipeline/node/ToF.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

namespace dai {
namespace node {

void Sync::setSyncThreshold(std::chrono::nanoseconds syncThreshold) {
    properties.syncThresholdNs = syncThreshold.count();
    syncThresholdSet = true;
}

void Sync::setSyncAttempts(int syncAttempts) {
    properties.syncAttempts = syncAttempts;
}

void Sync::setProcessor(ProcessorType proc) {
    properties.processor = proc;
}

ProcessorType Sync::getProcessor() const {
    return properties.processor;
}

void Sync::setTimestampSource(TimestampSource source) {
    properties.timestampSource = source;
}

Sync::TimestampSource Sync::getTimestampSource() const {
    return properties.timestampSource;
}

std::chrono::nanoseconds Sync::getSyncThreshold() const {
    return std::chrono::nanoseconds(properties.syncThresholdNs);
}

int Sync::getSyncAttempts() const {
    return properties.syncAttempts;
}

void Sync::buildStage1() {
    std::unordered_set<const Device*> sources;  // Per-device monotonic DEVICE timestamps are not comparable across devices
    for(const auto& input : inputs) {
        auto device = input.second.getSourceDevice();
        if(device != nullptr) {
            sources.insert(device.get());
        }
    }
    if(sources.size() > 1) {
        if(properties.timestampSource == TimestampSource::DEVICE) {
            throw std::runtime_error("Sync: TimestampSource::DEVICE cannot synchronize inputs from more than one device - use HOST or SYSTEM");
        }
        if(!runOnHost() && properties.timestampSource == TimestampSource::DEFAULT) {
            throw std::runtime_error(
                "Sync: inputs from more than one device with the default timestamp source require the node to run on the host (setRunOnHost(true)), or an "
                "explicit HOST/SYSTEM timestamp source");
        }
    }
}

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
namespace {
float sensorFps(const Node& node) {  // the rate of a camera node's sensor, 0: not a camera, or a rate the device picks
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    if(const auto* camera = dynamic_cast<const Camera*>(&node)) return camera->properties.fps > 0 ? camera->properties.fps : camera->getMaxRequestedFps();
    if(const auto* camera = dynamic_cast<const ColorCamera*>(&node)) return camera->getFps();
    if(const auto* camera = dynamic_cast<const MonoCamera*>(&node)) return camera->getFps();
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
    if(const auto* tof = dynamic_cast<const ToFBase*>(&node)) return tof->properties.fps;
    return 0;
}

// The fastest camera sensor upstream of an input, 0: no camera feeds it
float fastestCameraFps(const Pipeline& pipeline, const std::vector<Node::Connection>& connections, const Node::Input& input) {
    std::vector<Node::Id> todo;
    std::unordered_set<Node::Id> seen;
    float fps = 0;
    const auto visit = [&](Node::Id id) {
        if(!seen.insert(id).second) return;
        const auto node = pipeline.getNode(id);
        const float camera = node != nullptr ? sensorFps(*node) : 0;
        if(camera > 0) {
            fps = std::max(fps, camera);
        } else {
            todo.push_back(id);
        }
    };
    for(const auto& connection : connections) {
        if(connection.inputId == input.getParent().id && connection.inputGroup == input.getGroup() && connection.inputName == input.getName()) {
            visit(connection.outputId);
        }
    }
    while(!todo.empty()) {
        const auto id = todo.back();
        todo.pop_back();
        for(const auto& connection : connections) {
            if(connection.inputId == id) visit(connection.outputId);
        }
    }
    return fps;
}
}  // namespace
#endif

void Sync::buildStage2() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4  // a device gets the threshold and the drop group with its schema
    // A threshold of the user's can be wider than the frame spacing, too wide for the tolerance of a drop group
    if(syncThresholdSet) return;
    const auto connections = getParentPipeline().getConnections();
    std::vector<Input*> linked;
    bool camerasFeedAll = true;
    float fps = 0;
    for(auto& entry : inputs) {
        if(!entry.second.isConnected()) continue;
        const float inputFps = fastestCameraFps(getParentPipeline(), connections, entry.second);
        camerasFeedAll = camerasFeedAll && inputFps > 0;
        fps = std::max(fps, inputFps);
        linked.push_back(&entry.second);
    }
    if(fps <= 0) return;
    properties.syncThresholdNs = std::llround(0.5e9 / static_cast<double>(fps));  // half a frame period: one frame of each camera is that close
    // A drop group takes the frames of an input closer than its tolerance for one capture: only camera frames are far enough apart
    if(!camerasFeedAll || linked.size() < 2) return;
    if(properties.syncAttempts != -1) return;  // it sends messages that are not in sync, which a drop group would drop
    const auto source = properties.timestampSource;
    if(source != TimestampSource::DEFAULT && source != TimestampSource::HOST) return;  // a drop group matches the host timestamps
    for(auto* input : linked) {
        if(input->getDropGroup().getId() >= 0) return;  // the user's drop group
    }
    const auto group = getParentPipeline().createDropGroup(getSyncThreshold());
    for(auto* input : linked) input->setDropGroup(group);
#endif
}

void Sync::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool Sync::runOnHost() const {
    return runOnHostVar;
}

Sync::TimestampSource Sync::getDefaultTimestampSource() const {
    return TimestampSource::HOST;
}

class InvalidTimestampException : public std::runtime_error {
   public:
    explicit InvalidTimestampException(const std::string& message) : std::runtime_error(message) {}
};

double getTimestampMs(Sync::TimestampSource source, const dai::Buffer& buffer) {
    using namespace std::chrono;
    switch(source) {
        case Sync::TimestampSource::DEFAULT:
            throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
        case Sync::TimestampSource::DEVICE:
        case Sync::TimestampSource::HOST: {
            auto ts = source == Sync::TimestampSource::DEVICE ? buffer.getTimestampDevice() : buffer.getTimestamp();
            return static_cast<double>(duration_cast<nanoseconds>(ts.time_since_epoch()).count()) / 1e6;
        }
        case Sync::TimestampSource::SYSTEM: {
            auto tsOpt = buffer.getTimestampSystem();
            if(!tsOpt.has_value()) {
                throw InvalidTimestampException("Buffer does not have system timestamp, but Sync node is set to use system timestamps for synchronization.");
            }
            return static_cast<double>(duration_cast<nanoseconds>(tsOpt.value().time_since_epoch()).count()) / 1e6;
        }
    }
    return 0;
}

Buffer* getNewerBuffer(Sync::TimestampSource source, Buffer* a, Buffer* b) {
    if(a == nullptr) return b;
    if(b == nullptr) return a;

    switch(source) {
        case Sync::TimestampSource::DEFAULT:
            throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
        case Sync::TimestampSource::DEVICE:
        case Sync::TimestampSource::HOST: {
            auto tsA = source == Sync::TimestampSource::DEVICE ? a->getTimestampDevice() : a->getTimestamp();
            auto tsB = source == Sync::TimestampSource::DEVICE ? b->getTimestampDevice() : b->getTimestamp();
            return tsA > tsB ? a : b;
        }
        case Sync::TimestampSource::SYSTEM: {
            auto tsAOpt = a->getTimestampSystem();
            auto tsBOpt = b->getTimestampSystem();
            if(!tsAOpt.has_value() && !tsBOpt.has_value()) {
                return a;  // arbitrary
            }
            if(!tsAOpt.has_value()) return b;
            if(!tsBOpt.has_value()) return a;
            return tsAOpt.value() > tsBOpt.value() ? a : b;
        }
    }
    return a;
}

template <typename Clock>
class TimestampCompareGeneric {
   private:
    struct Pair {
        std::string name;
        std::chrono::time_point<Clock> timestamp;
    };
    Pair min = {"", std::chrono::time_point<Clock>::max()};
    Pair max = {"", std::chrono::time_point<Clock>::min()};

   public:
    void operator()(const std::string& name, const std::chrono::time_point<Clock>& timestamp) {
        if(timestamp < min.timestamp) {
            min = {name, timestamp};
        }
        if(timestamp > max.timestamp) {
            max = {name, timestamp};
        }
    }
    std::string getMinName() const {
        return min.name;
    }
    std::string getMaxName() const {
        return max.name;
    }
    std::chrono::time_point<Clock> getMinTimestamp() const {
        return min.timestamp;
    }
    std::chrono::time_point<Clock> getMaxTimestamp() const {
        return max.timestamp;
    }
    template <typename Duration>
    Duration getDifference() const {
        return std::chrono::duration_cast<Duration>(max.timestamp - min.timestamp);
    }
};

class TimestampCompare {
    Sync::TimestampSource source;

   public:
    std::variant<TimestampCompareGeneric<std::chrono::steady_clock>, TimestampCompareGeneric<std::chrono::system_clock>> impl;

    explicit TimestampCompare(Sync::TimestampSource source) : source(source) {
        switch(source) {
            case Sync::TimestampSource::DEFAULT:
                throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
            case Sync::TimestampSource::DEVICE:
            case Sync::TimestampSource::HOST:
                impl.emplace<TimestampCompareGeneric<std::chrono::steady_clock>>();
                break;
            case Sync::TimestampSource::SYSTEM:
                impl.emplace<TimestampCompareGeneric<std::chrono::system_clock>>();
                break;
        }
    }

    void operator()(const std::string& name, const dai::Buffer& buffer) {
        switch(source) {
            case Sync::TimestampSource::DEFAULT:
                throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
            case Sync::TimestampSource::DEVICE:
            case Sync::TimestampSource::HOST: {
                auto ts = source == Sync::TimestampSource::DEVICE ? buffer.getTimestampDevice() : buffer.getTimestamp();
                std::get<TimestampCompareGeneric<std::chrono::steady_clock>>(impl)(name, ts);
                break;
            }
            case Sync::TimestampSource::SYSTEM: {
                auto tsOpt = buffer.getTimestampSystem();
                if(!tsOpt.has_value()) {
                    throw InvalidTimestampException(
                        "Buffer does not have system timestamp, but Sync node is set to use system timestamps for synchronization.");
                }
                std::get<TimestampCompareGeneric<std::chrono::system_clock>>(impl)(name, tsOpt.value());
                break;
            }
        }
    }
    std::string getMinName() const {
        switch(source) {
            case Sync::TimestampSource::DEFAULT:
                throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
            case Sync::TimestampSource::DEVICE:
            case Sync::TimestampSource::HOST:
                return std::get<TimestampCompareGeneric<std::chrono::steady_clock>>(impl).getMinName();
            case Sync::TimestampSource::SYSTEM:
                return std::get<TimestampCompareGeneric<std::chrono::system_clock>>(impl).getMinName();
        }
        return "";
    }
    std::string getMaxName() const {
        switch(source) {
            case Sync::TimestampSource::DEFAULT:
                throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
            case Sync::TimestampSource::DEVICE:
            case Sync::TimestampSource::HOST:
                return std::get<TimestampCompareGeneric<std::chrono::steady_clock>>(impl).getMaxName();
            case Sync::TimestampSource::SYSTEM:
                return std::get<TimestampCompareGeneric<std::chrono::system_clock>>(impl).getMaxName();
        }
        return "";
    }
    template <typename Duration>
    Duration getDifference() const {
        switch(source) {
            case Sync::TimestampSource::DEFAULT:
                throw std::runtime_error("Invalid timestamp source: DEFAULT. This should not happen.");
            case Sync::TimestampSource::DEVICE:
            case Sync::TimestampSource::HOST:
                return std::get<TimestampCompareGeneric<std::chrono::steady_clock>>(impl).getDifference<Duration>();
            case Sync::TimestampSource::SYSTEM:
                return std::get<TimestampCompareGeneric<std::chrono::system_clock>>(impl).getDifference<Duration>();
        }
        return {};
    }
};

void Sync::run() {
    using namespace std::chrono;
    auto& logger = pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
    const auto inputsName = inputs.name;

    auto timestampSource = properties.timestampSource;
    if(timestampSource == TimestampSource::DEFAULT) {
        timestampSource = getDefaultTimestampSource();
        logger->debug("Timestamp source set to DEFAULT, using {}", timestampSource == TimestampSource::DEVICE ? "DEVICE" : "HOST");
    }

    if(inputs.empty()) {
        throw std::runtime_error("Sync node must have at least 1 input!");
    }

    bool anyConnected = false;  // Unlinked inputs would stall sync forever; if nothing is linked, all inputs stay
    for(const auto& in : inputs) anyConnected = anyConnected || in.second.isConnected();
    std::vector<std::string> inputNames;
    for(const auto& in : inputs) {
        const auto& inputName = in.first.second;
        if(anyConnected && !in.second.isConnected()) {
            logger->warn("Input '{}' is not linked, leaving it out of the synchronization", inputName);
            continue;
        }
        inputNames.push_back(inputName);
    }

    auto syncThresholdNs = properties.syncThresholdNs;
    auto syncAttempts = properties.syncAttempts;
    logger->trace("Sync threshold: {}", syncThresholdNs);
    auto applyConfigs = [&]() {
        for(const auto& config : inputConfig.tryGetAll<SyncConfig>()) {
            if(config == nullptr) continue;
            const auto& threshold = config->syncThresholdNs;
            const auto& attempts = config->syncAttempts;
            const bool thresholdValid = !threshold.has_value() || *threshold > 0;  // 0 never matches: "in sync" is a difference below it
            const bool attemptsValid = !attempts.has_value() || *attempts >= -1;
            if(!thresholdValid || !attemptsValid) {
                logger->warn(
                    "Ignoring SyncConfig with sync threshold {} and sync attempts {}: the threshold must be positive and the attempts must be -1 or more",
                    threshold.has_value() ? std::to_string(*threshold) + " ns" : std::string("not set"),
                    attempts.has_value() ? std::to_string(*attempts) : std::string("not set"));
                continue;
            }
            if(threshold.has_value()) syncThresholdNs = *threshold;  // A field that is not set keeps the value in use
            if(attempts.has_value()) syncAttempts = *attempts;
            logger->debug("Applied SyncConfig: sync threshold {} ns, sync attempts {}", syncThresholdNs, syncAttempts);
        }
    };

    std::vector<std::weak_ptr<Device>> sourceDevices;  // Weak: owning the pipeline here could destruct it on a thread its destructor joins
    for(const auto& name : inputNames) {
        if(auto device = inputs[name].getSourceDevice()) {
            sourceDevices.push_back(device);
        }
    }
    auto anySourceNotRunning = [&sourceDevices]() {
        for(const auto& weakDevice : sourceDevices) {
            auto device = weakDevice.lock();
            if(device == nullptr || device->getDeviceState() != DeviceState::RUNNING) {
                return true;
            }
        }
        return false;
    };
    auto receive = [this, &anySourceNotRunning](const std::string& name) -> std::shared_ptr<dai::Buffer> {  // nullptr: source device degraded or node stopping
        auto& input = inputs[name];
        while(isRunning()) {
            auto msg = input.tryGet<dai::Buffer>();
            if(msg != nullptr) return msg;
            if(anySourceNotRunning()) return nullptr;
            std::vector<std::reference_wrapper<MessageQueue>> queues{std::ref(static_cast<MessageQueue&>(input))};
            MessageQueue::waitAny(queues, std::chrono::milliseconds(100));
        }
        return nullptr;
    };

    time_point<steady_clock> tAfterMessageBeginning;

    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        std::unordered_map<std::string, std::shared_ptr<dai::Buffer>> inputFrames;
        bool dropped = false;
        {
            auto blockEvent = this->inputBlockEvent();

            if(anySourceNotRunning()) {
                for(const auto& name : inputNames) {
                    inputs[name].tryGetAll();
                }
                std::this_thread::sleep_for(milliseconds(100));
                continue;
            }

            for(auto name : inputNames) {
                logger->trace("Receiving input: {}", name);
                inputFrames[name] = receive(name);
                if(inputFrames[name] == nullptr) {
                    dropped = true;
                    break;
                }
            }
            if(dropped) {
                continue;
            }
            for(const auto& frame : inputFrames) {
                logger->debug("Starting input {} timestamp is {} ms", frame.first, getTimestampMs(timestampSource, *frame.second));
            }
            tAfterMessageBeginning = steady_clock::now();
            int attempts = 0;
            while(true) {
                applyConfigs();  // In the loop: a threshold that is too small keeps the node here, and a new config must still apply
                logger->trace("There have been {} attempts to sync", attempts);
                if(attempts > 50) {
                    logger->warn("Sync node has been trying to sync for {} messages, but the messages are still not in sync.", attempts);
                    for(const auto& frame : inputFrames) {
                        logger->warn("Output {} timestamp is {} ms", frame.first, getTimestampMs(timestampSource, *frame.second));
                    }
                    logger->warn("Current timestamp {} ms",
                                 static_cast<double>(duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count()) / 1e6);
                }

                TimestampCompare tsCompare(timestampSource);

                for(const auto& frame : inputFrames) {
                    tsCompare(frame.first, *frame.second);
                }

                logger->debug("Diff: {} ms", tsCompare.getDifference<milliseconds>().count());

                if(tsCompare.getDifference<nanoseconds>().count() < syncThresholdNs) {
                    break;
                }

                if(syncAttempts != -1 && attempts >= syncAttempts) {  // At most syncAttempts replacements, as on RVC2
                    if(syncAttempts != 0)
                        logger->warn(
                            "Sync node has been trying to sync for {} messages, but the messages are still not in sync. "
                            "The node will send the messages anyway.",
                            attempts);
                    break;
                }

                std::string minTsName = tsCompare.getMinName();
                logger->trace("Receiving input: {}", minTsName);
                inputFrames[minTsName] = receive(minTsName);
                if(inputFrames[minTsName] == nullptr) {
                    dropped = true;
                    break;
                }
                attempts++;
            }
        }
        if(dropped) {
            continue;
        }
        auto tBeforeSend = steady_clock::now();
        auto outputGroup = std::make_shared<dai::MessageGroup>();
        dai::Buffer* newestFrame = inputFrames.begin()->second.get();
        for(const auto& name : inputNames) {
            logger->trace("Sending output: {}", name);
            logger->trace("Timestamp: {} ms", getTimestampMs(timestampSource, *inputFrames[name]));
            outputGroup->add(name, inputFrames[name]);
            newestFrame = getNewerBuffer(timestampSource, newestFrame, inputFrames[name].get());
        }

        outputGroup->setBufferMetadataFrom(newestFrame);
        outputGroup->setTimestampSource(timestampSource);

        {
            auto blockEvent = this->outputBlockEvent();
            out.send(outputGroup);
        }
        auto tAbsoluteEnd = steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tAfterMessageBeginning, tBeforeSend, tAbsoluteEnd);
    }
}
}  // namespace node
}  // namespace dai
