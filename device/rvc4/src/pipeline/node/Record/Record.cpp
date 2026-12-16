#include "Record.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_set>
#include <variant>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/utility/VectorMemory.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/node/VideoEncoder.hpp"
#include "utilities/DmaHeapMemory.hpp"
#include "utilities/RecordingStoreDevice.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/RecordSession.hpp"
#include "utility/RecordingStoreInternal.hpp"

namespace dai {
namespace gate {
namespace {

std::string resolveStream(const RecordVideoProperties& properties) {
    if(!properties.recordVideoFileSet && !properties.recordMetadataFileSet) {
        validateStreamName(properties.streamName);
        return properties.streamName;
    }
    auto stream = std::filesystem::path(properties.recordVideoFile).stem().string();
    if(stream.empty()) stream = std::filesystem::path(properties.recordMetadataFile).stem().string();
    if(stream.empty()) stream = "video";
    validateRecordingName(stream);
    return stream;
}

std::optional<double> positiveFps(float fps) {
    if(!std::isfinite(fps) || fps <= 0.f) return std::nullopt;
    return static_cast<double>(fps);
}

std::optional<double> capabilityFps(const CapabilityRange<float>& range) {
    if(!range.value) return std::nullopt;
    const auto& value = *range.value;
    if(const auto* fixed = std::get_if<float>(&value)) return positiveFps(*fixed);
    if(const auto* bounds = std::get_if<std::pair<float, float>>(&value)) return positiveFps(bounds->first);
    if(const auto* choices = std::get_if<std::vector<float>>(&value)) {
        if(choices->empty()) return std::nullopt;
        return positiveFps(choices->front());
    }
    return std::nullopt;
}

std::optional<double> configuredCameraFps(node::Camera& camera, const std::string& group, const std::string& name) {
    if(group == "dynamicOutputs") {
        std::size_t index = 0;
        const auto parsed = std::from_chars(name.data(), name.data() + name.size(), index);
        if(parsed.ec == std::errc() && parsed.ptr == name.data() + name.size() && index < camera.properties.outputRequests.size()) {
            if(const auto fps = capabilityFps(camera.properties.outputRequests[index].fps)) return fps;
        }
    }
    if(camera.mockIsp.isConnected()) {
        if(const auto fps = positiveFps(camera.properties.mockIspFps)) return fps;
    }
    if(const auto fps = positiveFps(camera.properties.fps)) return fps;
    return positiveFps(camera.properties.mockIspFps);
}

std::optional<double> fpsFromInput(const Pipeline::NodeConnectionMap& connections,
                                   const Node::Input* input,
                                   int depth,
                                   std::unordered_set<const Node::Input*>& seen) {
    if(input == nullptr || depth > 8 || !seen.insert(input).second) return std::nullopt;
    for(const auto& entry : connections) {
        for(const auto& connection : entry.second) {
            if(connection.in != input) continue;
            const auto producer = connection.outputNode.lock();
            if(!producer) continue;
            if(auto* camera = dynamic_cast<node::Camera*>(producer.get())) {
                if(const auto fps = configuredCameraFps(*camera, connection.outputGroup, connection.outputName)) return fps;
                continue;
            }
            for(const Node::Input* upstream : producer->getInputRefs()) {
                if(const auto fps = fpsFromInput(connections, upstream, depth + 1, seen)) return fps;
            }
        }
    }
    return std::nullopt;
}

}  // namespace

/// The device side of the shared record logic (record::Session): the recording store, camera pool frames, the camera fps
/// and the keyframe request to the upstream VideoEncoder.
struct RecordVideo::State : record::Platform {
    std::shared_ptr<RecordingStoreDevice> store = recordingStore();
    RecordVideo& node;
    const RecordVideoProperties config;
    double videoFps = 30.0;
    bool videoFpsReady = false;
    const std::string stream;
    std::filesystem::path directory;
    bool reserved = false;
    RecordStatus latest;
    bool published = false;
    std::atomic<std::uint64_t> inputDrops{0};
    int inputDropCallback = -1;

    State(RecordVideo& self, const RecordVideoProperties& properties)
        : node(self), config(properties), videoFps(properties.fps), stream(resolveStream(properties)) {
        // A non-blocking input that is full when a frame arrives drops its oldest frame.
        inputDropCallback = node.input.addCallback([this](const std::shared_ptr<ADatatype>&) {
            if(!node.input.getBlocking() && node.input.isFull()) inputDrops.fetch_add(1, std::memory_order_relaxed);
        });
    }

    ~State() override {
        if(inputDropCallback >= 0) node.input.removeCallback(inputDropCallback);
        if(reserved) store->release(config.recordingName, stream);
    }

    record::SessionConfig sessionConfig() const {
        record::SessionConfig session;
        session.format = config.format == static_cast<std::int32_t>(RecordFormat::RAW_FRAMES) ? RecordFormat::RAW_FRAMES : RecordFormat::VIDEO;
        session.directory = directory;
        session.stream = stream;
        session.fpsExplicit = config.fpsSet;
        session.compression = static_cast<RecordConfig::CompressionLevel>(config.compressionLevel);
        session.waitForTrigger = config.waitForTrigger;
        session.preTriggerFrames = config.preTriggerFrames;
        session.maxPreTriggerBytes = config.maxPreTriggerBytes;
        session.idleSleep = std::chrono::milliseconds(5);
        return session;
    }

    std::shared_ptr<Buffer> keep(const std::shared_ptr<Buffer>& source) override {  // Out of the camera pool
        const auto guard = access(*source);
        std::shared_ptr<Buffer> copy;
        if(auto image = std::dynamic_pointer_cast<ImgFrame>(source))
            copy = std::make_shared<ImgFrame>(*image);
        else
            copy = std::make_shared<EncodedFrame>(*std::dynamic_pointer_cast<EncodedFrame>(source));
        const auto bytes = source->getData();
        copy->data = std::make_shared<VectorMemory>(std::vector<std::uint8_t>(bytes.begin(), bytes.end()));
        return copy;
    }

    std::shared_ptr<void> access(const Buffer& frame) override {
        auto memory = std::dynamic_pointer_cast<DmaHeapMemory>(frame.data);
        if(!memory) return nullptr;
        return std::make_shared<DmaHeapMemory::CpuAccessGuard>(memory->scopedCpuReadAccess());
    }

    void check(const Buffer& frame) override {
        if(config.format != static_cast<std::int32_t>(RecordFormat::VIDEO)) return;
        const auto* encoded = dynamic_cast<const EncodedFrame*>(&frame);
        if(encoded == nullptr)
            throw std::runtime_error("Record VIDEO on the device requires EncodedFrame: use RAW_FRAMES or put a VideoEncoder before the node");
        if(encoded->getProfile() != EncodedFrame::Profile::AVC && encoded->getProfile() != EncodedFrame::Profile::JPEG) {
            throw std::runtime_error("Record unsupported VIDEO profile");
        }
    }

    double fps() override {  // The upstream camera rate, unless set
        if(videoFpsReady) return videoFps;
        videoFpsReady = true;
        if(config.fpsSet) return videoFps;
        const auto connections = node.getPipelineConnectionMap();
        std::unordered_set<const Node::Input*> seen;
        if(const auto rate = fpsFromInput(connections, &node.input, 0, seen)) {
            videoFps = *rate;
            node.pimpl->logger->debug("Record video fps {} from the upstream camera", videoFps);
        }
        return videoFps;
    }

    void claim(const std::vector<std::filesystem::path>& files) override {
        std::vector<std::string> names;
        for(const auto& file : files) names.push_back(file.filename().string());
        store->claimFiles(config.recordingName, names);
    }

    void manualStart() override {
        bool found = false;
        for(const auto& entry : node.getPipelineConnectionMap()) {
            for(const auto& connection : entry.second) {
                if(connection.in != &node.input) continue;
                const auto encoder = std::dynamic_pointer_cast<VideoEncoder>(connection.outputNode.lock());
                if(!encoder) continue;
                found = true;
                encoder->requestKeyframe();
            }
        }
        if(!found) node.pimpl->logger->debug("Record has no VideoEncoder to request a segment keyframe from");
    }

    void publish(const std::shared_ptr<RecordStatus>& status) override {
        latest = *status;
        published = true;
        auto event = node.outputBlockEvent();
        node.status.send(status);
    }

    std::string failure(const std::string& reason, int savedErrno, bool videoOpened, bool mp4Ok) override {
        std::error_code spaceError;
        const auto space = std::filesystem::space(directory, spaceError);
        const bool full = savedErrno == ENOSPC || (!spaceError && space.available == 0) || reason.find("ENOSPC") != std::string::npos;
        std::string error = full && reason.find("storage is full") == std::string::npos ? "Record storage is full: " + reason : reason;
        if(videoOpened) error += mp4Ok ? "; mp4 close succeeded" : "; mp4 close failed";
        return error;
    }

    void failed() override {
        try {
            store->finish(config.recordingName, stream);
        } catch(const std::exception& metadataError) {
            node.pimpl->logger->error("Record could not mark {} complete: {}", config.recordingName, metadataError.what());
        }
    }
};

RecordVideo::RecordVideo() : RecordVideo(std::make_unique<Properties>()) {}
RecordVideo::RecordVideo(std::unique_ptr<Properties> props) : dai::node::RecordVideo(std::move(props)) {}
RecordVideo::~RecordVideo() {
    std::lock_guard<std::mutex> lock(quiesceMutex);
    state.reset();
}

void RecordVideo::stop() {
    std::lock_guard<std::mutex> lock(quiesceMutex);
    ThreadedNode::stop();
}

void RecordVideo::wait() {
    std::lock_guard<std::mutex> lock(quiesceMutex);
    ThreadedNode::wait();
}

void RecordVideo::buildStage1() {
    if(state) return;
    if(properties.format != 0 && properties.format != 1) throw std::runtime_error("Record invalid format");
    if(properties.format == 1 && (properties.recordVideoFileSet || properties.recordMetadataFileSet))
        throw std::runtime_error("Record RAW_FRAMES cannot use legacy setters");
    if(!std::isfinite(properties.fps) || properties.fps <= 0) throw std::runtime_error("Record invalid fps");
    if(properties.preTriggerFrames < 0) throw std::runtime_error("Record invalid preTriggerFrames");
    if(properties.maxPreTriggerBytes == 0) throw std::runtime_error("Record invalid maxPreTriggerBytes");
    validateRecordingName(properties.recordingName);
    auto prepared = std::make_unique<State>(*this, properties);
    const auto nodes = getParentPipeline().getAllNodes();
    if(nodes.empty()) throw std::runtime_error("Record has no parent pipeline");
    prepared->directory = prepared->store->reserve(properties.recordingName, prepared->stream, nodes.front().get());
    prepared->reserved = true;
    if(properties.format == 1) std::filesystem::create_directory(prepared->directory / prepared->stream);
    state = std::move(prepared);
}

void RecordVideo::run() {
    if(!state) throw std::runtime_error("RecordVideo started before the pipeline build");
    record::Session session(*this, input, inputControl, state->inputDrops, *state, state->sessionConfig());
    try {
        session.run();
    } catch(const MessageQueue::QueueException&) {
        session.onPipelineStop();
    }
    state->store->finish(state->config.recordingName, state->stream);
}

void RecordVideo::releaseRecording() {
    std::lock_guard<std::mutex> lock(quiesceMutex);
    if(state && state->reserved) {
        state->store->release(state->config.recordingName, state->stream);
        state->reserved = false;
    }
}

std::vector<std::uint8_t> RecordVideo::statusMetadata() const {
    if(!state || !state->published) return {};
    return utility::serialize(state->latest);
}

}  // namespace gate
}  // namespace dai
