#include "depthai/pipeline/node/host/Record.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "depthai/config/config.hpp"
#include "depthai/device/Platform.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/utility/RecordingStore.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ProcessLocal.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/RecordSession.hpp"
#include "utility/RecordingStoreInternal.hpp"

#ifdef DEPTHAI_ENABLE_PROTOBUF
    #include "depthai/schemas/EncodedFrame.pb.h"
    #include "depthai/schemas/IMUData.pb.h"
    #include "depthai/schemas/ImgFrame.pb.h"
    #include "depthai/schemas/PointCloudData.pb.h"
    #include "depthai/utility/ProtoSerializable.hpp"
#endif

namespace dai {
namespace node {

namespace {

RecordConfig::CompressionLevel compressionFrom(std::int32_t value) {
    if(value < 0 || value > static_cast<std::int32_t>(RecordConfig::CompressionLevel::SLOWEST)) {
        return RecordConfig::CompressionLevel::DEFAULT;
    }
    return static_cast<RecordConfig::CompressionLevel>(value);
}

std::filesystem::path envPath(const char* key) {
    const char* value = std::getenv(key);
    if(value == nullptr || value[0] == '\0') return {};
    return std::filesystem::path(value);
}

std::filesystem::path userCacheRecordings() {
    if(auto xdg = envPath("XDG_CACHE_HOME"); !xdg.empty()) return xdg / "depthai" / "recordings";
#if defined(_WIN32)
    if(auto local = envPath("LOCALAPPDATA"); !local.empty()) return local / "depthai" / "recordings";
#elif defined(__APPLE__)
    if(auto home = envPath("HOME"); !home.empty()) return home / "Library" / "Caches" / "depthai" / "recordings";
#else
    if(auto home = envPath("HOME"); !home.empty()) return home / ".cache" / "depthai" / "recordings";
#endif
    return std::filesystem::current_path();
}

std::string makeUniqueRecordingName() {
    static std::atomic<std::uint32_t> counter{0};
    const auto id = counter.fetch_add(1, std::memory_order_relaxed);
    std::ostringstream text;
    text << "recording_" << makeRecordingTimestamp() << '_' << utility::currentProcessId() << '_' << id;
    return text.str();
}

std::filesystem::path canonicalPath(std::filesystem::path path) {
    if(path.empty()) return {};
    if(path.parent_path().empty()) path = std::filesystem::current_path() / path;
    std::error_code error;
    auto canonical = std::filesystem::weakly_canonical(path, error);
    if(!error) return canonical;
    auto absolute = std::filesystem::absolute(path, error);
    if(!error) return absolute.lexically_normal();
    return path.lexically_normal();
}

}  // namespace

/// The host side of the shared record logic (record::Session).
struct RecordHostState : record::Platform {
    RecordVideo& node;

    explicit RecordHostState(RecordVideo& self) : node(self) {}

    record::SessionConfig config() const {
        const auto& resolved = node.resolved;
        record::SessionConfig config;
        config.format = resolved.format;
        config.directory = resolved.outputDirectory / resolved.recordingName;
        config.stream = resolved.streamName;
        config.legacy = resolved.legacy;
        config.legacyVideo = resolved.recordVideoFile;
        config.legacyMetadata = resolved.recordMetadataFile;
        config.markers = resolved.onHost && !resolved.legacy;
        config.fpsExplicit = resolved.fpsExplicit;
        config.measureFps = true;
        config.compression = resolved.compression;
        config.waitForTrigger = resolved.waitForTrigger;
        config.preTriggerFrames = resolved.preTriggerFrames;
        config.maxPreTriggerBytes = resolved.maxPreTriggerBytes;
        return config;
    }

    double fps() override {
        return static_cast<double>(node.resolved.fps);
    }

    void publish(const std::shared_ptr<RecordStatus>& status) override {
        node.publishStatus(status);
    }

    std::string failure(const std::string& reason, int, bool videoOpened, bool mp4Ok) override {
        if(!videoOpened || reason.find("storage is full") == std::string::npos || reason.find("mp4 close ") != std::string::npos) return reason;
        return reason + (mp4Ok ? "; mp4 close succeeded" : "; mp4 close failed");
    }
};

RecordVideo::RecordVideo(std::unique_ptr<Properties> props) : DeviceNodeCRTP<DeviceNode, RecordVideo, RecordVideoProperties>(std::move(props)) {}

RecordVideo::~RecordVideo() {
    if(inputDropCallback >= 0) input.removeCallback(inputDropCallback);
    if(controlDropCallback >= 0) inputControl.removeCallback(controlDropCallback);
}

RecordVideo::DropWatchInstall::DropWatchInstall(RecordVideo* self) {
    self->installDropWatchers();
}

void RecordVideo::installDropWatchers() {
    if(inputDropCallback < 0) {
        inputDropCallback = input.addCallback([this](const std::shared_ptr<ADatatype>&) {
            if(!countInputDrops.load(std::memory_order_relaxed) || input.getBlocking() || !input.isFull()) return;
            inputQueueDrops.fetch_add(1, std::memory_order_relaxed);
        });
    }
    if(controlDropCallback < 0) {
        controlDropCallback = inputControl.addCallback([this](const std::shared_ptr<ADatatype>&) {
            if(inputControl.getBlocking() || !inputControl.isFull()) return;
            if(controlDropWarned.exchange(true, std::memory_order_relaxed)) return;
            if(pimpl && pimpl->logger) pimpl->logger->warn("Record dropped a control");
        });
    }
    countInputDrops.store(true, std::memory_order_relaxed);
}

bool RecordVideo::deviceIsRvc4() const {
    const auto device = getDevice();
    if(!device) return false;
    try {
        return device->getPlatform() == Platform::RVC4;
    } catch(const std::exception&) {
        return false;
    }
}

bool RecordVideo::runOnHost() const {
    if(properties.runOnHostMode == 1) return true;
    if(properties.runOnHostMode == 2) return false;
    if(resolved.ready) return resolved.onHost;
    if(!deviceIsRvc4()) return true;
    const bool legacy = properties.recordVideoFileSet || properties.recordMetadataFileSet;
    if(!legacy) return false;
    bool linked = false;
    bool rawOnly = true;
    try {
        const auto connectionMap = getPipelineConnectionMap();
        for(const auto& entry : connectionMap) {
            for(const auto& connection : entry.second) {
                if(connection.in != &input) continue;
                linked = true;
                const auto types = connection.out->getPossibleDatatypes();
                if(types.empty()) rawOnly = false;
                for(const auto& type : types) {
                    if(type.datatype != DatatypeEnum::ImgFrame || type.descendants) rawOnly = false;
                }
            }
        }
    } catch(const std::exception&) {
        return false;
    }
    return linked && rawOnly;
}

void RecordVideo::buildStage1() {
    auto& logger = pimpl->logger;
    const bool legacy = properties.recordVideoFileSet || properties.recordMetadataFileSet;
    resolved.ready = false;
    const bool onHost = runOnHost();
    if(properties.runOnHostMode == 2 && !deviceIsRvc4()) {
        throw std::runtime_error("Record setRunOnHost(false) is not supported without an RVC4 device");
    }
    bool rawOnly = false;
    bool linked = false;
    const auto connectionMap = getPipelineConnectionMap();
    for(const auto& entry : connectionMap) {
        for(const auto& connection : entry.second) {
            if(connection.in != &input) continue;
            linked = true;
            rawOnly = true;
            const auto types = connection.out->getPossibleDatatypes();
            if(types.empty()) rawOnly = false;
            for(const auto& type : types) {
                if(type.datatype != DatatypeEnum::ImgFrame || type.descendants) rawOnly = false;
            }
            if(!rawOnly) break;
        }
        if(linked && !rawOnly) break;
    }
    rawOnly = linked && rawOnly;
    rawProducer = rawOnly;
    if(properties.runOnHostMode == 2 && legacy && rawOnly) {
        throw std::runtime_error("Record setRunOnHost(false) cannot record raw frames with the legacy layout");
    }
    if(properties.format != 0 && properties.format != 1) {
        throw std::runtime_error("Record invalid format");
    }
    const auto format = properties.format == static_cast<std::int32_t>(RecordFormat::RAW_FRAMES) ? RecordFormat::RAW_FRAMES : RecordFormat::VIDEO;
    if(legacy && format == RecordFormat::RAW_FRAMES) {
        throw std::runtime_error("Record RAW_FRAMES cannot be used with setRecordVideoFile or setRecordMetadataFile");
    }
    if(properties.recordMetadataFileSet && properties.recordVideoFile.empty()) {
        throw std::runtime_error("RecordVideo recordVideoFile must be set");
    }
    if(!(properties.fps > 0.f) || !std::isfinite(properties.fps)) {
        throw std::runtime_error("Record invalid fps");
    }
    if(properties.preTriggerFrames < 0) {
        throw std::runtime_error("Record invalid preTriggerFrames");
    }
    if(properties.maxPreTriggerBytes == 0) {
        throw std::runtime_error("Record invalid maxPreTriggerBytes");
    }
    if(!properties.outputDirectorySet) {
        properties.outputDirectory = (legacy ? std::filesystem::current_path() : userCacheRecordings()).string();
    }
    if(properties.outputDirectory.empty()) {
        throw std::runtime_error("Record invalid outputDirectory");
    }
    if(properties.recordingNameSet) {
        validateRecordingName(properties.recordingName);
    } else {
        std::string shared;
        for(const auto& candidate : getParentPipeline().getAllNodes()) {
            const auto other = std::dynamic_pointer_cast<RecordVideo>(candidate);
            if(!other || other.get() == this || !other->resolved.ready || other->properties.recordingNameSet) continue;
            if(!other->resolved.recordingName.empty()) {
                shared = other->resolved.recordingName;
                break;
            }
        }
        properties.recordingName = shared.empty() ? makeUniqueRecordingName() : shared;
        validateRecordingName(properties.recordingName);
    }
    std::string streamName = properties.streamName;
    if(legacy) {
        streamName = std::filesystem::path(properties.recordVideoFile).stem().string();
        if(streamName.empty()) streamName = std::filesystem::path(properties.recordMetadataFile).stem().string();
        if(streamName.empty()) streamName = "video";
    } else {
        validateStreamName(streamName);
    }

    resolved = ResolvedConfig{};
    resolved.onHost = onHost;
    resolved.legacy = legacy;
    resolved.format = format;
    resolved.recordingName = properties.recordingName;
    resolved.outputDirectory = properties.outputDirectory;
    resolved.streamName = streamName;
    resolved.fps = properties.fps;
    resolved.fpsExplicit = properties.fpsSet;
    resolved.compression = compressionFrom(properties.compressionLevel);
    resolved.waitForTrigger = properties.waitForTrigger;
    resolved.preTriggerFrames = properties.preTriggerFrames;
    resolved.maxPreTriggerBytes = properties.maxPreTriggerBytes;
    resolved.transferToHost = properties.transferToHost;
    resolved.keepOnDevice = properties.keepOnDevice;
    resolved.recordVideoFile = properties.recordVideoFile;
    resolved.recordMetadataFile = properties.recordMetadataFile;
    resolved.ready = true;

    const auto outputKeys = [](bool hostNode,
                               bool legacyNode,
                               const std::filesystem::path& directory,
                               const std::string& name,
                               const std::string& stream,
                               const std::filesystem::path& video,
                               const std::filesystem::path& metadata) {
        std::vector<std::string> keys;
        if(!hostNode) {
            keys.push_back("device:" + name + "/" + stream);
            return keys;
        }
        if(legacyNode) {
            if(!video.empty()) keys.push_back(canonicalPath(video).generic_string());
            if(!metadata.empty()) keys.push_back(canonicalPath(metadata).generic_string());
            return keys;
        }
        if(!name.empty() && !stream.empty()) keys.push_back(canonicalPath(directory / name / stream).generic_string());
        return keys;
    };
    const auto keysOf = [&](const RecordVideo& node) {
        if(node.resolved.ready) {
            return outputKeys(node.resolved.onHost,
                              node.resolved.legacy,
                              node.resolved.outputDirectory,
                              node.resolved.recordingName,
                              node.resolved.streamName,
                              node.resolved.recordVideoFile,
                              node.resolved.recordMetadataFile);
        }
        const bool nodeLegacy = node.properties.recordVideoFileSet || node.properties.recordMetadataFileSet;
        std::filesystem::path directory;
        if(node.properties.outputDirectorySet) {
            directory = node.properties.outputDirectory;
        } else if(nodeLegacy) {
            directory = std::filesystem::current_path();
        } else {
            directory = userCacheRecordings();
        }
        std::string name = node.properties.recordingName;
        if(!node.properties.recordingNameSet) name = properties.recordingNameSet ? std::string() : properties.recordingName;
        std::string stream = node.properties.streamName;
        if(nodeLegacy) {
            stream = std::filesystem::path(node.properties.recordVideoFile).stem().string();
            if(stream.empty()) stream = std::filesystem::path(node.properties.recordMetadataFile).stem().string();
            if(stream.empty()) stream = "video";
        }
        return outputKeys(node.runOnHost(), nodeLegacy, directory, name, stream, node.properties.recordVideoFile, node.properties.recordMetadataFile);
    };
    const auto ownKeys = outputKeys(resolved.onHost,
                                    resolved.legacy,
                                    resolved.outputDirectory,
                                    resolved.recordingName,
                                    resolved.streamName,
                                    resolved.recordVideoFile,
                                    resolved.recordMetadataFile);
    for(const auto& candidate : getParentPipeline().getAllNodes()) {
        const auto other = std::dynamic_pointer_cast<RecordVideo>(candidate);
        if(!other || other.get() == this) continue;
        if(!other->resolved.ready && !other->properties.recordingNameSet && properties.recordingNameSet && !resolved.legacy
           && !other->properties.recordVideoFileSet && !other->properties.recordMetadataFileSet) {
            continue;
        }
        for(const auto& key : keysOf(*other)) {
            if(key.empty()) continue;
            if(std::find(ownKeys.begin(), ownKeys.end(), key) != ownKeys.end()) {
                throw std::runtime_error("Record output path is already used: " + key);
            }
        }
    }

    if(onHost && !legacy) {
        bool creator = true;
        for(const auto& candidate : getParentPipeline().getAllNodes()) {
            const auto other = std::dynamic_pointer_cast<RecordVideo>(candidate);
            if(!other || other.get() == this || !other->resolved.ready) continue;
            if(other->id < id && other->resolved.onHost && !other->resolved.legacy && other->resolved.recordingName == resolved.recordingName
               && canonicalPath(other->resolved.outputDirectory) == canonicalPath(resolved.outputDirectory)) {
                creator = false;
            }
        }
        const auto recordingDir = resolved.outputDirectory / resolved.recordingName;
        if(creator) {
            std::filesystem::create_directories(resolved.outputDirectory);
            // Creating the folder claims the name, also against another process. A folder that exists holds another
            // recording, running or interrupted: writing into it would truncate its files.
            if(!std::filesystem::create_directory(recordingDir)) throw std::runtime_error("Record recording already exists: " + resolved.recordingName);
        }
        std::ofstream marker(recordingDir / (".dai_closed_" + resolved.streamName), std::ios::trunc);
        if(marker) marker << "open";
    } else if(!onHost) {
        if(!deviceStatusQueue) {
            deviceStatusQueue = status.createOutputQueue(1, false);
            const std::weak_ptr<RecordVideo> weakSelf = std::static_pointer_cast<RecordVideo>(shared_from_this());
            deviceStatusQueue->addCallback([weakSelf](std::shared_ptr<ADatatype> data) {
                const auto message = std::dynamic_pointer_cast<RecordStatus>(data);
                if(auto self = weakSelf.lock(); self && message) {
                    std::lock_guard<std::mutex> lock(self->statusMutex);
                    if(!self->lastStatus || message->getSequenceNum() > self->lastStatus->getSequenceNum()) self->lastStatus = *message;
                }
            });
        }
        try {
            const auto recordings = getDevice()->listRecordings();
            for(const auto& recording : recordings) {
                if(recording.name == resolved.recordingName) {
                    throw std::runtime_error("Record recording already exists: " + resolved.recordingName);
                }
            }
        } catch(const std::runtime_error& error) {
            if(std::string(error.what()).find("already exists") != std::string::npos) throw;
            logger->warn("Record could not check the device store: {}", error.what());
        }
    }

    if(onHost && properties.transferToHostSet) logger->warn("Record setTransferToHost ignored on the host");
    if(onHost && properties.keepOnDeviceSet) logger->warn("Record setKeepOnDevice ignored on the host");
    if(legacy && properties.outputDirectorySet) logger->warn("Record legacy layout: setOutputDirectory ignored");
    if(legacy && properties.streamNameSet) logger->warn("Record legacy layout: setStreamName ignored");
    if(properties.waitForTrigger && !inputControl.isConnected()) logger->warn("Record no trigger source");
    installDropWatchers();
    if(onHost) countInputDrops.store(true, std::memory_order_relaxed);
}

void RecordVideo::run() {
    if(!resolved.ready) {
        throw std::runtime_error("RecordVideo started before the pipeline build");
    }
    if(!resolved.onHost) {
        throw std::runtime_error("RecordVideo device execution is implemented by device firmware");
    }
    RecordHostState platform(*this);
    record::Session session(*this, input, inputControl, inputQueueDrops, platform, platform.config());
    try {
        session.run();
    } catch(const MessageQueue::QueueException&) {
        session.onPipelineStop();
    }
    PipelineImpl::clearOutputOverflow(status);
}

void RecordVideo::onStart() {
    statusOverflowAtStop = false;  // A restart waits for the reader again
}

void RecordVideo::onStop() {
    if(!resolved.onHost) return;
    // A status send blocked on a full queue must finish, or the thread never leaves run().
    statusOverflowAtStop = true;
    PipelineImpl::allowOutputOverflow(status);
}

void RecordVideo::publishStatus(const std::shared_ptr<RecordStatus>& message) {
    {
        std::lock_guard<std::mutex> lock(statusMutex);
        lastStatus = *message;
    }
    try {
        auto block = outputBlockEvent();
        // While running a full blocking queue holds the thread. After stop, a status goes over the max size instead.
        if(statusOverflowAtStop) PipelineImpl::allowOutputOverflow(status);
        status.send(message);
    } catch(const std::exception&) {
    }
}

std::filesystem::path RecordVideo::getRecordMetadataFile() const {
    if(resolved.ready) return resolved.recordMetadataFile;
    return properties.recordMetadataFile;
}
std::filesystem::path RecordVideo::getRecordVideoFile() const {
    if(resolved.ready) return resolved.recordVideoFile;
    return properties.recordVideoFile;
}
RecordVideo::CompressionLevel RecordVideo::getCompressionLevel() const {
    if(resolved.ready) return resolved.compression;
    return compressionFrom(properties.compressionLevel);
}
RecordVideo& RecordVideo::setRecordMetadataFile(const std::filesystem::path& recordFile) {
    properties.recordMetadataFile = recordFile.string();
    properties.recordMetadataFileSet = true;
    return *this;
}
RecordVideo& RecordVideo::setRecordVideoFile(const std::filesystem::path& recordFile) {
    properties.recordVideoFile = recordFile.string();
    properties.recordVideoFileSet = true;
    return *this;
}
RecordVideo& RecordVideo::setCompressionLevel(CompressionLevel compressionLevel) {
    properties.compressionLevel = static_cast<std::int32_t>(compressionLevel);
    return *this;
}
RecordVideo& RecordVideo::setFps(unsigned int fps) {
    properties.fps = static_cast<float>(fps);
    properties.fpsSet = true;
    return *this;
}
RecordVideo& RecordVideo::setStreamFps(float fps) {
    properties.fps = fps;
    properties.fpsSet = true;
    return *this;
}
RecordVideo& RecordVideo::setFormat(RecordFormat format) {
    properties.format = static_cast<std::int32_t>(format);
    return *this;
}
RecordVideo& RecordVideo::setRecordingName(const std::string& name) {
    properties.recordingName = name;
    properties.recordingNameSet = true;
    return *this;
}
RecordVideo& RecordVideo::setOutputDirectory(const std::filesystem::path& path) {
    properties.outputDirectory = path.string();
    properties.outputDirectorySet = true;
    return *this;
}
RecordVideo& RecordVideo::setStreamName(const std::string& name) {
    properties.streamName = name;
    properties.streamNameSet = true;
    return *this;
}
RecordVideo& RecordVideo::setWaitForTrigger(bool wait) {
    properties.waitForTrigger = wait;
    return *this;
}
RecordVideo& RecordVideo::setPreTriggerFrames(std::int32_t frames) {
    properties.preTriggerFrames = frames;
    return *this;
}
RecordVideo& RecordVideo::setMaxPreTriggerBytes(std::uint64_t bytes) {
    properties.maxPreTriggerBytes = bytes;
    return *this;
}
RecordVideo& RecordVideo::setTransferToHost(bool transfer) {
    properties.transferToHost = transfer;
    properties.transferToHostSet = true;
    return *this;
}
RecordVideo& RecordVideo::setKeepOnDevice(bool keep) {
    properties.keepOnDevice = keep;
    properties.keepOnDeviceSet = true;
    return *this;
}
RecordVideo& RecordVideo::setRunOnHost(bool runOnHost) {
    properties.runOnHostMode = runOnHost ? 1 : 2;
    return *this;
}
RecordFormat RecordVideo::getFormat() const {
    if(resolved.ready) return resolved.format;
    return properties.format == static_cast<std::int32_t>(RecordFormat::RAW_FRAMES) ? RecordFormat::RAW_FRAMES : RecordFormat::VIDEO;
}
std::string RecordVideo::getRecordingName() const {
    if(resolved.ready) return resolved.recordingName;
    return properties.recordingName;
}
std::filesystem::path RecordVideo::getOutputDirectory() const {
    if(resolved.ready) return resolved.outputDirectory;
    return properties.outputDirectory;
}
std::string RecordVideo::getStreamName() const {
    if(resolved.ready) return resolved.streamName;
    return properties.streamName;
}
float RecordVideo::getFps() const {
    if(resolved.ready) return resolved.fps;
    return properties.fps;
}
bool RecordVideo::getWaitForTrigger() const {
    if(resolved.ready) return resolved.waitForTrigger;
    return properties.waitForTrigger;
}
std::int32_t RecordVideo::getPreTriggerFrames() const {
    if(resolved.ready) return resolved.preTriggerFrames;
    return properties.preTriggerFrames;
}
std::uint64_t RecordVideo::getMaxPreTriggerBytes() const {
    if(resolved.ready) return resolved.maxPreTriggerBytes;
    return properties.maxPreTriggerBytes;
}
bool RecordVideo::getTransferToHost() const {
    if(resolved.ready) return resolved.transferToHost;
    return properties.transferToHost;
}
bool RecordVideo::getKeepOnDevice() const {
    if(resolved.ready) return resolved.keepOnDevice;
    return properties.keepOnDevice;
}
bool RecordVideo::isLegacyLayout() const {
    if(resolved.ready) return resolved.legacy;
    return properties.recordVideoFileSet || properties.recordMetadataFileSet;
}
std::optional<RecordStatus> RecordVideo::getStatus() const {
    std::lock_guard<std::mutex> lock(statusMutex);
    return lastStatus;
}

void RecordMetadataOnly::run() {
#ifdef DEPTHAI_ENABLE_PROTOBUF
    auto& logger = pimpl->logger;
    utility::ByteRecorder byteRecorder;

    DatatypeEnum streamType = DatatypeEnum::ADatatype;
    while(mainLoop()) {
        std::shared_ptr<dai::Buffer> msg = nullptr;
        {
            auto blockEvent = this->inputBlockEvent();
            msg = input.get<dai::Buffer>();
        }
        if(msg == nullptr) continue;
        if(streamType == DatatypeEnum::ADatatype) {
            if(std::dynamic_pointer_cast<ImgFrame>(msg) != nullptr) {
                streamType = DatatypeEnum::ImgFrame;
                byteRecorder.init<dai::proto::img_frame::ImgFrame>(recordFile.string(), compressionLevel, "img_frame");
            } else if(std::dynamic_pointer_cast<IMUData>(msg) != nullptr) {
                streamType = DatatypeEnum::IMUData;
                byteRecorder.init<dai::proto::imu_data::IMUData>(recordFile.string(), compressionLevel, "imu");
            } else if(std::dynamic_pointer_cast<EncodedFrame>(msg) != nullptr) {
                streamType = DatatypeEnum::EncodedFrame;
                byteRecorder.init<dai::proto::encoded_frame::EncodedFrame>(recordFile.string(), compressionLevel, "encoded_frame");
            } else if(std::dynamic_pointer_cast<PointCloudData>(msg) != nullptr) {
                streamType = DatatypeEnum::PointCloudData;
                byteRecorder.init<dai::proto::point_cloud_data::PointCloudData>(recordFile.string(), compressionLevel, "point_cloud");
            } else {
                throw std::runtime_error("RecordMetadataOnly node does not support this type of message");
            }
            if(logger) logger->trace("RecordMetadataOnly node detected stream type {}", (int)streamType);
        }
        auto serializable = std::dynamic_pointer_cast<ProtoSerializable>(msg);
        if(serializable == nullptr) {
            throw std::runtime_error("RecordMetadataOnly unsupported message type");
        }
        byteRecorder.write(serializable->serializeProto());
    }
#else
    throw std::runtime_error("RecordMetadataOnly of .mcap recordings requires protobuf support");
#endif
}

std::filesystem::path RecordMetadataOnly::getRecordFile() const {
    return recordFile;
}
RecordMetadataOnly::CompressionLevel RecordMetadataOnly::getCompressionLevel() const {
    return compressionLevel;
}
RecordMetadataOnly& RecordMetadataOnly::setRecordFile(const std::filesystem::path& recordFile) {
    this->recordFile = recordFile;
    return *this;
}
RecordMetadataOnly& RecordMetadataOnly::setCompressionLevel(CompressionLevel compressionLevel) {
    this->compressionLevel = compressionLevel;
    return *this;
}

}  // namespace node
}  // namespace dai
