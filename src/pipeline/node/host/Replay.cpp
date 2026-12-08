#include "depthai/pipeline/node/host/Replay.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/DatatypeEnum.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/ImgAnnotations.hpp"
#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/pipeline/datatype/RGBDData.hpp"
#include "depthai/pipeline/datatype/SegmentationMask.hpp"
#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
#include "depthai/utility/ReplayPlayback.hpp"
#include "depthai/xlink/XLinkConnection.hpp"
#include "nanorpc/core/exception.h"
#include "opencv/ReplayInternal.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ArchiveSession.hpp"
#include "utility/Environment.hpp"
#include "utility/Platform.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/ReplayPacing.hpp"

#ifdef DEPTHAI_ENABLE_PROTOBUF
    #include <google/protobuf/message.h>

    #include "depthai/schemas/EncodedFrame.pb.h"
    #include "depthai/schemas/IMUData.pb.h"
    #include "depthai/schemas/ImageAnnotations.pb.h"
    #include "depthai/schemas/ImgDetections.pb.h"
    #include "depthai/schemas/ImgFrame.pb.h"
    #include "depthai/schemas/NNData.pb.h"
    #include "depthai/schemas/PointCloudData.pb.h"
    #include "depthai/schemas/RGBDData.pb.h"
    #include "depthai/schemas/SegmentationMask.pb.h"
    #include "depthai/schemas/SpatialImgDetections.pb.h"
    #include "utility/ProtoSerialize.hpp"
#endif

namespace dai {
namespace node {

namespace {

using Steady = std::chrono::steady_clock;
using SteadyTime = Steady::time_point;

// One lease per pipeline. The clock starts when the first prepared node enters run().
struct PipelineLease {
    std::uint64_t token = 0;
    std::size_t holders = 0;
    Steady::duration maxSpan{};
    std::int64_t maxSeqStride = 0;
    bool started = false;
    SteadyTime startedAt{};
    int stopPending = 0;
    // A host run has left. The next noteLoopStart begins a new clock instead of keeping this one.
    bool restartClock = false;
};

std::mutex gLeaseMutex;
std::uint64_t gNextLeaseToken = 1;
std::map<const void*, PipelineLease> gLeases;

std::uint64_t acquireToken(const void* key) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    auto found = gLeases.find(key);
    if(found != gLeases.end()) {
        ++found->second.holders;
        return found->second.token;
    }
    if(gNextLeaseToken == 0) throw std::runtime_error("Replay pipeline token overflow");
    const auto token = gNextLeaseToken++;
    gLeases.emplace(key, PipelineLease{token, 1});
    return token;
}

void releaseToken(const void* key) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found != gLeases.end() && --found->second.holders == 0) gLeases.erase(found);
}

#ifdef DEPTHAI_ENABLE_PROTOBUF
// Nodes that play once and stop the pipeline share this count. The last one to finish stops it.
void joinPipelineStop(const void* key) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return;
    ++found->second.stopPending;
}

bool leavePipelineStop(const void* key) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return true;
    if(found->second.stopPending > 0) --found->second.stopPending;
    return found->second.stopPending == 0;
}
#endif

void registerLoopSpan(const void* key, Steady::duration span, std::int64_t seqStride) {
    if(seqStride < 1) seqStride = 1;
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return;
    if(span > found->second.maxSpan) found->second.maxSpan = span;
    if(seqStride > found->second.maxSeqStride) found->second.maxSeqStride = seqStride;
}

void markLoopClockForRestart(const void* key) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return;
    found->second.restartClock = true;
}

void noteLoopStart(const void* key) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return;
    if(found->second.restartClock) {
        found->second.restartClock = false;
        found->second.started = false;
    }
    if(found->second.started) return;
    found->second.started = true;
    found->second.startedAt = Steady::now();
}

// loopIndex, shared span, sequence stride. The span is the longest one registered for this pipeline.
// The index follows the steady clock, and it does not move past the pass this node is sending.
// The sender waits until that pass has started, so a shorter stream does not emit the next copy early.
std::tuple<std::int64_t, Steady::duration, std::int64_t> loopShiftFor(const void* key, std::int64_t playedPass) {
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return {0, Steady::duration::zero(), 1};
    const auto& lease = found->second;
    auto seqStride = lease.maxSeqStride > 0 ? lease.maxSeqStride : std::int64_t{1};
    if(!lease.started || lease.maxSpan <= Steady::duration::zero()) return {0, lease.maxSpan, seqStride};
    const auto elapsed = Steady::now() - lease.startedAt;
    if(elapsed <= Steady::duration::zero()) return {0, lease.maxSpan, seqStride};
    const auto elapsedIndex = static_cast<std::int64_t>(elapsed / lease.maxSpan);
    if(playedPass < 0) playedPass = 0;
    return {std::min(elapsedIndex, playedPass), lease.maxSpan, seqStride};
}

// Steady time when playedPass may be sent. Empty once that time has passed, or when this pipeline has no span.
std::optional<SteadyTime> loopNotBefore(const void* key, std::int64_t playedPass) {
    if(playedPass <= 0) return std::nullopt;
    std::lock_guard<std::mutex> lock(gLeaseMutex);
    const auto found = gLeases.find(key);
    if(found == gLeases.end()) return std::nullopt;
    const auto& lease = found->second;
    if(!lease.started || lease.maxSpan <= Steady::duration::zero()) return std::nullopt;
    const auto elapsed = Steady::now() - lease.startedAt;
    if(elapsed > Steady::duration::zero()) {
        const auto elapsedIndex = static_cast<std::int64_t>(elapsed / lease.maxSpan);
        if(elapsedIndex >= playedPass) return std::nullopt;
    }
    return lease.startedAt + lease.maxSpan * playedPass;
}

std::int64_t playedPass(int sent, int count) {
    if(count <= 0 || sent <= 0) return 0;
    return static_cast<std::int64_t>(sent) / count;
}

bool deviceIsRvc4(const DeviceNode& node) {
    const auto device = node.getDevice();
    if(!device) return false;
    try {
        return device->getPlatform() == Platform::RVC4;
    } catch(const std::exception&) {
        return false;
    }
}

bool fpsIsSentinel(bool fpsSet, float fps) {
    // 1000 paces at 1 ms, but pass-boundary timestamps keep the recorded mean. Only exactly 1000 is that sentinel.
    return !fpsSet || !(fps > 0.f);
}

struct FileSnap {
    std::filesystem::path path;
    std::uintmax_t size = 0;
    std::filesystem::file_time_type mtime{};
};

FileSnap snapOf(const std::filesystem::path& path) {
    FileSnap snap;
    snap.path = path;
    snap.size = std::filesystem::file_size(path);
    snap.mtime = std::filesystem::last_write_time(path);
    return snap;
}

void checkSnap(const FileSnap& snap) {
    std::error_code error;
    const auto size = std::filesystem::file_size(snap.path, error);
    const auto mtime = std::filesystem::last_write_time(snap.path, error);
    if(error || size != snap.size || mtime != snap.mtime) {
        throw std::runtime_error("ReplayVideo frame changed during replay: " + snap.path.string());
    }
}

void checkSnaps(const std::vector<FileSnap>& snaps) {
    for(const auto& snap : snaps) checkSnap(snap);
}

void checkCurrentSnap(const std::vector<FileSnap>& snaps, int index) {
    if(snaps.empty()) return;
    if(snaps.size() == 1) {
        checkSnap(snaps.front());
        return;
    }
    if(index < 0 || index >= static_cast<int>(snaps.size())) return;
    checkSnap(snaps[static_cast<std::size_t>(index)]);
}

bool archiveNameEscapes(const char* name) {
    if(name == nullptr || name[0] == '\0') return true;
    const std::filesystem::path path(name);
    if(path.is_absolute() || path.has_root_name()) return true;
    for(const auto& part : path) {
        if(part == "..") return true;
    }
    return false;
}

void rejectEscapingArchiveLinks(const std::filesystem::path& archive) {
    utility::ArchiveSession session(archive, "ReplayVideo archive");
    session.forEachEntry([&](struct archive_entry* entry) {
        const char* link = archive_entry_symlink(entry);
        if(link == nullptr) link = archive_entry_hardlink(entry);
        if(link != nullptr && archiveNameEscapes(link)) {
            const char* name = archive_entry_pathname(entry);
            const std::string member = name == nullptr ? std::string(link) : std::string(name);
            throw std::runtime_error("ReplayVideo archive entry escapes: " + member);
        }
    });
}

struct RecordedTiming {
    bool present = false;
    std::int64_t sequence = 0;
    SteadyTime timestamp{};
    SteadyTime timestampDevice{};
    std::optional<std::chrono::system_clock::time_point> timestampSystem;
};

void logLines(const std::shared_ptr<spdlog::async_logger>& logger, const std::vector<std::string>& lines) {
    if(!logger) return;
    for(const auto& line : lines) logger->info("{}", line);
}

void logProgress(
    const std::shared_ptr<spdlog::async_logger>& logger, const std::string& kind, const std::string& hash, std::uint64_t done, std::uint64_t total) {
    if(!logger || total == 0) return;
    // Upload progress stays at warning so a long transfer is visible when info is hidden.
    if(kind == "upload") {
        logger->warn("Replay {} {} {}/{} {}", kind, hash, done, total, "bytes");
        return;
    }
    logger->info("Replay {} {} {}/{} {}", kind, hash, done, total, "frames");
}

void logUploadBoundaries(
    const std::shared_ptr<spdlog::async_logger>& logger, const std::string& hash, std::uint64_t done, std::uint64_t total, int& lastBucket) {
    if(total == 0) return;
    const int bucket = static_cast<int>((done * 100) / total) / 10 * 10;
    while(lastBucket + 10 <= bucket) {
        lastBucket += 10;
        logProgress(logger, "upload", hash, lastBucket >= 100 ? total : done, total);
    }
}

}  // namespace

struct ReplayRuntime {
    std::uint64_t nodeId = 0;
    std::uint64_t token = 0;
    const void* pipelineKey = nullptr;
    bool persistent = false;
    bool onHost = true;
    bool loop = true;
    bool stopAtEnd = true;
    bool stopJoined = false;
    bool fpsSet = false;
    float fps = 0.f;
    bool released = false;
    std::vector<std::string> cacheKeys;
    std::shared_ptr<Device> device;

    bool video = false;
    replay::ListedSource listed;
    replay::FrameReader reader;
    bool usePredecoded = false;
    std::filesystem::path predecodedDir;
    ImgFrame::Type outType = ImgFrame::Type::YUV420p;
    int outW = 0;
    int outH = 0;
    bool passthrough = false;
    bool recorded = false;
    int count = 0;
    std::int64_t seqFirst = 0;
    std::int64_t seqLast = 0;
    SteadyTime deviceFirst{};
    SteadyTime deviceLast{};
    Steady::duration nominal{};
    bool loopJoined = false;
    std::vector<std::shared_ptr<ImgFrame>> metadata;
    std::string metadataWarning;
    std::vector<FileSnap> snaps;
    std::filesystem::path mcapPath;
};

namespace {

#ifdef DEPTHAI_ENABLE_PROTOBUF
void armPipelineStop(ReplayRuntime& runtime) {
    if(runtime.stopJoined || !runtime.onHost || runtime.loop || !runtime.stopAtEnd) return;
    joinPipelineStop(runtime.pipelineKey);
    runtime.stopJoined = true;
}

void abandonPipelineStop(ReplayRuntime& runtime) {
    if(!runtime.stopJoined) return;
    runtime.stopJoined = false;
    leavePipelineStop(runtime.pipelineKey);
}

bool finishPipelineStop(ReplayRuntime& runtime, bool natural) {
    if(!runtime.stopJoined) return natural && runtime.stopAtEnd && !runtime.loop;
    runtime.stopJoined = false;
    return natural && leavePipelineStop(runtime.pipelineKey);
}

std::shared_ptr<Buffer> getMessage(const std::shared_ptr<google::protobuf::Message> metadata, DatatypeEnum datatype) {
    switch(datatype) {
        case DatatypeEnum::ImgFrame: {
            auto imgFrame = std::make_shared<ImgFrame>();
            utility::setProtoMessage(*imgFrame, metadata.get(), false);
            return imgFrame;
        }
        case DatatypeEnum::EncodedFrame: {
            auto encFrame = std::make_shared<EncodedFrame>();
            utility::setProtoMessage(*encFrame, metadata.get(), false);
            return encFrame;
        }
        case DatatypeEnum::NNData: {
            auto nnData = std::make_shared<NNData>();
            utility::setProtoMessage(*nnData, metadata.get(), false);
            return nnData;
        }
        case DatatypeEnum::IMUData: {
            auto imuData = std::make_shared<IMUData>();
            utility::setProtoMessage(*imuData, metadata.get(), false);
            return imuData;
        }
        case DatatypeEnum::PointCloudData: {
            auto pclData = std::make_shared<PointCloudData>();
            utility::setProtoMessage(*pclData, metadata.get(), false);
            return pclData;
        }
        case DatatypeEnum::ImgAnnotations: {
            auto annotations = std::make_shared<ImgAnnotations>();
            utility::setProtoMessage(*annotations, metadata.get(), false);
            return annotations;
        }
        case DatatypeEnum::ImgDetections: {
            auto detections = std::make_shared<ImgDetections>();
            utility::setProtoMessage(*detections, metadata.get(), false);
            return detections;
        }
        case DatatypeEnum::SpatialImgDetections: {
            auto detections = std::make_shared<SpatialImgDetections>();
            utility::setProtoMessage(*detections, metadata.get(), false);
            return detections;
        }
        case DatatypeEnum::SegmentationMask: {
            auto mask = std::make_shared<SegmentationMask>();
            utility::setProtoMessage(*mask, metadata.get(), false);
            return mask;
        }
        case DatatypeEnum::RGBDData: {
            auto rgbdData = std::make_shared<RGBDData>();
            utility::setProtoMessage(*rgbdData, metadata.get(), false);
            return rgbdData;
        }
        case DatatypeEnum::ADatatype:
        case DatatypeEnum::Buffer:
        case DatatypeEnum::Transformable:
        case DatatypeEnum::ImageManipConfig:
        case DatatypeEnum::CameraControl:
        case DatatypeEnum::SystemInformation:
        case DatatypeEnum::SystemInformationRVC4:
        case DatatypeEnum::SpatialLocationCalculatorConfig:
        case DatatypeEnum::DetectionParserConfig:
        case DatatypeEnum::SegmentationParserConfig:
        case DatatypeEnum::SpatialLocationCalculatorData:
        case DatatypeEnum::EdgeDetectorConfig:
        case DatatypeEnum::AprilTagConfig:
        case DatatypeEnum::AprilTags:
        case DatatypeEnum::Tracklets:
        case DatatypeEnum::StereoDepthConfig:
        case DatatypeEnum::GPUStereoConfig:
        case DatatypeEnum::FeatureTrackerConfig:
        case DatatypeEnum::GateControl:
        case DatatypeEnum::ThermalConfig:
        case DatatypeEnum::ToFConfig:
        case DatatypeEnum::TrackedFeatures:
        case DatatypeEnum::BenchmarkReport:
        case DatatypeEnum::MessageGroup:
        case DatatypeEnum::MapData:
        case DatatypeEnum::TransformData:
        case DatatypeEnum::Odometry:
        case DatatypeEnum::PointCloudConfig:
        case DatatypeEnum::ImageAlignConfig:
        case DatatypeEnum::AlignConfig:
        case DatatypeEnum::ImageFiltersConfig:
        case DatatypeEnum::ToFDepthConfidenceFilterConfig:
        case DatatypeEnum::ObjectTrackerConfig:
        case DatatypeEnum::DynamicCalibrationControl:
        case DatatypeEnum::DynamicCalibrationResult:
        case DatatypeEnum::MultiDeviceCalibrationControl:
        case DatatypeEnum::MultiDeviceCalibrationResult:
        case DatatypeEnum::AutoCalibrationConfig:
        case DatatypeEnum::AutoCalibrationResult:
        case DatatypeEnum::CalibrationQuality:
        case DatatypeEnum::CalibrationMetrics:
        case DatatypeEnum::CoverageData:
        case DatatypeEnum::PipelineEvent:
        case DatatypeEnum::PipelineState:
        case DatatypeEnum::PipelineEventAggregationConfig:
        case DatatypeEnum::NeuralDepthConfig:
        case DatatypeEnum::VppConfig:
        case DatatypeEnum::PacketizedData:
        case DatatypeEnum::ImgDetectionsFilterConfig:
        case DatatypeEnum::Classifications:
        case DatatypeEnum::Keypoints:
        case DatatypeEnum::Clusters:
        case DatatypeEnum::Map2D:
        case DatatypeEnum::Lines:
        case DatatypeEnum::Predictions:
        case DatatypeEnum::FastSAMParserConfig:
        case DatatypeEnum::HRNetParserConfig:
        case DatatypeEnum::MLSDParserConfig:
        case DatatypeEnum::MPPalmDetectionParserConfig:
        case DatatypeEnum::PPTextDetectionParserConfig:
        case DatatypeEnum::RFDETRParserConfig:
        case DatatypeEnum::SCRFDParserConfig:
        case DatatypeEnum::SuperAnimalParserConfig:
        case DatatypeEnum::YuNetParserConfig:
        case DatatypeEnum::ClassificationSequenceParserConfig:
        case DatatypeEnum::MapOutputParserConfig:
        case DatatypeEnum::XFeatMonoParserConfig:
        case DatatypeEnum::XFeatStereoParserConfig:
        case DatatypeEnum::RecordControl:
        case DatatypeEnum::RecordStatus:
        case DatatypeEnum::COUNT:
            break;
    }
    throw std::runtime_error("Cannot replay message type: " + std::to_string(static_cast<int>(datatype)));
}

std::shared_ptr<google::protobuf::Message> getProtoMessage(utility::BytePlayer& bytePlayer, DatatypeEnum datatype) {
    switch(datatype) {
        case DatatypeEnum::ImgFrame: {
            auto msg = bytePlayer.next<proto::img_frame::ImgFrame>();
            if(msg.has_value()) return std::make_shared<proto::img_frame::ImgFrame>(msg.value());
            break;
        }
        case DatatypeEnum::IMUData: {
            auto msg = bytePlayer.next<proto::imu_data::IMUData>();
            if(msg.has_value()) return std::make_shared<proto::imu_data::IMUData>(msg.value());
            break;
        }
        case DatatypeEnum::EncodedFrame: {
            auto msg = bytePlayer.next<proto::encoded_frame::EncodedFrame>();
            if(msg.has_value()) return std::make_shared<proto::encoded_frame::EncodedFrame>(msg.value());
            break;
        }
        case DatatypeEnum::NNData: {
            auto msg = bytePlayer.next<proto::nn_data::NNData>();
            if(msg.has_value()) return std::make_shared<proto::nn_data::NNData>(msg.value());
            break;
        }
        case DatatypeEnum::PointCloudData: {
            auto msg = bytePlayer.next<proto::point_cloud_data::PointCloudData>();
            if(msg.has_value()) return std::make_shared<proto::point_cloud_data::PointCloudData>(msg.value());
            break;
        }
        case DatatypeEnum::ImgAnnotations: {
            auto msg = bytePlayer.next<proto::image_annotations::ImageAnnotations>();
            if(msg.has_value()) return std::make_shared<proto::image_annotations::ImageAnnotations>(msg.value());
            break;
        }
        case DatatypeEnum::ImgDetections: {
            auto msg = bytePlayer.next<proto::img_detections::ImgDetections>();
            if(msg.has_value()) return std::make_shared<proto::img_detections::ImgDetections>(msg.value());
            break;
        }
        case DatatypeEnum::SpatialImgDetections: {
            auto msg = bytePlayer.next<proto::spatial_img_detections::SpatialImgDetections>();
            if(msg.has_value()) return std::make_shared<proto::spatial_img_detections::SpatialImgDetections>(msg.value());
            break;
        }
        case DatatypeEnum::SegmentationMask: {
            auto msg = bytePlayer.next<proto::segmentation_mask::SegmentationMask>();
            if(msg.has_value()) return std::make_shared<proto::segmentation_mask::SegmentationMask>(msg.value());
            break;
        }
        case DatatypeEnum::RGBDData: {
            auto msg = bytePlayer.next<proto::rgbd_data::RGBDData>();
            if(msg.has_value()) return std::make_shared<proto::rgbd_data::RGBDData>(msg.value());
            break;
        }
        case DatatypeEnum::ADatatype:
        case DatatypeEnum::Buffer:
        case DatatypeEnum::Transformable:
        case DatatypeEnum::ImageManipConfig:
        case DatatypeEnum::CameraControl:
        case DatatypeEnum::SystemInformation:
        case DatatypeEnum::SystemInformationRVC4:
        case DatatypeEnum::SpatialLocationCalculatorConfig:
        case DatatypeEnum::DetectionParserConfig:
        case DatatypeEnum::SegmentationParserConfig:
        case DatatypeEnum::SpatialLocationCalculatorData:
        case DatatypeEnum::EdgeDetectorConfig:
        case DatatypeEnum::GateControl:
        case DatatypeEnum::AprilTagConfig:
        case DatatypeEnum::AprilTags:
        case DatatypeEnum::Tracklets:
        case DatatypeEnum::StereoDepthConfig:
        case DatatypeEnum::GPUStereoConfig:
        case DatatypeEnum::FeatureTrackerConfig:
        case DatatypeEnum::ThermalConfig:
        case DatatypeEnum::ToFConfig:
        case DatatypeEnum::TrackedFeatures:
        case DatatypeEnum::BenchmarkReport:
        case DatatypeEnum::MessageGroup:
        case DatatypeEnum::MapData:
        case DatatypeEnum::TransformData:
        case DatatypeEnum::Odometry:
        case DatatypeEnum::PointCloudConfig:
        case DatatypeEnum::ImageAlignConfig:
        case DatatypeEnum::AlignConfig:
        case DatatypeEnum::ImageFiltersConfig:
        case DatatypeEnum::ToFDepthConfidenceFilterConfig:
        case DatatypeEnum::ObjectTrackerConfig:
        case DatatypeEnum::DynamicCalibrationControl:
        case DatatypeEnum::DynamicCalibrationResult:
        case DatatypeEnum::MultiDeviceCalibrationControl:
        case DatatypeEnum::MultiDeviceCalibrationResult:
        case DatatypeEnum::AutoCalibrationConfig:
        case DatatypeEnum::AutoCalibrationResult:
        case DatatypeEnum::CalibrationQuality:
        case DatatypeEnum::CalibrationMetrics:
        case DatatypeEnum::CoverageData:
        case DatatypeEnum::PipelineEvent:
        case DatatypeEnum::PipelineState:
        case DatatypeEnum::PipelineEventAggregationConfig:
        case DatatypeEnum::NeuralDepthConfig:
        case DatatypeEnum::VppConfig:
        case DatatypeEnum::PacketizedData:
        case DatatypeEnum::ImgDetectionsFilterConfig:
        case DatatypeEnum::Classifications:
        case DatatypeEnum::Keypoints:
        case DatatypeEnum::Clusters:
        case DatatypeEnum::Map2D:
        case DatatypeEnum::Lines:
        case DatatypeEnum::Predictions:
        case DatatypeEnum::FastSAMParserConfig:
        case DatatypeEnum::HRNetParserConfig:
        case DatatypeEnum::MLSDParserConfig:
        case DatatypeEnum::MPPalmDetectionParserConfig:
        case DatatypeEnum::PPTextDetectionParserConfig:
        case DatatypeEnum::RFDETRParserConfig:
        case DatatypeEnum::SCRFDParserConfig:
        case DatatypeEnum::SuperAnimalParserConfig:
        case DatatypeEnum::YuNetParserConfig:
        case DatatypeEnum::ClassificationSequenceParserConfig:
        case DatatypeEnum::MapOutputParserConfig:
        case DatatypeEnum::XFeatMonoParserConfig:
        case DatatypeEnum::XFeatStereoParserConfig:
        case DatatypeEnum::RecordControl:
        case DatatypeEnum::RecordStatus:
        case DatatypeEnum::COUNT:
            throw std::runtime_error("Cannot replay message type: " + std::to_string(static_cast<int>(datatype)));
    }
    return {};
}
#endif

void offsetRGBDChildFrameMetadata(const std::shared_ptr<Buffer>& buffer,
                                  std::int64_t sequenceNumOffset,
                                  Steady::duration timestampOffset,
                                  Steady::duration deviceTimestampOffset) {
    auto rgbdData = std::dynamic_pointer_cast<RGBDData>(buffer);
    if(rgbdData == nullptr) return;
    const auto offsetFrameMetadata = [&](const std::optional<RGBDData::FrameVariant>& frame) {
        if(!frame.has_value()) return;
        std::visit(
            [&](const auto& typedFrame) {
                if(typedFrame == nullptr) return;
                typedFrame->setSequenceNum(typedFrame->getSequenceNum() + sequenceNumOffset);
                typedFrame->setTimestamp(typedFrame->getTimestamp() + timestampOffset);
                typedFrame->setTimestampDevice(typedFrame->getTimestampDevice() + deviceTimestampOffset);
                if(typedFrame->getTimestampSystem().has_value()) {
                    const auto shifted =
                        *typedFrame->getTimestampSystem() + std::chrono::duration_cast<std::chrono::system_clock::duration>(deviceTimestampOffset);
                    typedFrame->setTimestampSystem(shifted);
                }
            },
            frame.value());
    };
    offsetFrameMetadata(rgbdData->getRGBFrame());
    offsetFrameMetadata(rgbdData->getDepthFrame());
}

std::string uploadFile(Device& device, const std::shared_ptr<spdlog::async_logger>& logger, const std::filesystem::path& file, const std::string& hash) {
    const auto total = static_cast<std::uint64_t>(std::filesystem::file_size(file));
    std::tuple<bool, std::string, std::uint64_t> prepared;
    bool legacy = false;
    try {
        prepared = device.replayCachePrepareFile(hash, total);
    } catch(const nanorpc::core::exception::logic& error) {
        const std::string message = error.what();
        if(message.find("Function not found.") == std::string::npos || message.find("(replayCachePrepareFile)") == std::string::npos) throw;
        // Older firmware still supports file replay through the original RPCs.
        legacy = true;
        prepared = device.replayCacheQuery(hash);
        if(!std::get<0>(prepared)) device.replayCacheBegin(hash, total);
    }
    bool completed = std::get<0>(prepared);
    try {
        if(completed) {
            if(logger) logger->info("Replay cache hit {}", hash);
            return std::get<1>(prepared);
        }
        std::ifstream input(file, std::ios::binary);
        if(!input) throw std::runtime_error("ReplayVideo source cannot be read: " + file.string());
        std::uint64_t offset = 0;
        int lastBucket = 0;
        std::vector<std::uint8_t> chunk(static_cast<std::size_t>(replay::kUploadChunk));
        while(input) {
            input.read(reinterpret_cast<char*>(chunk.data()), static_cast<std::streamsize>(chunk.size()));
            const auto count = input.gcount();
            if(count <= 0) break;
            std::vector<std::uint8_t> bytes(chunk.begin(), chunk.begin() + count);
            device.replayCacheWrite(hash, offset, bytes);
            offset += static_cast<std::uint64_t>(count);
            logUploadBoundaries(logger, hash, offset, total, lastBucket);
        }
        if(input.bad() || offset != total) throw std::runtime_error("ReplayVideo source changed: " + file.string());
        device.replayCacheCommit(hash);
        completed = true;
        logUploadBoundaries(logger, hash, total, total, lastBucket);
    } catch(...) {
        try {
            if(completed && !legacy)
                device.replayCacheRelease({hash});
            else
                device.replayCacheAbort(hash);
        } catch(const std::exception&) {
        }
        throw;
    }
    if(logger) logger->info("Replay cache upload {} {} bytes", hash, total);
    if(!legacy) return std::get<1>(prepared);
    const auto committed = device.replayCacheQuery(hash);
    if(std::get<0>(committed) && !std::get<1>(committed).empty()) return std::get<1>(committed);
    return "/data/depthai/replay_cache/" + hash;
}

void checkDirectoryClosed(const std::filesystem::path& directory) {
    // The open-recording marker is rejected before any upload. Frame bytes are not parsed
    // here: a bad .dai still uploads, and the device content check fails afterwards.
    std::string stream;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto filename = entry.path().filename().string();
        if(filename.empty() || filename.front() == '.') continue;
        auto extension = entry.path().extension().string();
        std::transform(
            extension.begin(), extension.end(), extension.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
        if(extension != ".dai") continue;
        const auto stem = entry.path().stem().string();
        const auto split = stem.rfind('_');
        if(split == std::string::npos || split == 0) continue;
        stream = stem.substr(0, split);
        break;
    }
    if(stream.empty()) return;
    for(const auto& dir : {directory, directory.parent_path()}) {
        const auto marker = dir / (".dai_closed_" + stream);
        if(!std::filesystem::exists(marker)) continue;
        std::ifstream input(marker);
        std::string text;
        std::getline(input, text);
        while(!text.empty() && (text.back() == '\r' || text.back() == ' ')) text.pop_back();
        if(text == "open") throw std::runtime_error("ReplayVideo recording is still open: " + marker.string());
    }
}

void checkRecordingClosed(const replay::ListedSource& source) {
    if(source.kind != replay::ListedSource::Kind::Frames || !source.dai) return;
    for(const auto& directory : {source.path, source.path.parent_path()}) {
        const auto marker = directory / (".dai_closed_" + source.stream);
        if(!std::filesystem::exists(marker)) continue;
        std::ifstream input(marker);
        std::string text;
        std::getline(input, text);
        while(!text.empty() && (text.back() == '\r' || text.back() == ' ')) text.pop_back();
        if(text == "open") throw std::runtime_error("ReplayVideo recording is still open: " + marker.string());
    }
}

std::pair<std::string, std::string> uploadDirectory(Device& device,
                                                    const std::shared_ptr<spdlog::async_logger>& logger,
                                                    const std::filesystem::path& directory) {
    // Keep the flat directory layout and its TR-1 hash, including automatic
    // metadata sidecars. A tar would have a different hash and cache size.
    std::map<std::string, std::uint64_t> files;
    std::uint64_t total = 0;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        const auto name = entry.path().filename().string();
        if(name.empty() || name.front() == '.') continue;
        if(entry.is_symlink()) throw std::runtime_error("ReplayVideo directory contains a symbolic link: " + entry.path().string());
        if(!entry.is_regular_file()) continue;
        const auto size = static_cast<std::uint64_t>(entry.file_size());
        if(size > std::numeric_limits<std::uint64_t>::max() - total) throw std::runtime_error("ReplayVideo directory size overflow");
        total += size;
        files.emplace(name, size);
    }
    checkDirectoryClosed(directory);
    const auto hash = replay::sha256OfDirectory(directory);
    const auto prepared = device.replayCacheBeginDirectory(hash, files);
    bool completed = std::get<0>(prepared);
    try {
        if(completed) {
            if(logger) logger->info("Replay cache hit {}", hash);
            return {hash, std::get<1>(prepared)};
        }
        std::uint64_t done = 0;
        int lastBucket = 0;
        std::vector<std::uint8_t> chunk(static_cast<std::size_t>(replay::kUploadChunk));
        for(const auto& file : files) {
            const auto path = directory / file.first;
            std::ifstream input(path, std::ios::binary);
            if(!input) throw std::runtime_error("ReplayVideo source cannot be read: " + path.string());
            std::uint64_t offset = 0;
            while(offset < file.second) {
                const auto count = std::min<std::uint64_t>(chunk.size(), file.second - offset);
                input.read(reinterpret_cast<char*>(chunk.data()), static_cast<std::streamsize>(count));
                if(input.gcount() != static_cast<std::streamsize>(count)) throw std::runtime_error("ReplayVideo source changed: " + path.string());
                const std::vector<std::uint8_t> bytes(chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(count));
                device.replayCacheWriteFile(hash, file.first, offset, bytes);
                offset += count;
                done += count;
                logUploadBoundaries(logger, hash, done, total, lastBucket);
            }
            if(input.peek() != std::char_traits<char>::eof() || input.bad()) throw std::runtime_error("ReplayVideo source changed: " + path.string());
        }
        device.replayCacheCommit(hash);
        completed = true;
    } catch(...) {
        try {
            if(completed)
                device.replayCacheRelease({hash});
            else
                device.replayCacheAbort(hash);
        } catch(const std::exception&) {
        }
        throw;
    }
    if(logger) logger->info("Replay cache upload {} {} bytes", hash, total);
    return {hash, std::get<1>(prepared)};
}

std::pair<std::string, std::string> uploadFilePair(Device& device,
                                                   const std::shared_ptr<spdlog::async_logger>& logger,
                                                   const std::filesystem::path& video,
                                                   const std::filesystem::path& metadata,
                                                   const std::string& hash) {
    std::map<std::string, std::uint64_t> files;
    const auto videoName = video.filename().string();
    const auto metadataName = metadata.filename().string();
    if(videoName == metadataName) throw std::runtime_error("ReplayVideo metadata file name matches the video");
    const auto videoBytes = static_cast<std::uint64_t>(std::filesystem::file_size(video));
    const auto metadataBytes = static_cast<std::uint64_t>(std::filesystem::file_size(metadata));
    if(metadataBytes > std::numeric_limits<std::uint64_t>::max() - videoBytes) throw std::runtime_error("ReplayVideo directory size overflow");
    files.emplace(videoName, videoBytes);
    files.emplace(metadataName, metadataBytes);
    const auto total = videoBytes + metadataBytes;
    const auto prepared = device.replayCacheBeginDirectory(hash, files);
    bool completed = std::get<0>(prepared);
    try {
        if(completed) {
            if(logger) logger->info("Replay cache hit {}", hash);
            return {hash, std::get<1>(prepared)};
        }
        std::uint64_t done = 0;
        int lastBucket = 0;
        std::vector<std::uint8_t> chunk(static_cast<std::size_t>(replay::kUploadChunk));
        for(const auto& file : {std::make_pair(video, videoName), std::make_pair(metadata, metadataName)}) {
            std::ifstream input(file.first, std::ios::binary);
            if(!input) throw std::runtime_error("ReplayVideo source cannot be read: " + file.first.string());
            const auto size = files.at(file.second);
            std::uint64_t offset = 0;
            while(offset < size) {
                const auto count = std::min<std::uint64_t>(chunk.size(), size - offset);
                input.read(reinterpret_cast<char*>(chunk.data()), static_cast<std::streamsize>(count));
                if(input.gcount() != static_cast<std::streamsize>(count)) throw std::runtime_error("ReplayVideo source changed: " + file.first.string());
                const std::vector<std::uint8_t> bytes(chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(count));
                device.replayCacheWriteFile(hash, file.second, offset, bytes);
                offset += count;
                done += count;
                logUploadBoundaries(logger, hash, done, total, lastBucket);
            }
        }
        device.replayCacheCommit(hash);
        completed = true;
    } catch(...) {
        try {
            if(completed)
                device.replayCacheRelease({hash});
            else
                device.replayCacheAbort(hash);
        } catch(const std::exception&) {
        }
        throw;
    }
    if(logger) logger->info("Replay cache upload {} {} bytes", hash, total);
    return {hash, std::get<1>(prepared)};
}

replay::CacheSlot acquireSlot(ReplayRuntime& runtime,
                              const std::shared_ptr<spdlog::async_logger>& logger,
                              const replay::CacheSlotRequest& request,
                              bool copyBytes) {
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    if(slot.hit) {
        logLines(logger, slot.logs);
        runtime.cacheKeys.push_back(request.key);
        return slot;
    }
    try {
        replay::commitCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    } catch(...) {
        replay::abortCacheEntry(request.key);
        throw;
    }
    runtime.cacheKeys.push_back(request.key);
    if(copyBytes && logger) logger->info("Replay cache upload {} {} bytes", request.sourceHash, request.sizeBytes);
    return slot;
}

std::filesystem::path automaticMetadata(const std::filesystem::path& sourcePath) {
    std::error_code error;
    if(std::filesystem::is_directory(sourcePath, error)) return replay::inspectReplaySource(sourcePath).autoMetadata;
    if(error) return {};
    auto extension = sourcePath.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    if(extension == ".mcap") return {};
    const auto metadata = sourcePath.parent_path() / (sourcePath.stem().string() + ".mcap");
    if(!std::filesystem::is_regular_file(metadata)) return {};
    return metadata;
}

void applyEnv(bool& persistent, bool persistentSet, std::int32_t& decodeMode, bool decodeModeSet, const char* nodeName) {
    if(!persistentSet) {
        const auto flag = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_PERSISTENT_UPLOAD", "", false);
        if(flag == "1" || flag == "true" || flag == "TRUE") persistent = true;
    }
    if(!decodeModeSet) {
        const auto mode = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_DECODE_MODE", "", false);
        if(mode.empty() || mode == "STREAM")
            decodeMode = 0;
        else if(mode == "PRE_DECODE")
            decodeMode = 1;
        else
            throw std::runtime_error(std::string(nodeName) + " decode mode is not supported: " + mode);
    }
}

void checkFps(float fps, bool fpsSet, const char* nodeName) {
    if(fpsSet && !std::isfinite(fps)) throw std::runtime_error(std::string(nodeName) + " fps is not a finite number");
    if(fpsSet && fps < 0.f) throw std::runtime_error(std::string(nodeName) + " fps must be 0 or more");
}

Steady::duration nominalOf(bool fpsSet, float fps, SteadyTime first, SteadyTime last, int count) {
    if(!fpsIsSentinel(fpsSet, fps)) return replay::playbackPeriod(fps);
    if(count >= 2) {
        const auto mean = (last - first) / (count - 1);
        if(mean.count() > 0) return mean;
    }
    return replay::playbackPeriod(30.0);
}

Steady::duration spanOf(const ReplayRuntime& runtime) {
    if(runtime.count < 2) return runtime.nominal;
    return (runtime.deviceLast - runtime.deviceFirst) + runtime.nominal;
}

std::int64_t seqStrideOf(const ReplayRuntime& runtime) {
    return std::max<std::int64_t>(runtime.seqLast - runtime.seqFirst + 1, 1);
}

// Idle gaps are skipped in the wait only. The timestamp keeps the recorded delta.
std::optional<Steady::duration> paceInterval(std::optional<Steady::duration> recorded, Steady::duration nominal) {
    if(!recorded.has_value()) return recorded;
    const auto raw = *recorded;
    if(raw > nominal && raw - nominal > nominal) return nominal;
    return recorded;
}

void applyRecorded(const std::shared_ptr<Buffer>& buffer, const ReplayRuntime& runtime, const RecordedTiming& recorded, std::int64_t playedPass) {
    const auto [loopIndex, span, seqStride] = loopShiftFor(runtime.pipelineKey, playedPass);
    const auto amount = span * loopIndex;
    const auto sequence = recorded.sequence + seqStride * loopIndex;
    const auto deviceOut = recorded.timestampDevice + amount;
    const auto originalSequence = buffer->getSequenceNum();
    const auto originalTimestamp = buffer->getTimestamp();
    const auto originalDevice = buffer->getTimestampDevice();
    buffer->setSequenceNum(sequence);
    buffer->setTimestamp(recorded.timestamp + amount);
    buffer->setTimestampDevice(deviceOut);
    if(recorded.timestampSystem.has_value()) {
        buffer->setTimestampSystem(*recorded.timestampSystem + std::chrono::duration_cast<std::chrono::system_clock::duration>(amount));
    } else {
        buffer->setTimestampSystem(std::nullopt);
    }
    offsetRGBDChildFrameMetadata(
        buffer, buffer->getSequenceNum() - originalSequence, buffer->getTimestamp() - originalTimestamp, buffer->getTimestampDevice() - originalDevice);
}

#ifdef DEPTHAI_ENABLE_PROTOBUF
struct McapScan {
    int count = 0;
    std::int64_t seqFirst = 0;
    std::int64_t seqLast = 0;
    SteadyTime deviceFirst{};
    SteadyTime deviceLast{};
    std::vector<std::shared_ptr<ImgFrame>> frames;
    DatatypeEnum datatype = DatatypeEnum::Buffer;
};

McapScan scanMcap(const std::filesystem::path& path, bool imgFramesOnly, const char* nodeName) {
    if(!std::filesystem::exists(path)) throw std::runtime_error(std::string(nodeName) + " metadata file is missing: " + path.string());
    utility::BytePlayer player;
    const auto schema = player.init(path.string());
    const auto datatype = utility::schemaNameToDatatype(schema);
    if(!utility::deserializationSupported(datatype)) throw std::runtime_error(std::string(nodeName) + " metadata type is not supported: " + schema);
    if(imgFramesOnly && datatype != DatatypeEnum::ImgFrame) {
        throw std::runtime_error(std::string(nodeName) + " metadata type is not ImgFrame: " + schema);
    }
    McapScan scan;
    scan.datatype = datatype;
    bool first = true;
    std::int64_t previousSeq = 0;
    SteadyTime previousDevice{};
    while(true) {
        auto proto = getProtoMessage(player, datatype);
        if(proto == nullptr) break;
        auto buffer = getMessage(proto, datatype);
        if(first) {
            scan.seqFirst = buffer->getSequenceNum();
            scan.deviceFirst = buffer->getTimestampDevice();
            first = false;
        } else {
            const auto sequence = buffer->getSequenceNum();
            if(sequence < previousSeq || sequence == previousSeq) {
                throw std::runtime_error(std::string(nodeName) + " sequence numbers do not increase: " + std::to_string(previousSeq) + " then "
                                         + std::to_string(sequence));
            }
            if(buffer->getTimestampDevice() < previousDevice) throw std::runtime_error(std::string(nodeName) + " timestamps decrease");
        }
        previousSeq = buffer->getSequenceNum();
        previousDevice = buffer->getTimestampDevice();
        scan.seqLast = previousSeq;
        scan.deviceLast = previousDevice;
        scan.count++;
        if(imgFramesOnly) scan.frames.push_back(std::dynamic_pointer_cast<ImgFrame>(buffer));
    }
    if(scan.count == 0) throw std::runtime_error(std::string(nodeName) + " metadata file is empty: " + path.string());
    return scan;
}

std::vector<std::shared_ptr<ImgFrame>> alignMetadata(const McapScan& scan, int frameCount, const std::vector<replay::ListedFrame>& frames) {
    if(scan.count < frameCount) {
        throw std::runtime_error("ReplayVideo metadata count " + std::to_string(scan.count) + " does not match frame count " + std::to_string(frameCount));
    }
    std::map<std::int64_t, int> bySequence;
    bool unique = true;
    bool anyNonZero = false;
    for(int index = 0; index < scan.count; index++) {
        const auto sequence = scan.frames[static_cast<std::size_t>(index)]->getSequenceNum();
        if(sequence != 0) anyNonZero = true;
        if(!bySequence.emplace(sequence, index).second) unique = false;
    }
    auto takeOrder = [&]() {
        std::vector<std::shared_ptr<ImgFrame>> aligned;
        aligned.reserve(static_cast<std::size_t>(frameCount));
        for(int index = 0; index < frameCount; index++) aligned.push_back(scan.frames[static_cast<std::size_t>(index)]);
        return aligned;
    };
    auto takeSequences = [&](const std::vector<std::int64_t>& sequences) {
        std::vector<std::shared_ptr<ImgFrame>> aligned;
        aligned.reserve(sequences.size());
        for(const auto sequence : sequences) aligned.push_back(scan.frames[static_cast<std::size_t>(bySequence.at(sequence))]);
        return aligned;
    };
    if(!frames.empty() && static_cast<int>(frames.size()) == frameCount) {
        bool allPresent = true;
        for(const auto& frame : frames) {
            if(bySequence.find(frame.sequence) == bySequence.end()) {
                allPresent = false;
                break;
            }
        }
        if(!allPresent) throw std::runtime_error("ReplayVideo metadata does not match the frames");
        std::vector<std::int64_t> sequences;
        sequences.reserve(frames.size());
        for(const auto& frame : frames) sequences.push_back(frame.sequence);
        return takeSequences(sequences);
    }
    if(frames.empty() && unique && anyNonZero) {
        bool indexed = true;
        for(int index = 0; index < frameCount; index++) {
            if(bySequence.find(index) == bySequence.end()) {
                indexed = false;
                break;
            }
        }
        if(indexed) {
            std::vector<std::int64_t> sequences(static_cast<std::size_t>(frameCount));
            for(int index = 0; index < frameCount; index++) sequences[static_cast<std::size_t>(index)] = index;
            return takeSequences(sequences);
        }
    }
    return takeOrder();
}
#endif

void noteDaiTiming(ReplayRuntime& runtime, const ImgFrame& frame, int index) {
    if(index == 0) {
        runtime.seqFirst = frame.getSequenceNum();
        runtime.deviceFirst = frame.getTimestampDevice();
        runtime.recorded = true;
    } else {
        if(frame.getSequenceNum() <= runtime.seqLast) throw std::runtime_error("ReplayVideo sequence numbers do not increase");
        if(frame.getTimestampDevice() < runtime.deviceLast) throw std::runtime_error("ReplayVideo timestamps decrease");
    }
    runtime.seqLast = frame.getSequenceNum();
    runtime.deviceLast = frame.getTimestampDevice();
}

std::shared_ptr<ImgFrame> frameFromPixels(const std::shared_ptr<ImgFrame>& raw, const ReplayRuntime& runtime, const std::shared_ptr<ImgFrame>& metadata) {
    const bool passthrough = runtime.passthrough || !replay::isReplayOutType(raw->getType());
    auto frame = passthrough ? raw : replay::convertPixels(raw, runtime.outType, runtime.outW, runtime.outH);
    if(metadata != nullptr) {
        frame->sourceFb = metadata->sourceFb;
        frame->cam = metadata->cam;
        frame->instanceNum = metadata->instanceNum;
        frame->category = metadata->category;
        frame->transformation = metadata->transformation;
    } else if(!passthrough && raw->sourceFb.width == 0) {
        frame->sourceFb = frame->fb;
    }
    if(!runtime.passthrough && (runtime.outW != runtime.listed.width || runtime.outH != runtime.listed.height) && runtime.listed.width > 0
       && runtime.listed.height > 0 && frame->transformation.getSize().first == static_cast<std::size_t>(runtime.listed.width)
       && frame->transformation.getSize().second == static_cast<std::size_t>(runtime.listed.height)) {
        frame->transformation.addScale(static_cast<float>(runtime.outW) / static_cast<float>(runtime.listed.width),
                                       static_cast<float>(runtime.outH) / static_cast<float>(runtime.listed.height));
    }
    if(!passthrough && frame->transformation.getSize().first == 0) {
        frame->transformation = ImgTransformation(static_cast<size_t>(frame->getWidth()), static_cast<size_t>(frame->getHeight()));
    }
    return frame;
}

RecordedTiming timingFrom(const ImgFrame& frame, const std::shared_ptr<ImgFrame>& metadata, bool useFrameTiming) {
    RecordedTiming timing;
    if(metadata != nullptr) {
        timing.present = true;
        timing.sequence = metadata->getSequenceNum();
        timing.timestamp = metadata->getTimestamp();
        timing.timestampDevice = metadata->getTimestampDevice();
        timing.timestampSystem = metadata->getTimestampSystem();
        return timing;
    }
    if(useFrameTiming) {
        timing.present = true;
        timing.sequence = frame.getSequenceNum();
        timing.timestamp = frame.getTimestamp();
        timing.timestampDevice = frame.getTimestampDevice();
        timing.timestampSystem = frame.getTimestampSystem();
    }
    return timing;
}

#ifdef DEPTHAI_ENABLE_PROTOBUF
struct MeasuredDecode {
    std::vector<std::shared_ptr<ImgFrame>> frames;
    std::uint64_t bytes = 0;
};

bool takeDecodedHit(ReplayRuntime& runtime, const std::shared_ptr<spdlog::async_logger>& logger, const replay::CacheSlotRequest& request) {
    bool cached = false;
    for(const auto& entry : replay::readHostCacheInfo().entries) {
        if(entry.key == request.key) {
            cached = true;
            break;
        }
    }
    if(!cached) return false;
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    if(!slot.hit) {
        replay::abortCacheEntry(request.key);
        return false;
    }
    logLines(logger, slot.logs);
    runtime.cacheKeys.push_back(request.key);
    runtime.usePredecoded = true;
    runtime.predecodedDir = slot.path;
    return true;
}

void readDecodedPass(ReplayRuntime& runtime, const std::filesystem::path& metadataPath, bool decodingToCache, MeasuredDecode& measured) {
    if(decodingToCache && runtime.count > 0) measured.frames.reserve(static_cast<std::size_t>(runtime.count));
    for(int index = 0; index < runtime.count; index++) {
        checkCurrentSnap(runtime.snaps, index);
        // Timing comes from the .dai header. Pixels stay on disk until playback or PRE_DECODE.
        if(runtime.listed.dai && !decodingToCache) {
            if(metadataPath.empty()) {
                const auto header = replay::probeDaiHeader(runtime.listed.frames[static_cast<std::size_t>(index)].path);
                noteDaiTiming(runtime, *header, index);
            }
            continue;
        }
        auto pixels = runtime.reader.read(index);
        if(runtime.listed.dai && metadataPath.empty()) noteDaiTiming(runtime, *pixels, index);
        if(!decodingToCache) continue;
        const auto metadata = index < static_cast<int>(runtime.metadata.size()) ? runtime.metadata[static_cast<std::size_t>(index)] : nullptr;
        auto frame = frameFromPixels(pixels, runtime, metadata);
        const auto timing = timingFrom(*pixels, metadata, runtime.listed.dai);
        if(timing.present) {
            frame->setSequenceNum(timing.sequence);
            frame->setTimestamp(timing.timestamp);
            frame->setTimestampDevice(timing.timestampDevice);
            frame->setTimestampSystem(timing.timestampSystem);
        }
        const auto stored = replay::storedDaiBytes(*frame);
        if(stored > std::numeric_limits<std::uint64_t>::max() - measured.bytes) throw std::runtime_error("Replay cache frame is too large");
        measured.bytes += stored;
        measured.frames.push_back(std::move(frame));
    }
}

void writeDecodedCache(ReplayRuntime& runtime,
                       const std::shared_ptr<spdlog::async_logger>& logger,
                       const std::string& hash,
                       replay::CacheSlotRequest& request,
                       MeasuredDecode& measured) {
    request.sizeBytes = measured.bytes;
    request.diskBytes = measured.bytes;
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    if(slot.hit) {
        logLines(logger, slot.logs);
        runtime.cacheKeys.push_back(request.key);
        runtime.usePredecoded = true;
        runtime.predecodedDir = slot.path;
        return;
    }
    try {
        const auto total = static_cast<std::uint64_t>(runtime.count);
        for(int index = 0; index < static_cast<int>(measured.frames.size()); index++) {
            char name[32];
            std::snprintf(name, sizeof(name), "frame_%08d.dai", index);
            measured.frames[static_cast<std::size_t>(index)]->save(slot.path / name);
            const auto done = static_cast<std::uint64_t>(index + 1);
            if(runtime.count < 10 || done == total || (index + 1) % std::max(runtime.count / 10, 1) == 0) {
                logProgress(logger, "decode", hash, done, total);
            }
        }
        replay::commitCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    } catch(...) {
        replay::abortCacheEntry(request.key);
        throw;
    }
    runtime.cacheKeys.push_back(request.key);
    runtime.usePredecoded = true;
    runtime.predecodedDir = slot.path;
}

void preparePredecoded(ReplayRuntime& runtime,
                       const std::shared_ptr<spdlog::async_logger>& logger,
                       const std::string& hash,
                       bool predecode,
                       const std::filesystem::path& metadataPath) {
    if(!predecode) {
        MeasuredDecode ignored;
        readDecodedPass(runtime, metadataPath, false, ignored);
        return;
    }
    replay::CacheSlotRequest request;
    request.key = hash + "_" + runtime.listed.stream + "_" + replay::frameTypeName(runtime.outType) + "_" + std::to_string(runtime.outW) + "x"
                  + std::to_string(runtime.outH);
    request.kind = ReplayCacheKind::DECODED;
    request.sourceHash = hash;
    request.ownsFiles = true;
    if(takeDecodedHit(runtime, logger, request)) return;
    MeasuredDecode measured;
    readDecodedPass(runtime, metadataPath, true, measured);
    writeDecodedCache(runtime, logger, hash, request, measured);
}
#endif

}  // namespace

#ifdef DEPTHAI_ENABLE_PROTOBUF
static std::int32_t bridgeDatatypeFromSchema(const std::string& schema) {
    const auto datatype = utility::schemaNameToDatatype(schema);
    if(!utility::deserializationSupported(datatype)) {
        throw std::runtime_error("Cannot replay message type: " + schema);
    }
    return static_cast<std::int32_t>(datatype);
}

static std::shared_ptr<Buffer> bridgeNextRecordedBuffer(utility::BytePlayer& player, std::int32_t datatypeValue) {
    const auto datatype = static_cast<DatatypeEnum>(datatypeValue);
    auto proto = getProtoMessage(player, datatype);
    if(proto == nullptr) return nullptr;
    return getMessage(proto, datatype);
}
#else
static std::int32_t bridgeDatatypeFromSchema(const std::string&) {
    throw std::runtime_error("ReplayVideo node requires protobuf support");
}

static std::shared_ptr<Buffer> bridgeNextRecordedBuffer(utility::BytePlayer&, std::int32_t) {
    throw std::runtime_error("ReplayVideo node requires protobuf support");
}
#endif

}  // namespace node

namespace replay {

std::int32_t datatypeFromSchema(const std::string& schema) {
    return node::bridgeDatatypeFromSchema(schema);
}

std::shared_ptr<Buffer> nextRecordedBuffer(utility::BytePlayer& player, std::int32_t datatypeValue) {
    return node::bridgeNextRecordedBuffer(player, datatypeValue);
}

std::uint64_t storedDaiBytes(const ImgFrame& frame) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    (void)frame;
    throw std::runtime_error("ReplayVideo node requires protobuf support");
#else
    // save() writes an outer ProtoSerializableMessage around the ImgFrame proto.
    // Metadata is serialized once. The pixel field is added by its tag, length, and size.
    const auto varintBytes = [](std::uint64_t value) {
        std::uint64_t bytes = 1;
        while(value >= 0x80ull) {
            value >>= 7;
            ++bytes;
        }
        return bytes;
    };
    const auto addBytes = [](std::uint64_t total, std::uint64_t extra) {
        if(extra > std::numeric_limits<std::uint64_t>::max() - total) throw std::runtime_error("Replay cache frame is too large");
        return total + extra;
    };
    const auto lengthDelimited = [&](std::uint64_t fieldNumber, std::uint64_t size) {
        return addBytes(addBytes(varintBytes((fieldNumber << 3) | 2ull), varintBytes(size)), size);
    };
    const auto metadata = frame.serializeProto(true);
    const auto payload = static_cast<std::uint64_t>(frame.getData().size());
    std::uint64_t inner = metadata.size();
    if(payload > 0) inner = addBytes(inner, lengthDelimited(11, payload));
    const auto schema = frame.serializeSchema().schemaName;
    std::uint64_t outer = 0;
    if(!schema.empty()) outer = addBytes(outer, lengthDelimited(1, static_cast<std::uint64_t>(schema.size())));
    if(inner > 0) outer = addBytes(outer, lengthDelimited(3, inner));
    return outer;
#endif
}

}  // namespace replay

namespace node {

void releaseEveryReplayPrepare(Pipeline& pipeline) {
    for(const auto& node : pipeline.getAllNodes()) {
        if(auto video = std::dynamic_pointer_cast<ReplayVideo>(node)) video->releaseAfterStop();
        if(auto metadata = std::dynamic_pointer_cast<ReplayMetadataOnly>(node)) metadata->releaseAfterStop();
    }
}

ReplayVideo::ReplayVideo() = default;

ReplayVideo::ReplayVideo(const std::shared_ptr<Device>& device) : DeviceNodeCRTP<DeviceNode, ReplayVideo, ReplayVideoProperties>(device) {}

ReplayVideo::ReplayVideo(std::unique_ptr<Properties> props) : DeviceNodeCRTP<DeviceNode, ReplayVideo, ReplayVideoProperties>(std::move(props)) {}

ReplayVideo::~ReplayVideo() {
    releaseAfterStop();
}

void ReplayVideo::releaseAfterStop() {
    if(runtime == nullptr || runtime->released) return;
    abandonPipelineStop(*runtime);
    runtime->released = true;
    if(runtime->onHost) {
        try {
            replay::releaseReplayNode(runtime->nodeId, runtime->token);
        } catch(const std::exception& ex) {
            if(pimpl->logger) pimpl->logger->warn("Replay cache release failed: {}", ex.what());
        }
    } else if(runtime->device) {
        try {
            runtime->device->replayCacheRelease(runtime->cacheKeys);
        } catch(const std::exception& ex) {
            if(pimpl->logger) pimpl->logger->warn("Replay cache release failed: {}", ex.what());
        }
    }
    releaseToken(runtime->pipelineKey);
    rearmPipelineStop = false;
    prepared = false;
    runtime.reset();
}

void ReplayVideo::invalidatePrepare() {
    prepared = false;
    runtime.reset();
}

bool ReplayVideo::isSupportedOutFrameType(ImgFrame::Type type) {
    return replay::isReplayOutType(type);
}

void ReplayVideo::setReplayCacheLimit(std::uint64_t bytes) {
    replay::writeHostCacheLimit(bytes);
}

ReplayCacheInfo ReplayVideo::getReplayCacheInfo() {
    return replay::readHostCacheInfo();
}

void ReplayVideo::clearReplayCache() {
    replay::clearHostCache();
}

std::filesystem::path ReplayVideo::getReplayMetadataFile() const {
    return properties.metadataPath;
}

std::filesystem::path ReplayVideo::getReplayVideoFile() const {
    return properties.sourcePath;
}

ImgFrame::Type ReplayVideo::getOutFrameType() const {
    return static_cast<ImgFrame::Type>(properties.outFrameType);
}

bool ReplayVideo::getOutFrameTypeSet() const {
    return properties.outFrameTypeSet;
}

std::tuple<int, int> ReplayVideo::getSize() const {
    if(!properties.sizeSet) return {0, 0};
    return {properties.width, properties.height};
}

float ReplayVideo::getFps() const {
    if(!properties.fpsSet) return 0.f;
    return properties.fps;
}

bool ReplayVideo::getLoop() const {
    return properties.loop;
}

ReplaySourceLocation ReplayVideo::getSourceLocation() const {
    return static_cast<ReplaySourceLocation>(properties.sourceLocation);
}

ReplayDecodeMode ReplayVideo::getDecodeMode() const {
    return static_cast<ReplayDecodeMode>(properties.decodeMode);
}

bool ReplayVideo::getPersistentUpload() const {
    return properties.persistentUpload;
}

std::string ReplayVideo::getArchiveEntry() const {
    return properties.archiveEntry;
}

bool ReplayVideo::getStopPipelineAtEnd() const {
    return properties.stopPipelineAtEnd;
}

ReplayVideo& ReplayVideo::setReplayVideoFile(const std::filesystem::path& replayVideo) {
    return setSource(replayVideo, ReplaySourceLocation::HOST);
}

ReplayVideo& ReplayVideo::setReplayMetadataFile(const std::filesystem::path& replayFile) {
    return setMetadataFile(replayFile);
}

ReplayVideo& ReplayVideo::setOutFrameType(ImgFrame::Type outFrameType) {
    properties.outFrameType = static_cast<std::int32_t>(outFrameType);
    properties.outFrameTypeSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setSize(std::tuple<int, int> size) {
    properties.width = std::get<0>(size);
    properties.height = std::get<1>(size);
    properties.sizeSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setSize(int width, int height) {
    return setSize(std::make_tuple(width, height));
}

ReplayVideo& ReplayVideo::setFps(float fps) {
    properties.fps = fps;
    properties.fpsSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setLoop(bool loop) {
    properties.loop = loop;
    properties.loopSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setSource(const std::filesystem::path& path, ReplaySourceLocation location) {
    properties.sourcePath = path.string();
    properties.sourcePathSet = true;
    properties.sourceLocation = static_cast<std::int32_t>(location);
    properties.sourceLocationSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setMetadataFile(const std::filesystem::path& path) {
    properties.metadataPath = path.string();
    properties.metadataPathSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setDecodeMode(ReplayDecodeMode mode) {
    properties.decodeMode = static_cast<std::int32_t>(mode);
    properties.decodeModeSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setRunOnHost(bool runOnHost) {
    properties.runOnHostMode = runOnHost ? 1 : 2;
    return *this;
}

ReplayVideo& ReplayVideo::setPersistentUpload(bool persistent) {
    properties.persistentUpload = persistent;
    properties.persistentUploadSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setArchiveEntry(const std::string& entry) {
    properties.archiveEntry = entry;
    properties.archiveEntrySet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setStopPipelineAtEnd(bool stopPipeline) {
    properties.stopPipelineAtEnd = stopPipeline;
    properties.stopPipelineAtEndSet = true;
    return *this;
}

bool ReplayVideo::runOnHost() const {
    if(properties.runOnHostMode == 1) return true;
    if(properties.runOnHostMode == 2) return false;
    return !deviceIsRvc4(*this);
}

void ReplayVideo::buildStage1() {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    throw std::runtime_error("ReplayVideo node requires protobuf support");
#else
    auto& logger = pimpl->logger;
    try {
        if(prepared) return;
        checkFps(properties.fps, properties.fpsSet, "ReplayVideo");
        if(properties.sizeSet && (properties.width <= 0 || properties.height <= 0 || (properties.width % 2) != 0 || (properties.height % 2) != 0)) {
            throw std::runtime_error("ReplayVideo size " + std::to_string(properties.width) + "x" + std::to_string(properties.height) + " is not supported");
        }
        if(properties.outFrameTypeSet && !replay::isReplayOutType(static_cast<ImgFrame::Type>(properties.outFrameType))) {
            throw std::runtime_error(std::string("ReplayVideo output type is not supported: ")
                                     + replay::frameTypeName(static_cast<ImgFrame::Type>(properties.outFrameType)));
        }
        const bool onHost = runOnHost();
        if(properties.runOnHostMode == 2 && !deviceIsRvc4(*this)) {
            throw std::runtime_error("ReplayVideo setRunOnHost(false) is not supported without an RVC4 device");
        }
        if(!properties.sourcePathSet || properties.sourcePath.empty()) throw std::runtime_error("ReplayVideo source is not set");
        const auto location = static_cast<ReplaySourceLocation>(properties.sourceLocation);
        const std::filesystem::path sourcePath(properties.sourcePath);
        if(location == ReplaySourceLocation::DEVICE) {
            if(onHost) throw std::runtime_error("ReplayVideo DEVICE source cannot run on the host");
            if(!sourcePath.is_absolute()) throw std::runtime_error("ReplayVideo device path must be absolute: " + sourcePath.string());
        }
        applyEnv(properties.persistentUpload, properties.persistentUploadSet, properties.decodeMode, properties.decodeModeSet, "ReplayVideo");
        const bool predecode = properties.decodeMode == static_cast<std::int32_t>(ReplayDecodeMode::PRE_DECODE);

        runtime = std::make_unique<ReplayRuntime>();
        runtime->nodeId = static_cast<std::uint64_t>(id < 0 ? 0 : id);
        runtime->pipelineKey = parent.lock().get();
        runtime->token = acquireToken(runtime->pipelineKey);
        runtime->persistent = properties.persistentUpload;
        runtime->onHost = onHost;
        runtime->loop = properties.loop;
        runtime->stopAtEnd = properties.stopPipelineAtEnd;
        runtime->fpsSet = properties.fpsSet && properties.fps > 0.f && std::isfinite(properties.fps);
        runtime->fps = properties.fps;
        runtime->device = getDevice();

        if(!onHost) {
            if(location == ReplaySourceLocation::DEVICE) {
                properties.resolvedPath = sourcePath.string();
                properties.resolvedOnHost = false;
                properties.sourceHash.clear();
                if(!properties.sizeSet) {
                    const auto size = getDevice()->replayCacheSourceSize(sourcePath.string());
                    properties.resolvedWidth = std::get<0>(size);
                    properties.resolvedHeight = std::get<1>(size);
                    properties.resolvedFps = static_cast<float>(std::get<2>(size));
                }
                prepared = true;
                return;
            }
        }

        if(onHost && getDevice() && getDevice()->getProtocol() == X_LINK_LOCAL_SHDMEM) replay::setReplayCacheStandalone(true);

        std::filesystem::path local = sourcePath;
        std::string hash;
        const bool archive = !std::filesystem::is_directory(sourcePath) && ([&]() {
            auto ext = sourcePath.filename().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
            return ext.size() >= 4 && (ext.rfind(".tar") != std::string::npos || ext.rfind(".tgz") != std::string::npos);
        })();
        if(!std::filesystem::exists(sourcePath)) throw std::runtime_error("ReplayVideo source is missing: " + sourcePath.string());

        if(onHost && archive) {
            hash = replay::sha256OfFile(sourcePath);
            rejectEscapingArchiveLinks(sourcePath);
            // The archive file is not copied. Only the extracted members occupy the cache.
            const auto extracted = replay::archivePayloadBytes(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.sourceHash = hash;
            request.sizeBytes = extracted;
            request.diskBytes = extracted;
            request.ownsFiles = true;
            auto slot = replay::beginCacheEntry(runtime->nodeId, runtime->token, runtime->persistent, request);
            try {
                if(!slot.hit) {
                    const auto listing = replay::extractReplayArchive(sourcePath, slot.path);
                    request.sizeBytes = listing.entryBytes;
                    request.diskBytes = listing.entryBytes;
                    replay::commitCacheEntry(runtime->nodeId, runtime->token, runtime->persistent, request);
                    if(logger) logger->info("Replay cache upload {} {} bytes", hash, listing.entryBytes);
                } else {
                    logLines(logger, slot.logs);
                }
            } catch(...) {
                if(!slot.hit) replay::abortCacheEntry(request.key);
                throw;
            }
            runtime->cacheKeys.push_back(hash);
            local = properties.archiveEntrySet ? replay::resolveArchiveEntry(slot.path, properties.archiveEntry, false)
                                               : replay::selectReplayArchiveSource(slot.path);
        } else if(onHost && std::filesystem::is_directory(sourcePath)) {
            hash = replay::sha256OfDirectory(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.sourceHash = hash;
            request.ownsFiles = false;
            request.externalPath = sourcePath;
            // The directory stays at externalPath. Nothing is copied into the cache.
            request.sizeBytes = 0;
            request.diskBytes = 0;
            auto slot = acquireSlot(*runtime, logger, request, false);
            local = properties.archiveEntrySet ? replay::resolveArchiveEntry(sourcePath, properties.archiveEntry, false) : sourcePath;
            (void)slot;
        } else if(onHost) {
            std::filesystem::path metadata = properties.metadataPathSet ? std::filesystem::path(properties.metadataPath) : std::filesystem::path{};
            hash = (!metadata.empty() && std::filesystem::exists(metadata)) ? replay::sha256OfFileAndMetadata(sourcePath, metadata)
                                                                            : replay::sha256OfFile(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.sourceHash = hash;
            // The file stays at externalPath. Nothing is copied into the cache.
            request.sizeBytes = 0;
            request.diskBytes = 0;
            request.ownsFiles = false;
            request.externalPath = sourcePath;
            acquireSlot(*runtime, logger, request, false);
            local = sourcePath;
        } else {
            const bool directory = std::filesystem::is_directory(sourcePath);
            std::filesystem::path pairedMetadata;
            if(!directory && properties.metadataPathSet) {
                pairedMetadata = properties.metadataPath;
                if(!std::filesystem::exists(pairedMetadata)) {
                    throw std::runtime_error("ReplayVideo metadata file is missing: " + pairedMetadata.string());
                }
            } else if(!directory && !archive) {
                const auto automatic = automaticMetadata(sourcePath);
                if(!automatic.empty() && std::filesystem::is_regular_file(automatic)) pairedMetadata = automatic;
            }
            if(!directory && !pairedMetadata.empty()) {
                // One TR-1 entry: source name, 0x00, source bytes, metadata name, 0x00, metadata bytes.
                hash = replay::sha256OfFileAndMetadata(sourcePath, pairedMetadata);
                const auto uploaded = uploadFilePair(*getDevice(), logger, sourcePath, pairedMetadata, hash);
                const std::filesystem::path cacheDirectory(uploaded.second);
                properties.resolvedPath = (cacheDirectory / sourcePath.filename()).string();
                properties.resolvedMetadataPath = (cacheDirectory / pairedMetadata.filename()).string();
            } else if(directory) {
                std::tie(hash, properties.resolvedPath) = uploadDirectory(*getDevice(), logger, sourcePath);
            } else {
                hash = replay::sha256OfFile(sourcePath);
                properties.resolvedPath = uploadFile(*getDevice(), logger, sourcePath, hash);
            }
            properties.sourceHash = hash;
            properties.resolvedOnHost = false;
            runtime->cacheKeys.push_back(hash);
        }

        if(!onHost) {
            prepared = true;
            properties.sourceHash = hash;
            return;
        }

        runtime->listed = replay::inspectReplaySource(local);
        checkRecordingClosed(runtime->listed);
        if(!properties.sizeSet && ((runtime->listed.width % 2) != 0 || (runtime->listed.height % 2) != 0)) {
            throw std::runtime_error("ReplayVideo size " + std::to_string(runtime->listed.width) + "x" + std::to_string(runtime->listed.height)
                                     + " is not supported");
        }
        const bool keepDaiType = runtime->listed.dai && !runtime->listed.mjpegDai && !properties.outFrameTypeSet && !properties.sizeSet;
        if(keepDaiType) {
            runtime->outType = runtime->listed.sourceType;
            runtime->passthrough = runtime->listed.passthrough;
            runtime->outW = runtime->listed.width;
            runtime->outH = runtime->listed.height;
        } else {
            if(runtime->listed.passthrough) {
                throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(runtime->listed.sourceType));
            }
            runtime->outType = properties.outFrameTypeSet ? static_cast<ImgFrame::Type>(properties.outFrameType)
                               : (runtime->listed.dai && !runtime->listed.mjpegDai && replay::isReplayOutType(runtime->listed.sourceType))
                                   ? runtime->listed.sourceType
                                   : ImgFrame::Type::YUV420p;
            if(!replay::isReplayOutType(runtime->outType)) {
                throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(runtime->outType));
            }
            runtime->outW = properties.sizeSet ? properties.width : runtime->listed.width;
            runtime->outH = properties.sizeSet ? properties.height : runtime->listed.height;
        }
        runtime->count = runtime->listed.frameCount;
        if(runtime->listed.kind == replay::ListedSource::Kind::Mcap) {
            throw std::runtime_error("ReplayVideo source is metadata only: " + local.string());
        }

        std::filesystem::path metadataPath;
        if(runtime->listed.dai) {
            if(properties.metadataPathSet || !runtime->listed.autoMetadata.empty()) {
                runtime->metadataWarning = "ReplayVideo ignored metadata file for a .dai stream: "
                                           + (properties.metadataPathSet ? properties.metadataPath : runtime->listed.autoMetadata.string());
            }
        } else if(properties.metadataPathSet) {
            metadataPath = properties.metadataPath;
            if(!std::filesystem::exists(metadataPath)) throw std::runtime_error("ReplayVideo metadata file is missing: " + metadataPath.string());
        } else if(!runtime->listed.autoMetadata.empty()) {
            metadataPath = runtime->listed.autoMetadata;
        }
        if(!metadataPath.empty()) {
            auto scan = scanMcap(metadataPath, true, "ReplayVideo");
            auto aligned = alignMetadata(scan, runtime->listed.frameCount, runtime->listed.frames);
            const auto message = aligned.front();
            if(message != nullptr
               && (static_cast<int>(message->getWidth()) != runtime->listed.width || static_cast<int>(message->getHeight()) != runtime->listed.height)) {
                throw std::runtime_error("ReplayVideo metadata frame size does not match: message 0 is " + std::to_string(message->getWidth()) + "x"
                                         + std::to_string(message->getHeight()));
            }
            runtime->seqFirst = aligned.front()->getSequenceNum();
            runtime->seqLast = aligned.back()->getSequenceNum();
            runtime->deviceFirst = aligned.front()->getTimestampDevice();
            runtime->deviceLast = aligned.back()->getTimestampDevice();
            runtime->metadata = std::move(aligned);
            runtime->recorded = true;
        }

        if(runtime->listed.kind == replay::ListedSource::Kind::Video) runtime->snaps.push_back(snapOf(runtime->listed.path));
        for(const auto& frame : runtime->listed.frames) runtime->snaps.push_back(snapOf(frame.path));

        runtime->reader.open(runtime->listed);
        if(predecode || runtime->listed.dai) {
            preparePredecoded(*runtime, logger, hash, predecode, metadataPath);
        } else {
            checkSnaps(runtime->snaps);
            runtime->reader.read(0);
        }
        if(runtime->recorded) {
            runtime->nominal = nominalOf(runtime->fpsSet, runtime->fps, runtime->deviceFirst, runtime->deviceLast, runtime->count);
            registerLoopSpan(runtime->pipelineKey, spanOf(*runtime), seqStrideOf(*runtime));
            runtime->loopJoined = true;
        }
        properties.resolvedPath = local.string();
        properties.resolvedMetadataPath = metadataPath.string();
        properties.sourceHash = hash;
        properties.resolvedWidth = runtime->outW;
        properties.resolvedHeight = runtime->outH;
        properties.resolvedType = static_cast<std::int32_t>(runtime->outType);
        properties.resolvedFps = runtime->fpsSet ? runtime->fps : static_cast<float>(runtime->listed.fps);
        properties.resolvedOnHost = true;
        armPipelineStop(*runtime);
        prepared = true;
    } catch(...) {
        releaseAfterStop();
        throw;
    }
#endif
}

void ReplayVideo::run() {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    throw std::runtime_error("ReplayVideo node requires protobuf support");
#else
    auto& logger = pimpl->logger;
    // The first run prepares the source. A later start keeps it and only arms the pipeline stop again.
    if((!prepared || runtime == nullptr) && runOnHost()) buildStage1();
    if(rearmPipelineStop && runOnHost() && runtime != nullptr) {
        armPipelineStop(*runtime);
        rearmPipelineStop = false;
    }
    if(!prepared || runtime == nullptr) throw std::runtime_error("ReplayVideo source is not prepared");
    if(!runtime->onHost) throw std::runtime_error("ReplayVideo device execution is running on the device");
    if(runtime->loopJoined) noteLoopStart(runtime->pipelineKey);
    if(!runtime->metadataWarning.empty() && logger) logger->warn("{}", runtime->metadataWarning);
    if(!runtime->usePredecoded) runtime->reader.open(runtime->listed);
    replay::PlaybackPacer pacing(runtime->fpsSet ? runtime->fps : 0.f);
    std::optional<SteadyTime> previousDevice;
    bool naturalEnd = false;
    int sent = 0;
    while(mainLoop()) {
        const int index = runtime->count == 0 ? 0 : sent % runtime->count;
        if(sent > 0 && index == 0) {
            if(!runtime->loop) {
                naturalEnd = true;
                break;
            }
        }
        checkCurrentSnap(runtime->snaps, index);
        std::shared_ptr<ImgFrame> frame;
        RecordedTiming timing;
        if(runtime->usePredecoded) {
            char name[32];
            std::snprintf(name, sizeof(name), "frame_%08d.dai", index);
            frame = std::make_shared<ImgFrame>();
            frame->load(runtime->predecodedDir / name);
            timing.present = runtime->recorded;
            timing.sequence = frame->getSequenceNum();
            timing.timestamp = frame->getTimestamp();
            timing.timestampDevice = frame->getTimestampDevice();
            timing.timestampSystem = frame->getTimestampSystem();
        } else {
            auto pixels = runtime->reader.read(index);
            const auto metadata = index < static_cast<int>(runtime->metadata.size()) ? runtime->metadata[static_cast<std::size_t>(index)] : nullptr;
            frame = frameFromPixels(pixels, *runtime, metadata);
            timing = timingFrom(*pixels, metadata, runtime->listed.dai);
        }
        if(!runtime->recorded || !timing.present) {
            frame->setSequenceNum(sent);
            frame->setTimestampSystem(std::nullopt);
            frame->sourceFb = frame->fb;
            if(frame->transformation.getSize().first == 0)
                frame->transformation = ImgTransformation(static_cast<size_t>(runtime->outW), static_cast<size_t>(runtime->outH));
        }
        std::optional<replay::PlaybackClock::duration> recordedInterval;
        if(runtime->recorded && timing.present) {
            if(index == 0 && sent > 0)
                recordedInterval = runtime->nominal;
            else if(previousDevice)
                recordedInterval = timing.timestampDevice - *previousDevice;
            previousDevice = timing.timestampDevice;
        }
        recordedInterval = paceInterval(recordedInterval, runtime->nominal);
        std::optional<SteadyTime> notBefore;
        if(runtime->recorded && timing.present && runtime->loop) notBefore = loopNotBefore(runtime->pipelineKey, playedPass(sent, runtime->count));
        const auto sendTime = pacing.waitToSend(recordedInterval, [this] { return mainLoop(); }, notBefore);
        if(!sendTime) break;
        if(runtime->recorded && timing.present)
            applyRecorded(frame, *runtime, timing, playedPass(sent, runtime->count));
        else {
            frame->setTimestamp(*sendTime);
            frame->setTimestampDevice(*sendTime);
        }
        {
            auto blockEvent = this->outputBlockEvent();
            out.send(frame);
        }
        pacing.sent();
        sent++;
        if(!runtime->loop && sent >= runtime->count) {
            naturalEnd = true;
            break;
        }
    }
    const bool stopNow = finishPipelineStop(*runtime, naturalEnd && mainLoop());
    if(runtime->onHost) {
        rearmPipelineStop = true;
        markLoopClockForRestart(runtime->pipelineKey);
    }
    if(naturalEnd && mainLoop()) {
        if(logger) logger->info("Replay finished");
    }
    if(stopNow) stopPipeline();
#endif
}

ReplayMetadataOnly::ReplayMetadataOnly() = default;

ReplayMetadataOnly::ReplayMetadataOnly(const std::shared_ptr<Device>& device)
    : DeviceNodeCRTP<DeviceNode, ReplayMetadataOnly, ReplayMetadataOnlyProperties>(device) {}

ReplayMetadataOnly::ReplayMetadataOnly(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, ReplayMetadataOnly, ReplayMetadataOnlyProperties>(std::move(props)) {}

ReplayMetadataOnly::~ReplayMetadataOnly() {
    releaseAfterStop();
}

void ReplayMetadataOnly::releaseAfterStop() {
    if(runtime == nullptr || runtime->released) return;
    abandonPipelineStop(*runtime);
    runtime->released = true;
    if(runtime->onHost) {
        try {
            replay::releaseReplayNode(runtime->nodeId, runtime->token);
        } catch(const std::exception& ex) {
            if(pimpl->logger) pimpl->logger->warn("Replay cache release failed: {}", ex.what());
        }
    } else if(runtime->device) {
        try {
            runtime->device->replayCacheRelease(runtime->cacheKeys);
        } catch(const std::exception& ex) {
            if(pimpl->logger) pimpl->logger->warn("Replay cache release failed: {}", ex.what());
        }
    }
    releaseToken(runtime->pipelineKey);
    rearmPipelineStop = false;
    prepared = false;
    runtime.reset();
}

void ReplayMetadataOnly::invalidatePrepare() {
    prepared = false;
    runtime.reset();
}

std::filesystem::path ReplayMetadataOnly::getReplayFile() const {
    return properties.sourcePath;
}
float ReplayMetadataOnly::getFps() const {
    return properties.fpsSet ? properties.fps : 0.f;
}
bool ReplayMetadataOnly::getLoop() const {
    return properties.loop;
}
ReplaySourceLocation ReplayMetadataOnly::getSourceLocation() const {
    return static_cast<ReplaySourceLocation>(properties.sourceLocation);
}
bool ReplayMetadataOnly::getPersistentUpload() const {
    return properties.persistentUpload;
}
std::string ReplayMetadataOnly::getArchiveEntry() const {
    return properties.archiveEntry;
}
bool ReplayMetadataOnly::getStopPipelineAtEnd() const {
    return properties.stopPipelineAtEnd;
}

ReplayMetadataOnly& ReplayMetadataOnly::setReplayFile(const std::filesystem::path& replayFile) {
    return setSource(replayFile, ReplaySourceLocation::HOST);
}
ReplayMetadataOnly& ReplayMetadataOnly::setFps(float fps) {
    properties.fps = fps;
    properties.fpsSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setLoop(bool loop) {
    properties.loop = loop;
    properties.loopSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setSource(const std::filesystem::path& path, ReplaySourceLocation location) {
    properties.sourcePath = path.string();
    properties.sourcePathSet = true;
    properties.sourceLocation = static_cast<std::int32_t>(location);
    properties.sourceLocationSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setRunOnHost(bool runOnHost) {
    properties.runOnHostMode = runOnHost ? 1 : 2;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setPersistentUpload(bool persistent) {
    properties.persistentUpload = persistent;
    properties.persistentUploadSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setArchiveEntry(const std::string& entry) {
    properties.archiveEntry = entry;
    properties.archiveEntrySet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setStopPipelineAtEnd(bool stopPipeline) {
    properties.stopPipelineAtEnd = stopPipeline;
    properties.stopPipelineAtEndSet = true;
    return *this;
}

bool ReplayMetadataOnly::runOnHost() const {
    if(properties.runOnHostMode == 1) return true;
    if(properties.runOnHostMode == 2) return false;
    return !deviceIsRvc4(*this);
}

void ReplayMetadataOnly::buildStage1() {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    throw std::runtime_error("ReplayMetadataOnly node requires protobuf support");
#else
    auto& logger = pimpl->logger;
    try {
        if(prepared) return;
        checkFps(properties.fps, properties.fpsSet, "ReplayMetadataOnly");
        const bool onHost = runOnHost();
        if(properties.runOnHostMode == 2 && !deviceIsRvc4(*this)) {
            throw std::runtime_error("ReplayMetadataOnly setRunOnHost(false) is not supported without an RVC4 device");
        }
        if(!properties.sourcePathSet || properties.sourcePath.empty()) throw std::runtime_error("ReplayMetadataOnly source is not set");
        const auto location = static_cast<ReplaySourceLocation>(properties.sourceLocation);
        const std::filesystem::path sourcePath(properties.sourcePath);
        if(location == ReplaySourceLocation::DEVICE) {
            if(onHost) throw std::runtime_error("ReplayMetadataOnly DEVICE source cannot run on the host");
            if(!sourcePath.is_absolute()) throw std::runtime_error("ReplayMetadataOnly device path must be absolute: " + sourcePath.string());
        }
        std::int32_t ignoredDecode = 0;
        applyEnv(properties.persistentUpload, properties.persistentUploadSet, ignoredDecode, true, "ReplayMetadataOnly");
        runtime = std::make_unique<ReplayRuntime>();
        runtime->nodeId = static_cast<std::uint64_t>(id < 0 ? 0 : id);
        runtime->pipelineKey = parent.lock().get();
        runtime->token = acquireToken(runtime->pipelineKey);
        runtime->persistent = properties.persistentUpload;
        runtime->onHost = onHost;
        runtime->loop = properties.loop;
        runtime->stopAtEnd = properties.stopPipelineAtEnd;
        runtime->fpsSet = properties.fpsSet && properties.fps > 0.f && std::isfinite(properties.fps);
        runtime->fps = properties.fps;
        runtime->device = getDevice();
        if(!onHost && location == ReplaySourceLocation::DEVICE) {
            properties.resolvedPath = sourcePath.string();
            properties.resolvedOnHost = false;
            prepared = true;
            return;
        }
        if(!std::filesystem::exists(sourcePath)) throw std::runtime_error("ReplayMetadataOnly source is missing: " + sourcePath.string());
        if(onHost && getDevice() && getDevice()->getProtocol() == X_LINK_LOCAL_SHDMEM) replay::setReplayCacheStandalone(true);
        std::filesystem::path local = sourcePath;
        if(onHost && std::filesystem::is_directory(sourcePath)) {
            const auto hash = replay::sha256OfDirectory(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.sourceHash = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.ownsFiles = false;
            request.externalPath = sourcePath;
            // The directory stays at externalPath. Nothing is copied into the cache.
            request.sizeBytes = 0;
            request.diskBytes = 0;
            acquireSlot(*runtime, logger, request, false);
            local = properties.archiveEntrySet ? replay::resolveArchiveEntry(sourcePath, properties.archiveEntry, true) : sourcePath;
        } else if(onHost) {
            auto ext = sourcePath.filename().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
            const bool archive = ext.rfind(".tar") != std::string::npos || ext.rfind(".tgz") != std::string::npos;
            if(archive) {
                const auto hash = replay::sha256OfFile(sourcePath);
                rejectEscapingArchiveLinks(sourcePath);
                // The archive file is not copied. Only the extracted members occupy the cache.
                const auto extracted = replay::archivePayloadBytes(sourcePath);
                replay::CacheSlotRequest request;
                request.key = hash;
                request.sourceHash = hash;
                request.kind = ReplayCacheKind::SOURCE;
                request.ownsFiles = true;
                request.sizeBytes = extracted;
                request.diskBytes = extracted;
                auto slot = replay::beginCacheEntry(runtime->nodeId, runtime->token, runtime->persistent, request);
                try {
                    if(!slot.hit) {
                        const auto listing = replay::extractReplayArchive(sourcePath, slot.path);
                        request.sizeBytes = listing.entryBytes;
                        request.diskBytes = listing.entryBytes;
                        replay::commitCacheEntry(runtime->nodeId, runtime->token, runtime->persistent, request);
                        if(logger) logger->info("Replay cache upload {} {} bytes", hash, listing.entryBytes);
                    } else
                        logLines(logger, slot.logs);
                } catch(...) {
                    if(!slot.hit) replay::abortCacheEntry(request.key);
                    throw;
                }
                runtime->cacheKeys.push_back(hash);
                local = properties.archiveEntrySet ? replay::resolveArchiveEntry(slot.path, properties.archiveEntry, true)
                                                   : replay::selectReplayArchiveSource(slot.path);
            } else {
                const auto hash = replay::sha256OfFile(sourcePath);
                replay::CacheSlotRequest request;
                request.key = hash;
                request.sourceHash = hash;
                request.kind = ReplayCacheKind::SOURCE;
                request.ownsFiles = false;
                request.externalPath = sourcePath;
                // The file stays at externalPath. Nothing is copied into the cache.
                request.sizeBytes = 0;
                request.diskBytes = 0;
                acquireSlot(*runtime, logger, request, false);
            }
        } else {
            if(std::filesystem::is_directory(sourcePath)) {
                throw std::runtime_error("ReplayMetadataOnly directory source must be archived before device replay: " + sourcePath.string());
            }
            const auto hash = replay::sha256OfFile(sourcePath);
            properties.resolvedPath = uploadFile(*getDevice(), logger, sourcePath, hash);
            properties.sourceHash = hash;
            properties.resolvedOnHost = false;
            runtime->cacheKeys.push_back(hash);
            prepared = true;
            return;
        }
        if(std::filesystem::is_directory(local)) {
            if(!properties.archiveEntry.empty())
                local = replay::resolveArchiveEntry(local, properties.archiveEntry, true);
            else
                throw std::runtime_error("ReplayMetadataOnly source is not an mcap file: " + local.string());
        }
        auto scan = scanMcap(local, false, "ReplayMetadataOnly");
        runtime->mcapPath = local;
        runtime->count = scan.count;
        runtime->recorded = true;
        runtime->seqFirst = scan.seqFirst;
        runtime->seqLast = scan.seqLast;
        runtime->deviceFirst = scan.deviceFirst;
        runtime->deviceLast = scan.deviceLast;
        runtime->nominal = nominalOf(runtime->fpsSet, runtime->fps, runtime->deviceFirst, runtime->deviceLast, runtime->count);
        registerLoopSpan(runtime->pipelineKey, spanOf(*runtime), seqStrideOf(*runtime));
        runtime->loopJoined = true;
        runtime->snaps.push_back(snapOf(local));
        properties.resolvedPath = local.string();
        properties.sourceHash = replay::sha256OfFile(std::filesystem::is_directory(sourcePath) ? local : sourcePath);
        properties.resolvedOnHost = true;
        armPipelineStop(*runtime);
        prepared = true;
    } catch(...) {
        releaseAfterStop();
        throw;
    }
#endif
}

void ReplayMetadataOnly::run() {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    throw std::runtime_error("ReplayMetadataOnly node requires protobuf support");
#else
    auto& logger = pimpl->logger;
    // The first run prepares the source. A later start keeps it and only arms the pipeline stop again.
    if((!prepared || runtime == nullptr) && runOnHost()) buildStage1();
    if(rearmPipelineStop && runOnHost() && runtime != nullptr) {
        armPipelineStop(*runtime);
        rearmPipelineStop = false;
    }
    if(!prepared || runtime == nullptr || runtime->mcapPath.empty()) throw std::runtime_error("ReplayMetadataOnly source is not prepared");
    if(!runtime->onHost) throw std::runtime_error("ReplayMetadataOnly device execution is running on the device");
    if(runtime->loopJoined) noteLoopStart(runtime->pipelineKey);
    utility::BytePlayer player;
    const auto schema = player.init(runtime->mcapPath.string());
    const auto datatype = utility::schemaNameToDatatype(schema);
    replay::PlaybackPacer pacing(runtime->fpsSet ? runtime->fps : 0.f);
    bool naturalEnd = false;
    int sent = 0;
    SteadyTime previousDevice{};
    bool havePrevious = false;
    while(mainLoop()) {
        const int index = sent % std::max(runtime->count, 1);
        if(sent > 0 && index == 0) {
            if(!runtime->loop) {
                naturalEnd = true;
                break;
            }
            player.restart();
            havePrevious = false;
        }
        auto proto = getProtoMessage(player, datatype);
        if(proto == nullptr) {
            if(!runtime->loop) {
                naturalEnd = true;
                break;
            }
            player.restart();
            havePrevious = false;
            continue;
        }
        auto buffer = getMessage(proto, datatype);
        RecordedTiming timing;
        timing.present = true;
        timing.sequence = buffer->getSequenceNum();
        timing.timestamp = buffer->getTimestamp();
        timing.timestampDevice = buffer->getTimestampDevice();
        timing.timestampSystem = buffer->getTimestampSystem();
        std::optional<replay::PlaybackClock::duration> recordedInterval;
        if(sent > 0) {
            if(index == 0)
                recordedInterval = runtime->nominal;
            else if(havePrevious)
                recordedInterval = timing.timestampDevice - previousDevice;
        }
        recordedInterval = paceInterval(recordedInterval, runtime->nominal);
        checkCurrentSnap(runtime->snaps, index);
        previousDevice = timing.timestampDevice;
        havePrevious = true;
        std::optional<SteadyTime> notBefore;
        if(runtime->loop) notBefore = loopNotBefore(runtime->pipelineKey, playedPass(sent, runtime->count));
        if(!pacing.waitToSend(recordedInterval, [this] { return mainLoop(); }, notBefore)) break;
        applyRecorded(buffer, *runtime, timing, playedPass(sent, runtime->count));
        {
            auto blockEvent = this->outputBlockEvent();
            out.send(buffer);
        }
        pacing.sent();
        sent++;
        if(!runtime->loop && sent >= runtime->count) {
            naturalEnd = true;
            break;
        }
    }
    const bool stopNow = finishPipelineStop(*runtime, naturalEnd && mainLoop());
    if(runtime->onHost) {
        rearmPipelineStop = true;
        markLoopClockForRestart(runtime->pipelineKey);
    }
    if(naturalEnd && mainLoop()) {
        if(logger) logger->info("Replay finished");
    }
    if(stopNow) stopPipeline();
#endif
}

}  // namespace node
}  // namespace dai
