#include "utility/RecordSession.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>

#include "depthai/pipeline/ThreadedNode.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/span.hpp"
#include "pipeline/MessageQueueAccess.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/EncodedVideoRecorder.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/RecordingStoreInternal.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "imgproc/Color.hpp"
    #include "imgproc/Image.hpp"
    #include "utility/ImgFrameView.hpp"
#endif
#ifdef DEPTHAI_ENABLE_PROTOBUF
    #include "depthai/schemas/ImgFrame.pb.h"
    #include "depthai/utility/ProtoSerializable.hpp"
#endif

namespace dai {
namespace record {
namespace {

[[maybe_unused]] bool isEnospace(const std::error_code& error) {
    return error == std::errc::no_space_on_device;
}

bool diskFull(const std::filesystem::path& directory, std::uint64_t bytes) {
    std::error_code error;
    const auto space = std::filesystem::space(directory.empty() ? std::filesystem::path(".") : directory, error);
    if(error) return false;
    return space.available < bytes;
}

[[maybe_unused]] std::string sequenceFileName(std::int64_t sequence) {
    if(sequence >= 0 && sequence <= 99999999) {
        std::ostringstream text;
        text << std::setw(8) << std::setfill('0') << sequence;
        return text.str();
    }
    return std::to_string(sequence);
}

void createDirectories(const std::filesystem::path& directory) {
    if(directory.empty()) return;
    std::filesystem::create_directories(directory);
}

unsigned measuredContainerFps(const std::vector<std::chrono::steady_clock::time_point>& stamps, double fallback) {
    const auto fallbackFps = static_cast<unsigned>(std::max<long>(1, std::lround(fallback)));
    const auto count = std::min<std::size_t>(stamps.size(), 10);
    if(count < 2) return fallbackFps;
    const auto span = std::chrono::duration_cast<std::chrono::microseconds>(stamps[count - 1] - stamps[0]).count();
    if(span <= 0) return fallbackFps;
    const float intervals = static_cast<float>(count - 1);
    const float rounded = std::round((intervals * 1e6f) / static_cast<float>(span));
    if(rounded < 1.f) return 1u;
    return static_cast<unsigned>(rounded);
}

}  // namespace

Platform::~Platform() = default;

Session::Session(ThreadedNode& node, Node::Input& input, Node::Input& control, std::atomic<std::uint64_t>& drops, Platform& platform, SessionConfig config)
    : node(node), input(input), control(control), inputDrops(drops), platform(platform), config(std::move(config)) {}

Session::~Session() {
    removeEmptyRecordingTree();
}

std::filesystem::path Session::recordingDirectory() const {
    return config.directory;
}

void Session::publish(RecordStatus::State state, const std::string& error, bool idleValues, std::chrono::steady_clock::time_point when) {
    auto message = std::make_shared<RecordStatus>();
    message->state = state;
    message->path = recordingDirectory().string();
    message->error = error;
    if(idleValues) {
        message->segment = lastClosedSegment;
        message->frameCount = 0;
        message->firstSequenceNum = -1;
        message->lastSequenceNum = -1;
        message->skippedFrames = 0;
    } else {
        message->segment = segmentIndex;
        message->frameCount = framesInSegment;
        message->firstSequenceNum = framesInSegment == 0 ? -1 : firstSeq;
        message->lastSequenceNum = framesInSegment == 0 ? -1 : lastSeq;
        message->skippedFrames = skipped;
    }
    message->setTimestamp(when);
    message->setTimestampDevice(when);
    message->setSequenceNum(statusSequence++);
    platform.publish(message);
}

void Session::addSkipped(std::uint64_t extra) {
    if(extra == 0 || skipped >= std::numeric_limits<std::int32_t>::max()) return;
    const auto room = static_cast<std::uint64_t>(std::numeric_limits<std::int32_t>::max() - skipped);
    const auto add = std::min(extra, room);
    skipped += static_cast<std::int32_t>(add);
    explicitDrops += add;
}

void Session::warnDrops() {
    if(explicitDrops == 0 || dropWarned) return;
    dropWarned = true;
    node.pimpl->logger->warn("Record dropped {} frames", explicitDrops);
}

void Session::fail(const std::string& text) {
    if(fatal) throw std::runtime_error(text);
    const int savedErrno = errno;
    fatal = true;
    const bool mp4Ok = closeFilesQuiet();
    const auto error = platform.failure(text, savedErrno, videoOpened, mp4Ok);
    removeMarker();
    publish(RecordStatus::State::FAILED, error, phase != Phase::RECORDING, std::chrono::steady_clock::now());
    node.pimpl->logger->error("{}", error);
    platform.failed();
    throw std::runtime_error(error);
}

void Session::writeMarker(const std::string& contents) {
    if(!config.markers) return;
    const auto path = recordingDirectory() / (".dai_closed_" + config.stream);
    createDirectories(path.parent_path());
    std::ofstream output(path, std::ios::trunc);
    if(output) output << contents;
}

void Session::removeMarker() {
    if(!config.markers) return;
    std::error_code error;
    std::filesystem::remove(recordingDirectory() / (".dai_closed_" + config.stream), error);
}

void Session::removeEmptyRecordingTree() {
    removeMarker();
    if(!config.markers) return;
    std::error_code error;
    const auto root = recordingDirectory();
    if(!std::filesystem::is_directory(root, error)) return;
    const auto streamDir = root / config.stream;
    if(std::filesystem::is_directory(streamDir, error) && std::filesystem::is_empty(streamDir, error)) {
        std::filesystem::remove(streamDir, error);
    }
    if(std::filesystem::is_empty(root, error)) std::filesystem::remove(root, error);
}

bool Session::closeFilesQuiet(std::string* failure) {
    bool mp4Ok = true;
    const auto noteFailure = [&](const char* what, const std::exception& error) {
        if(failure == nullptr) return;
        if(!failure->empty()) *failure += "; ";
        if(errno == ENOSPC) *failure += "Record storage is full; ";
        *failure += std::string("Record ") + what + " close failed: " + error.what();
    };
    if(metadata) {
        try {
            metadata->close();
        } catch(const std::exception& error) {
            noteFailure("metadata", error);
        }
        metadata.reset();
    }
    if(video) {
        try {
            video->close();
        } catch(const std::exception& error) {
            mp4Ok = false;
            noteFailure("video", error);
        }
        video.reset();
    }
    filesOpen = false;
    return mp4Ok;
}

void Session::ensureSpace(const std::filesystem::path& directory, std::uint64_t bytes) {
    if(diskFull(directory, bytes)) fail("Record storage is full");
}

void Session::noteSkip(std::int64_t sequence) {
    if(!haveLast) return;
    if(sequence > lastSeq + 1) {
        const auto gap = sequence - lastSeq - 1;
        const auto room = static_cast<std::int64_t>(std::numeric_limits<std::int32_t>::max()) - skipped;
        skipped += static_cast<std::int32_t>(std::min(gap, std::max<std::int64_t>(room, 0)));
        node.pimpl->logger->warn("Record skipped {} frames ({} -> {})", gap, lastSeq, sequence);
    } else if(sequence <= lastSeq) {
        node.pimpl->logger->warn("Record sequence went back ({} -> {})", lastSeq, sequence);
    }
}

void Session::noteRate(std::uint64_t bytes) {
    if(rateWarned) return;
    rateWarned = true;
    const double rate = static_cast<double>(bytes) * platform.fps();
    if(rate > 100000000.0) node.pimpl->logger->warn("Record expected write rate {} MB/s, frames can be skipped", std::llround(rate / 1000000.0));
}

void Session::accept(const std::shared_ptr<Buffer>& message) {
    const auto image = std::dynamic_pointer_cast<ImgFrame>(message);
    const auto encoded = std::dynamic_pointer_cast<EncodedFrame>(message);
    if(!image && !encoded) fail("Record input accepts only ImgFrame and EncodedFrame");
    if(image && image->getType() == ImgFrame::Type::BITSTREAM) fail("Record BITSTREAM ImgFrame is not supported");
    const FrameKind messageKind = image ? FrameKind::IMAGE : FrameKind::ENCODED;
    if(kind == FrameKind::NONE) {
        kind = messageKind;
    } else if(kind != messageKind) {
        fail("Record message type changed");
    }
    if(config.format == RecordFormat::VIDEO && encoded && encoded->getProfile() == EncodedFrame::Profile::HEVC) {
        fail("Record H265 is not supported in VIDEO format");
    }
    try {
        platform.check(*message);
    } catch(const std::runtime_error& error) {
        fail(error.what());
    }
    if(config.format == RecordFormat::RAW_FRAMES && encoded) {
        if(encoded->getProfile() == EncodedFrame::Profile::HEVC && !warnedH265) {
            warnedH265 = true;
            node.pimpl->logger->warn("Record H265 frames cannot be replayed");
        }
        if(encoded->getProfile() == EncodedFrame::Profile::AVC && !warnedH264) {
            warnedH264 = true;
            node.pimpl->logger->warn("Record H264 frames cannot be replayed");
        }
    }
}

void Session::checkVideoShape(const std::shared_ptr<Buffer>& message) {
    if(config.format != RecordFormat::VIDEO) return;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    int profile = -1;
    if(const auto image = std::dynamic_pointer_cast<ImgFrame>(message)) {
        width = image->getWidth();
        height = image->getHeight();
        profile = static_cast<int>(image->getType());
    } else if(const auto encoded = std::dynamic_pointer_cast<EncodedFrame>(message)) {
        width = encoded->getWidth();
        height = encoded->getHeight();
        profile = static_cast<int>(encoded->getProfile());
    }
    if(!videoShapeSet) {
        videoWidth = width;
        videoHeight = height;
        videoProfile = profile;
        videoShapeSet = true;
        return;
    }
    if(width != videoWidth || height != videoHeight || profile != videoProfile) fail("Record video profile or size changed");
}

void Session::openWriters(const std::shared_ptr<Buffer>& message) {
    if(filesOpen || config.format == RecordFormat::RAW_FRAMES) return;
    std::filesystem::path videoPath;
    std::filesystem::path metadataPath;
    if(config.legacy) {
        videoPath = pathWithSegment(config.legacyVideo, segmentIndex);
        metadataPath = pathWithSegment(config.legacyMetadata, segmentIndex);
    } else {
        const auto directory = recordingDirectory();
        const bool image = kind == FrameKind::IMAGE;
        videoPath = pathWithSegment(directory / (config.stream + (image ? ".avi" : ".mp4")), segmentIndex);
        metadataPath = pathWithSegment(directory / (config.stream + ".mcap"), segmentIndex);
    }
    std::vector<std::filesystem::path> files;
    if(!videoPath.empty()) files.push_back(videoPath);
    if(!metadataPath.empty()) files.push_back(metadataPath);
    platform.claim(files);
    if(!videoPath.empty()) {
        createDirectories(videoPath.parent_path());
        ensureSpace(videoPath.parent_path(), message->getData().size());
        video = std::make_unique<utility::VideoRecorder>();
        const auto fps = containerFps();
        if(kind == FrameKind::ENCODED) {
            const auto encoded = std::dynamic_pointer_cast<EncodedFrame>(message);
            const auto codec =
                encoded->getProfile() == EncodedFrame::Profile::JPEG ? utility::VideoRecorder::VideoCodec::MJPEG : utility::VideoRecorder::VideoCodec::H264;
            video->init(videoPath.string(), encoded->getWidth(), encoded->getHeight(), fps, codec);
            if(codec == utility::VideoRecorder::VideoCodec::H264 && h264Sps.size() >= 4 && !h264Pps.empty()) video->setH264ParameterSets(h264Sps, h264Pps);
        } else {
            const auto image = std::dynamic_pointer_cast<ImgFrame>(message);
            if(!image) fail("Record video frame is not an ImgFrame");
            video->init(videoPath.string(), image->getWidth(), image->getHeight(), fps, utility::VideoRecorder::VideoCodec::RAW);
        }
        videoOpened = true;
    }
#ifdef DEPTHAI_ENABLE_PROTOBUF
    if(!metadataPath.empty()) {
        createDirectories(metadataPath.parent_path());
        metadata = std::make_unique<utility::ByteRecorder>();
        metadata->init<dai::proto::img_frame::ImgFrame>(metadataPath.string(), config.compression, "video");
    }
#else
    if(!metadataPath.empty()) fail("RecordVideo of .mcap metadata requires protobuf support");
#endif
    filesOpen = true;
}

bool Session::writeVideo(const std::shared_ptr<Buffer>& message) {
    openWriters(message);
    if(!video) return true;
    ensureSpace(recordingDirectory(), message->getData().size());
    if(kind == FrameKind::IMAGE) {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        const auto image = std::dynamic_pointer_cast<ImgFrame>(message);
        if(!image) fail("Record video frame is not an ImgFrame");
        const auto width = image->getWidth();
        const auto height = image->getHeight();
        cv::Mat converted;
        cv::Mat frame;
        if(image->getType() == ImgFrame::Type::YUV400p) {
            const auto pixels = static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height);
            if(width == 0 || height == 0 || static_cast<std::uint64_t>(image->getData().size()) < pixels) {
                fail("Record YUV400p frame is smaller than width * height");
            }
            const cv::Mat gray(static_cast<int>(height), static_cast<int>(width), CV_8UC1, image->getData().data());
            converted.create(gray.size(), CV_8UC3);
            imgproc::grayToBgr(utility::constView(gray), utility::mutableView(converted));
            frame = converted;
        } else {
            const cv::Mat source = utility::getCvFrameView(*image);
            const bool grayscale = image->getType() == ImgFrame::Type::GRAY8 || image->getType() == ImgFrame::Type::RAW8;
            if(grayscale) {
                converted.create(source.size(), CV_8UC3);
                imgproc::grayToBgr(utility::constView(source), utility::mutableView(converted));
            } else if(!source.isContinuous()) {
                converted.create(source.size(), source.type());
                imgproc::Image unaligned;
                imgproc::copy(imgproc::alignedView(utility::constView(source), unaligned), utility::mutableView(converted));
            }
            frame = converted.empty() ? source : converted;
        }
        const auto area = static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height);
        const auto have = static_cast<std::uint64_t>(frame.total()) * static_cast<std::uint64_t>(frame.elemSize());
        const bool bgr = frame.type() == CV_8UC3 && frame.rows == static_cast<int>(height) && frame.cols == static_cast<int>(width);
        if(!bgr || area > std::numeric_limits<std::uint64_t>::max() / 3 || have != area * 3) {
            const auto typeName = magic_enum::enum_name(image->getType());
            const std::string name = typeName.empty() ? std::to_string(static_cast<int>(image->getType())) : std::string(typeName);
            fail("Record " + name + " cannot be written as video");
        }
        span<uint8_t> view(frame.data, frame.total() * frame.elemSize());
        video->write(view, static_cast<std::uint32_t>(frame.step));
    #ifdef DEPTHAI_ENABLE_PROTOBUF
        if(metadata) metadata->write(image->serializeProto(true));
    #endif
        return true;
#else
        fail("RecordVideo raw video requires OpenCV support");
#endif
    }
    auto view = message->getData();
    if(!video->write(view)) return false;  // The writer waits for a keyframe
    rememberH264(message);
#ifdef DEPTHAI_ENABLE_PROTOBUF
    if(metadata) {
        const auto encoded = std::dynamic_pointer_cast<EncodedFrame>(message);
        auto imageMeta = encoded->getImgFrameMeta();
        metadata->write(imageMeta.serializeProto(true));
    }
#endif
    return true;
}

void Session::writeRaw(const std::shared_ptr<Buffer>& message) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    (void)message;
    fail("RecordVideo of .dai frames requires protobuf support");
#else
    const auto sequence = message->getSequenceNum();
    if(sequence < 0) fail("Record sequenceNum " + std::to_string(sequence) + " is below 0");
    const auto directory = recordingDirectory() / config.stream;
    std::filesystem::create_directories(directory);
    const auto finalPath = directory / (config.stream + "_" + sequenceFileName(sequence) + ".dai");
    if(std::filesystem::exists(finalPath)) fail("Record file already exists: " + finalPath.filename().string());
    ensureSpace(directory, message->getData().size() + 4096);
    const auto temporary = std::filesystem::path(finalPath.string() + ".tmp");
    std::filesystem::remove(temporary);
    const auto serializable = std::dynamic_pointer_cast<ProtoSerializable>(message);
    if(!serializable) fail("Record frame cannot be saved as .dai");
    try {
        serializable->save(temporary);
    } catch(const std::exception&) {
        std::filesystem::remove(temporary);
        if(diskFull(directory, 1)) fail("Record storage is full");
        throw;
    }
    std::error_code error;
    std::filesystem::rename(temporary, finalPath, error);
    if(error) {
        std::filesystem::remove(temporary);
        if(isEnospace(error)) fail("Record storage is full");
        fail("Record failed to name " + finalPath.filename().string() + ": " + error.message());
    }
#endif
}

double Session::containerFps() {
    if(config.fpsExplicit || !config.measureFps) return platform.fps();
    return static_cast<double>(std::max(1u, measuredFps));
}

bool Session::needsMeasuredFps() const {
    return config.measureFps && !config.fpsExplicit && config.format == RecordFormat::VIDEO && !measuredReady;
}

unsigned Session::fpsFromHold() {
    std::vector<std::chrono::steady_clock::time_point> stamps;
    stamps.reserve(measuredHold.size());
    for(const auto& held : measuredHold) stamps.push_back(held.message->getTimestampDevice());
    return measuredContainerFps(stamps, platform.fps());
}

void Session::accountLeadingDrops() {
    if(leadingTaken) return;
    leadingTaken = true;
    addSkipped(leadingDrops);
    leadingDrops = 0;
    addSkipped(idrDrops);
    idrDrops = 0;
    addSkipped(inputDrops.exchange(0, std::memory_order_relaxed));
}

bool Session::writeFrame(const HeldFrame& held) {
    if(framesInSegment == 0) {
        accountLeadingDrops();
    } else {
        inputDrops.exchange(0, std::memory_order_relaxed);  // A drop after the first frame shows as a sequence gap
    }
    bool stored = true;
    try {
        const auto access = platform.access(*held.message);
        checkVideoShape(held.message);
        noteRate(held.bytes);
        if(config.format == RecordFormat::RAW_FRAMES) {
            noteSkip(held.message->getSequenceNum());
            writeRaw(held.message);
        } else {
            stored = writeVideo(held.message);
            if(stored) noteSkip(held.message->getSequenceNum());
        }
    } catch(const std::exception& error) {  // Also cv::Exception from the frame conversion or the writer
        if(fatal) throw;
        const std::string text = error.what();
        if(text.find("ENOSPC") != std::string::npos || text.find("No space") != std::string::npos || diskFull(recordingDirectory(), 1)) {
            fail("Record storage is full");
        }
        fail(text);
    }
    if(!stored) {
        addSkipped(1);
        node.pimpl->logger->debug("Record dropped frame {} until the segment keyframe", held.message->getSequenceNum());
        return false;
    }
    if(framesInSegment == 0) firstSeq = held.message->getSequenceNum();
    lastSeq = held.message->getSequenceNum();
    haveLast = true;
    if(framesInSegment < std::numeric_limits<std::int32_t>::max()) ++framesInSegment;
    node.pimpl->logger->debug("Record wrote frame {}", held.message->getSequenceNum());
    return true;
}

void Session::dropOldestIdle() {
    if(pretrigger.empty()) return;
    preBytes -= pretrigger.front().bytes;
    pretrigger.pop_front();
}

void Session::pushIdle(const HeldFrame& held) {
    {
        const auto access = platform.access(*held.message);
        rememberH264(held.message);
    }
    if(config.preTriggerFrames <= 0) return;
    const auto limit = config.maxPreTriggerBytes;
    if(!preTriggerChecked) {
        preTriggerChecked = true;
        const auto frames = static_cast<std::uint64_t>(config.preTriggerFrames);
        if(held.bytes > limit / frames) {
            const auto need =
                held.bytes > std::numeric_limits<std::uint64_t>::max() / frames ? std::string("more than uint64") : std::to_string(frames * held.bytes);
            fail("Record pre-trigger buffer " + need + " bytes exceeds " + std::to_string(limit));
        }
    }
    while(static_cast<std::int32_t>(pretrigger.size()) >= config.preTriggerFrames) dropOldestIdle();
    const auto overBudget = [&] { return held.bytes > limit || preBytes > limit - held.bytes; };
    bool droppedForBytes = false;
    while(!pretrigger.empty() && overBudget()) {
        dropOldestIdle();
        droppedForBytes = true;
    }
    if(overBudget()) {
        droppedForBytes = true;
    } else {
        HeldFrame kept = held;
        kept.message = platform.keep(held.message);
        pretrigger.push_back(std::move(kept));
        preBytes += held.bytes;
    }
    if(droppedForBytes && !preFullWarned) {
        preFullWarned = true;
        node.pimpl->logger->warn("Record pre-trigger buffer full");
    }
}

bool Session::isAvc(const std::shared_ptr<Buffer>& message) const {
    if(config.format != RecordFormat::VIDEO) return false;
    const auto encoded = std::dynamic_pointer_cast<EncodedFrame>(message);
    return encoded && encoded->getProfile() == EncodedFrame::Profile::AVC;
}

bool Session::isIdrFrame(const std::shared_ptr<Buffer>& message) {
    if(!isAvc(message)) return false;
    const auto access = platform.access(*message);
    return utility::EncodedVideoRecorder::containsIdr(message->getData());
}

void Session::rememberH264(const std::shared_ptr<Buffer>& message) {
    if(!isAvc(message)) return;
    const auto sets = utility::EncodedVideoRecorder::peekH264ParameterSets(message->getData());
    if(!sets.sps.empty()) h264Sps = sets.sps;
    if(!sets.pps.empty()) h264Pps = sets.pps;
}

void Session::dropUntilKeyframe(const HeldFrame& held) {
    {
        const auto access = platform.access(*held.message);
        rememberH264(held.message);
    }
    if(idrDrops < std::numeric_limits<std::uint64_t>::max()) ++idrDrops;
    node.pimpl->logger->debug("Record dropped frame {} until the segment keyframe", held.message->getSequenceNum());
}

void Session::moveIncoming() {
    for(auto& frame : incoming) pending.push_back(std::move(frame));
    incoming.clear();
}

void Session::handoffIncoming() {
    if(pretriggerRemaining != 0) return;
    moveIncoming();
}

bool Session::sizeReached() const {
    if(maxSizeKbLimit <= 0) return false;
    return segmentBytes >= static_cast<std::uint64_t>(maxSizeKbLimit) * 1024ULL;
}

void Session::dropUndecodablePretrigger() {
    if(config.format != RecordFormat::VIDEO) {
        waitingForIdr = false;
        return;
    }
    if(pending.empty() || !isAvc(pending.front().message)) {
        waitingForIdr = pending.empty();
        return;
    }
    std::deque<HeldFrame> kept;
    bool seenIdr = false;
    for(auto& held : pending) {
        if(!seenIdr && !isIdrFrame(held.message)) {
            dropUntilKeyframe(held);
            continue;
        }
        seenIdr = true;
        kept.push_back(std::move(held));
    }
    pending = std::move(kept);
    pretriggerRemaining = pending.size();
    waitingForIdr = !seenIdr;
}

bool Session::pastDuration(std::chrono::steady_clock::time_point received) const {
    if(maxDurationLimit < 0 || phase != Phase::RECORDING) return false;
    return received >= segmentStart + std::chrono::milliseconds(maxDurationLimit);
}

void Session::beginSegment(std::int32_t maxFrames, std::int32_t maxDurationMs, std::int32_t maxSizeKb, bool manual) {
    ++segmentIndex;
    phase = Phase::RECORDING;
    segmentStart = std::chrono::steady_clock::now();
    maxFramesLimit = maxFrames;
    maxDurationLimit = maxDurationMs;
    maxSizeKbLimit = maxSizeKb;
    segmentBytes = 0;
    framesInSegment = 0;
    skipped = 0;
    firstSeq = -1;
    lastSeq = -1;
    haveLast = false;
    rateWarned = false;
    videoShapeSet = false;
    videoOpened = false;
    filesOpen = false;
    stopRequested = false;
    measuredHold.clear();
    measuredReady = !config.measureFps || config.fpsExplicit;
    if(!measuredReady) measuredFps = 0;
    leadingTaken = false;
    explicitDrops = 0;
    dropWarned = false;
    idrDrops = 0;
    if(maxFrames > 0) {
        while(static_cast<std::int32_t>(pretrigger.size()) > maxFrames) dropOldestIdle();
    }
    if(maxSizeKb > 0) {
        const auto budget = static_cast<std::uint64_t>(maxSizeKb) * 1024ULL;
        while(pretrigger.size() > 1 && preBytes > budget) dropOldestIdle();
    }
    pending = std::move(pretrigger);
    pretrigger.clear();
    preBytes = 0;
    pretriggerRemaining = pending.size();
    incoming.clear();
    dropUndecodablePretrigger();
    leadingDrops = inputDrops.exchange(0, std::memory_order_relaxed);
    if(manual && config.format == RecordFormat::VIDEO) platform.manualStart();
    publish(RecordStatus::State::STARTED, "", false, segmentStart);
    writeMarker("open");
}

void Session::flushMeasuredHold() {
    if(measuredHold.empty()) return;
    if(!measuredReady) {
        measuredFps = fpsFromHold();
        measuredReady = true;
    }
    std::deque<HeldFrame> held;
    held.swap(measuredHold);
    bool stopped = false;
    for(auto& frame : held) {
        if(stopped) {
            pushIdle(frame);
            continue;
        }
        if(!writeFrame(frame)) continue;
        segmentBytes += frame.bytes;
        if((maxFramesLimit > 0 && framesInSegment >= maxFramesLimit) || sizeReached()) stopped = true;
    }
}

void Session::closeSegment() {
    if(phase != Phase::RECORDING) {
        stopRequested = false;
        return;
    }
    const auto stoppedAt = std::chrono::steady_clock::now();
    flushMeasuredHold();
    if(!leadingTaken) {
        accountLeadingDrops();
    } else {
        addSkipped(inputDrops.exchange(0, std::memory_order_relaxed));
    }
    warnDrops();
    std::string closeFailure;
    const bool mp4Ok = closeFilesQuiet(&closeFailure);
    if(!closeFailure.empty()) {
        if(videoOpened) closeFailure += mp4Ok ? "; mp4 close succeeded" : "; mp4 close failed";
        fail(closeFailure);
    }
    removeMarker();
    publish(RecordStatus::State::STOPPED, "", false, stoppedAt);
    phase = Phase::IDLE;
    lastClosedSegment = segmentIndex;
    stopRequested = false;
    maxFramesLimit = -1;
    maxDurationLimit = -1;
    maxSizeKbLimit = -1;
    pretriggerRemaining = 0;
    videoShapeSet = false;
}

void Session::moveRestToIdle() {
    for(const auto& frame : pending) pushIdle(frame);
    pending.clear();
    for(const auto& frame : incoming) pushIdle(frame);
    incoming.clear();
    pretriggerRemaining = 0;
}

void Session::writeOne() {
    HeldFrame held = std::move(pending.front());
    pending.pop_front();
    const bool counted = pretriggerRemaining > 0;
    if(counted) --pretriggerRemaining;
    const bool avc = isAvc(held.message);
    const bool idr = avc && isIdrFrame(held.message);
    if(pastDuration(held.received)) {
        closeSegment();
        node.pimpl->logger->debug("Record idle frame {}", held.message->getSequenceNum());
        pushIdle(held);
        moveRestToIdle();
        return;
    }
    if(waitingForIdr) {
        if(avc && !idr) {
            dropUntilKeyframe(held);
            handoffIncoming();
            return;
        }
        waitingForIdr = false;
    }
    if(needsMeasuredFps()) {
        if(counted) ++pretriggerRemaining;
        measuredHold.push_back(std::move(held));
        const bool enough = measuredHold.size() >= 10 || (maxFramesLimit > 0 && static_cast<std::int32_t>(measuredHold.size()) >= maxFramesLimit);
        if(!enough) return;
        measuredFps = fpsFromHold();
        measuredReady = true;
        for(auto it = measuredHold.rbegin(); it != measuredHold.rend(); ++it) pending.push_front(std::move(*it));
        measuredHold.clear();
        if(pretriggerRemaining == 0) handoffIncoming();
        held = std::move(pending.front());
        pending.pop_front();
        if(pretriggerRemaining > 0) --pretriggerRemaining;
    }
    if(!writeFrame(held)) {
        handoffIncoming();
        return;
    }
    segmentBytes += held.bytes;
    if((maxFramesLimit > 0 && framesInSegment >= maxFramesLimit) || sizeReached()) {
        closeSegment();
        moveRestToIdle();
        return;
    }
    handoffIncoming();
}

void Session::pullIncoming() {
    while(auto message = input.tryGet<Buffer>()) {
        accept(message);
        incoming.push_back(HeldFrame{message, std::chrono::steady_clock::now(), message->getData().size()});
    }
}

void Session::apply(const std::shared_ptr<RecordControl>& command) {
    if(!command) return;
    if(command->command == RecordControl::Command::STOP) {
        if(phase == Phase::IDLE) {
            node.pimpl->logger->debug("Record ignored stop");
        } else {
            stopRequested = true;
        }
        return;
    }
    if(command->command != RecordControl::Command::START) fail("Record invalid control command");
    if(phase == Phase::RECORDING || stopRequested) {
        node.pimpl->logger->warn("Record start ignored");
        return;
    }
    if(command->maxFrames == 0 || command->maxDurationMs == 0 || command->maxSizeKb == 0) {
        node.pimpl->logger->warn("Record limit of 0 ignored");
        return;
    }
    beginSegment(command->maxFrames, command->maxDurationMs, command->maxSizeKb, true);
}

void Session::flushPending() {
    if(pending.empty() && !incoming.empty()) pending.swap(incoming);
    while(phase == Phase::RECORDING && !pending.empty()) writeOne();
}

void Session::drainControls() {
    while(auto command = control.tryGet<RecordControl>()) {
        if(!node.mainLoop()) break;
        if(stopRequested && phase == Phase::RECORDING) {
            flushPending();
            closeSegment();
        }
        if(!node.mainLoop()) break;
        apply(command);
    }
}

void Session::noteFrame(const std::shared_ptr<Buffer>& message, std::chrono::steady_clock::time_point received) {
    accept(message);
    HeldFrame held{message, received, message->getData().size()};
    if(phase == Phase::IDLE) {
        node.pimpl->logger->debug("Record idle frame {}", message->getSequenceNum());
        pushIdle(held);
        return;
    }
    if(pastDuration(received)) {
        closeSegment();
        node.pimpl->logger->debug("Record idle frame {}", message->getSequenceNum());
        pushIdle(held);
        return;
    }
    pending.push_back(std::move(held));
}

void Session::onPipelineStop() {
    if(fatal) {
        removeEmptyRecordingTree();
        return;
    }
    if(phase == Phase::RECORDING) {
        flushPending();
        if(phase == Phase::RECORDING) {
            while(auto message = std::dynamic_pointer_cast<Buffer>(MessageQueueAccess::popQueued(input))) {  // The input is closed: its getters throw
                noteFrame(message, std::chrono::steady_clock::now());
            }
            flushPending();
            if(phase == Phase::RECORDING) closeSegment();
        }
    } else {
        pretrigger.clear();
        preBytes = 0;
        removeMarker();
    }
    removeEmptyRecordingTree();
}

void Session::run() {
    try {
        if(!config.waitForTrigger) beginSegment(-1, -1, -1, false);
        while(node.mainLoop() && !fatal) {
            try {
                drainControls();
                if(phase == Phase::RECORDING && pretriggerRemaining > 0 && !stopRequested) pullIncoming();
                if(pending.empty() && !measuredHold.empty() && needsMeasuredFps()) moveIncoming();
                if(!pending.empty()) {
                    writeOne();
                    continue;
                }
                if(stopRequested && phase == Phase::RECORDING) {
                    closeSegment();
                    continue;
                }
                if(pastDuration(std::chrono::steady_clock::now())) {
                    closeSegment();
                    continue;
                }
                if(auto message = input.tryGet<Buffer>()) {
                    noteFrame(message, std::chrono::steady_clock::now());
                    continue;
                }
                std::this_thread::sleep_for(config.idleSleep);
            } catch(const MessageQueue::QueueException&) {
                break;
            }
        }
        onPipelineStop();
    } catch(const MessageQueue::QueueException&) {
        throw;
    } catch(const std::exception& error) {
        if(fatal) throw;
        fail(error.what());  // An error outside the frame writes: still a FAILED status
    }
}

}  // namespace record
}  // namespace dai
