extern "C" const char* __asan_default_options() {
    return "detect_container_overflow=0";
}

#include <algorithm>
#include <atomic>
#include <fstream>
#include <optional>
#include <regex>
#include <set>
#include <thread>

#include "../../../helpers/replay_test_support.hpp"
#include "depthai/modelzoo/Zoo.hpp"
#include "depthai/nn_archive/NNArchive.hpp"
#include "depthai/pipeline/node/IMU.hpp"
#include "depthai/pipeline/node/NeuralNetwork.hpp"
#include "depthai/utility/Compression.hpp"

using Catch::Matchers::ContainsSubstring;
using record_test::deleteRecording;
using record_test::LineLevel;
using record_test::timestampMs;
using replay_test::buildCamera;
using replay_test::CacheKind;
using replay_test::clearReplayCache;
using replay_test::countKind;
using replay_test::DecodeMode;
using replay_test::DeviceReplay;
using replay_test::FrameFill;
using replay_test::getReplayCacheInfo;
using replay_test::hashDir;
using replay_test::hashFile;
using replay_test::HostReplay;
using replay_test::Location;
using replay_test::makeDaiDir;
using replay_test::makeDaiFrame;
using replay_test::makeDeviceSource;
using replay_test::makeHolisticDir;
using replay_test::makeTar;
using replay_test::meanY;
using replay_test::pixelsEqual;
using replay_test::rangeSeq;
using replay_test::rangeTs;
using replay_test::replayDataAvailable;
using replay_test::replayDataRoot;
using replay_test::resetReplayCacheLimit;
using replay_test::setArchiveEntry;
using replay_test::setDecodeMode;
using replay_test::setFast;
using replay_test::setFps;
using replay_test::setLoop;
using replay_test::setMetadataFile;
using replay_test::setOutFrameType;
using replay_test::setPersistentUpload;
using replay_test::setReplayCacheLimit;
using replay_test::setReplayFile;
using replay_test::setRunOnHost;
using replay_test::setSource;
using replay_test::setStopPipelineAtEnd;
using replay_test::takeFrames;
using replay_test::TarKind;

namespace {

constexpr const char* kHolisticConfig =
    R"({"outputDir":".","videoEncoding":{"enabled":true,"bitrate":0,"profile":"H264_MAIN","lossless":false,"quality":80},"compressionLevel":3,"syncCameraOutputs":true,"format":"VIDEO","streams":{"CameraCAM_A":{"fps":30},"CameraCAM_B":{"fps":30},"CameraCAM_C":{"fps":30}}})";

constexpr const char* kHolisticConfigNoStreams =
    R"({"outputDir":".","videoEncoding":{"enabled":true,"bitrate":0,"profile":"H264_MAIN","lossless":false,"quality":80},"compressionLevel":3,"syncCameraOutputs":true,"format":"VIDEO"})";

struct Play {
    std::shared_ptr<dai::node::ReplayVideo> node;
    std::shared_ptr<dai::MessageQueue> out;
};

void requireData() {
    if(!replayDataAvailable()) SKIP("needs the generated data");
}

void requireStart(dai::Pipeline& pipeline, DeviceReplay& fx, const char* text = nullptr) {
    if(text == nullptr) {
        REQUIRE_THROWS(pipeline.start());
    } else {
        REQUIRE_THROWS_WITH(pipeline.start(), ContainsSubstring(text));
    }
    fx.reopenIfClosed();
}

Play addPlay(dai::Pipeline& pipeline, const std::filesystem::path& source, bool persistent, Location location = Location::HOST) {
    Play play;
    play.node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*play.node);
    setSource(*play.node, source, location);
    setLoop(*play.node, false);
    setStopPipelineAtEnd(*play.node, false);
    setFps(*play.node, 0.f);
    setPersistentUpload(*play.node, persistent);
    play.out = play.node->out.createOutputQueue(16, true);
    return play;
}

std::filesystem::path makeFrames(const std::filesystem::path& dir, int width, int height, int count, FrameFill fill = {}) {
    makeDaiDir(dir, width, height, rangeSeq(count), rangeTs(count), fill);
    return dir;
}

std::set<std::string> sourceHashes(const std::shared_ptr<dai::Device>& device) {
    return replay_test::hashesOf(getReplayCacheInfo(*device), CacheKind::SOURCE);
}

int replayLogCount(const DeviceReplay& fx, const std::string& needle) {
    return std::max(fx.devLog.countSubstring(needle), fx.hostLog.countSubstring(needle));
}

int replayLogCount(const DeviceReplay& fx, LineLevel level, const std::string& needle) {
    return std::max(fx.devLog.count(level, needle), fx.hostLog.count(level, needle));
}

const dai::ReplayCacheEntry* entryWith(const dai::ReplayCacheInfo& info, CacheKind kind, const std::string& hash) {
    for(const auto& entry : info.entries) {
        if(entry.kind == kind && entry.sourceHash == hash) return &entry;
    }
    return nullptr;
}

void saveShortFrame(const std::filesystem::path& path, std::int64_t sequence) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::NV12);
    frame->setWidth(64);
    frame->setHeight(48);
    frame->setData(std::vector<std::uint8_t>(100, 7));
    frame->setSequenceNum(sequence);
    const auto when = record_test::steadyAtMs(sequence * 100);
    frame->setTimestamp(when);
    frame->setTimestampDevice(when);
    frame->save(path);
}

std::string cameraInfoFor(DeviceReplay& fx) {
    if(fx.device->getConnectedCameras().size() < 3) return {};
    static std::string cached;
    if(!cached.empty()) return cached;
    record_test::TempDir scratch;
    dai::Pipeline recording(fx.device);
    dai::RecordConfig config;
    config.outputDir = scratch.path;
    config.format = dai::RecordFormat::RAW_FRAMES;
    for(const auto socket : {dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        auto camera = recording.create<dai::node::Camera>()->build(socket);
        auto* output = camera->requestOutput({1280, 720}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 10.f);
        (void)output->createOutputQueue(4, false);
    }
    recording.enableHolisticRecord(config);
    recording.start();
    std::this_thread::sleep_for(std::chrono::seconds(1));
    recording.stop();
    std::regex name("^recording_.*\\.tar\\.gz$");
    std::filesystem::path tar;
    for(const auto& entry : std::filesystem::directory_iterator(scratch.path)) {
        if(entry.is_regular_file() && std::regex_match(entry.path().filename().string(), name)) tar = entry.path();
    }
    REQUIRE(!tar.empty());
    const auto bytes = dai::utility::readFileInArchive(tar, "camera_info.json");
    cached.assign(bytes.begin(), bytes.end());
    fx.reopenIfClosed();
    return cached;
}

}  // namespace

TEST_CASE("VA1 three frames upload one source entry", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    auto play = addPlay(pipeline, dir, true);
    pipeline.start();
    CHECK(takeFrames(play.out, 3).size() == 3);
    fx.stop();
    const auto hash = hashDir(dir);
    CHECK(replayLogCount(fx, LineLevel::INFO, "Replay cache upload " + hash) >= 1);
    CHECK(sourceHashes(fx.device) == std::set<std::string>{hash});
}

TEST_CASE("VA2 the second run hits the cache", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        pipeline.start();
        CHECK(takeFrames(play.out, 3).size() == 3);
        fx.stop();
    }
    auto& pipeline = fx.nextPipeline();
    const auto hash = hashDir(dir);
    const auto beforeInfo = getReplayCacheInfo(*fx.device);
    const auto* before = entryWith(beforeInfo, CacheKind::SOURCE, hash);
    REQUIRE(before != nullptr);
    const auto used = before->lastUseMs;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const int uploads = replayLogCount(fx, "Replay cache upload");
    auto play = addPlay(pipeline, dir, true);
    pipeline.start();
    CHECK(takeFrames(play.out, 3).size() == 3);
    const auto afterInfo = getReplayCacheInfo(*fx.device);
    const auto* after = entryWith(afterInfo, CacheKind::SOURCE, hash);
    REQUIRE(after != nullptr);
    CHECK(after->lastUseMs > used);
    CHECK(replayLogCount(fx, "Replay cache hit " + hash) >= 1);
    CHECK(replayLogCount(fx, "Replay cache upload") == uploads);
    fx.stop();
}

TEST_CASE("VA3 a changed frame uploads a new hash", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        pipeline.start();
        CHECK(takeFrames(play.out, 3).size() == 3);
        fx.stop();
    }
    const auto first = hashDir(dir);
    auto loaded = record_test::loadImg(dir / "cam_0.dai");
    REQUIRE(loaded != nullptr);
    auto bytes = std::vector<std::uint8_t>(loaded->getData().begin(), loaded->getData().end());
    REQUIRE(!bytes.empty());
    bytes[0] = static_cast<std::uint8_t>(bytes[0] ^ 0x1u);
    loaded->setData(bytes);
    loaded->save(dir / "cam_0.dai");
    auto& pipeline = fx.nextPipeline();
    auto play = addPlay(pipeline, dir, true);
    pipeline.start();
    CHECK(takeFrames(play.out, 3).size() == 3);
    const auto second = hashDir(dir);
    CHECK(second != first);
    CHECK(replayLogCount(fx, LineLevel::INFO, "Replay cache upload " + second) >= 1);
    CHECK(sourceHashes(fx.device) == std::set<std::string>({first, second}));
    fx.stop();
}

TEST_CASE("VA12 three directories evict down to the two that fit", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 3000000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirB = makeFrames(fx.dir.path / "B", 640, 480, 3, FrameFill::plainYuv(20, 128, 128));
    const auto dirC = makeFrames(fx.dir.path / "C", 640, 480, 3, FrameFill::plainYuv(30, 128, 128));
    const std::vector<std::filesystem::path> order{dirA, dirB, dirC, dirB, dirA};
    const std::vector<std::set<std::string>> expected{
        {hashDir(dirA)}, {hashDir(dirA), hashDir(dirB)}, {hashDir(dirB), hashDir(dirC)}, {hashDir(dirB), hashDir(dirC)}, {hashDir(dirA), hashDir(dirB)}};
    for(std::size_t step = 0; step < order.size(); ++step) {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, order[step], true);
        pipeline.start();
        CHECK(takeFrames(play.out, 3).size() == 3);
        fx.stop();
        CHECK(sourceHashes(fx.device) == expected[step]);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        fx.pipeline->stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
}

TEST_CASE("VA20 clear removes the uploaded entry", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    auto play = addPlay(pipeline, dir, true);
    (void)play;
    pipeline.start();
    REQUIRE_FALSE(getReplayCacheInfo(*fx.device).entries.empty());
    fx.stop();
    fx.reopenIfClosed();
    REQUIRE_FALSE(getReplayCacheInfo(*fx.device).entries.empty());
    clearReplayCache(*fx.device);
    CHECK(getReplayCacheInfo(*fx.device).entries.empty());
}

TEST_CASE("VA21 an entry in use survives clear", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "A", 64, 48, 3);
    auto play = addPlay(pipeline, dir, true);
    pipeline.start();
    REQUIRE(takeFrames(play.out, 1).size() == 1);
    const auto during = getReplayCacheInfo(*fx.device);
    const auto* live = entryWith(during, CacheKind::SOURCE, hashDir(dir));
    REQUIRE(live != nullptr);
    CHECK(live->inUse);
    clearReplayCache(*fx.device);
    CHECK(entryWith(getReplayCacheInfo(*fx.device), CacheKind::SOURCE, hashDir(dir)) != nullptr);
    fx.stop();
}

TEST_CASE("VA27 a device source is not uploaded", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    const auto devicePath = makeDeviceSource(fx, dir);
    auto& pipeline = fx.begin();
    const int uploads = replayLogCount(fx, "upload");
    auto play = addPlay(pipeline, devicePath, false, Location::DEVICE);
    setPersistentUpload(*play.node, false);
    pipeline.start();
    auto frames = takeFrames(play.out, 3);
    CHECK(frames.size() == 3);
    CHECK(frames[0]->getSequenceNum() == 0);
    CHECK(frames[2]->getSequenceNum() == 2);
    fx.stop();
    CHECK(countKind(getReplayCacheInfo(*fx.device), CacheKind::SOURCE) == 0);
    CHECK(replayLogCount(fx, "upload") == uploads);
    deleteRecording(*fx.device, std::filesystem::path(devicePath).parent_path().filename().string());
}

TEST_CASE("VA32 the default upload keeps the entry at stop", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    Play play;
    play.node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*play.node);
    setSource(*play.node, dir, Location::HOST);
    setLoop(*play.node, false);
    setStopPipelineAtEnd(*play.node, false);
    setFps(*play.node, 0.f);
    play.out = play.node->out.createOutputQueue(16, true);
    pipeline.start();
    REQUIRE(takeFrames(play.out, 1).size() == 1);
    const auto during = getReplayCacheInfo(*fx.device);
    const auto* live = entryWith(during, CacheKind::SOURCE, hashDir(dir));
    REQUIRE(live != nullptr);
    CHECK(live->inUse);
    fx.stop();
    CHECK(sourceHashes(fx.device).count(hashDir(dir)) == 1);
    CHECK(replayLogCount(fx, "Replay cache upload") == 1);
}

TEST_CASE("VA31 device replay does not upload an open host recording", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    std::ofstream(dir / ".dai_closed_cam") << "open";
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, true);
    (void)play;
    requireStart(pipeline, fx, "recording is still open");
    CHECK(fx.devLog.countSubstring("Replay cache upload") == 0);
    CHECK(getReplayCacheInfo(*fx.device).entries.empty());
}

using record_test::loadImg;
using replay_test::frameBytes;
using replay_test::near;
using replay_test::pixelsWithin;
using replay_test::writeMeta;

namespace {

int needleCount(const DeviceReplay& fx, const std::string& needle) {
    const int onDevice = fx.devLog.countSubstring(needle);
    const int onHost = fx.hostLog.countSubstring(needle);
    if(onDevice == 0) return onHost;
    if(onHost == 0) return onDevice;
    return std::max(onDevice, onHost);
}

void dropPipeline(DeviceReplay& fx) {
    try {
        if(fx.pipeline && fx.pipeline->isRunning()) fx.pipeline->stop();
    } catch(const std::exception&) {
    }
    try {
        fx.reopenIfClosed();
    } catch(const std::exception&) {
    }
    if(fx.recordings) {
        fx.recordings->release();
        fx.recordings.reset();
    }
    fx.cache.unwatch();
    fx.pipeline.reset();
}

std::filesystem::path videoFile(const char* name) {
    requireData();
    return replayDataRoot() / name;
}

std::shared_ptr<dai::ImgFrame> cloneFrame(const dai::ImgFrame& frame) {
    auto copy = std::make_shared<dai::ImgFrame>();
    const auto data = frame.getData();
    copy->setData(std::vector<std::uint8_t>(data.begin(), data.end()));
    copy->fb = frame.fb;
    copy->transformation = frame.transformation;
    copy->setSequenceNum(frame.getSequenceNum());
    copy->setTimestamp(frame.getTimestamp());
    copy->setTimestampDevice(frame.getTimestampDevice());
    return copy;
}

std::vector<std::shared_ptr<dai::ImgFrame>> playSource(DeviceReplay& fx, const std::filesystem::path& source, bool onHost, int count, bool preDecode) {
    dropPipeline(fx);
    auto& pipeline = fx.begin();
    auto node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*node);
    setSource(*node, source);
    setFast(*node);
    if(preDecode) setDecodeMode(*node, DecodeMode::PRE_DECODE);
    if(onHost) setRunOnHost(*node, true);
    auto out = node->out.createOutputQueue(16, true);
    pipeline.start();
    auto frames = takeFrames(out, count);
    fx.stop();
    std::vector<std::shared_ptr<dai::ImgFrame>> clones;
    clones.reserve(frames.size());
    for(const auto& frame : frames) clones.push_back(cloneFrame(*frame));
    return clones;
}

void checkMeanY(const std::vector<std::shared_ptr<dai::ImgFrame>>& frames, double tolerance) {
    REQUIRE(frames.size() == 30);
    for(int index = 0; index < 30; ++index) {
        CHECK(near(meanY(*frames[static_cast<std::size_t>(index)]), 16.0 + 7.0 * index, tolerance));
    }
}

std::filesystem::path defectiveFrames(const std::filesystem::path& dir, int which) {
    makeDaiDir(dir, 64, 48, rangeSeq(3), rangeTs(3));
    saveShortFrame(dir / ("cam_" + std::to_string(which) + ".dai"), which);
    return dir;
}

bool planeBytesAre(const dai::ImgFrame& frame, std::uint8_t value, bool chroma) {
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const int stride = std::max(static_cast<int>(frame.getStride()), width);
    const auto data = frame.getData();
    const int rows = chroma ? height / 2 : height;
    const int offset = chroma ? (frame.fb.p2Offset > 0 ? static_cast<int>(frame.fb.p2Offset) : height * stride) : 0;
    for(int row = 0; row < rows; ++row) {
        for(int col = 0; col < width; ++col) {
            const auto at = static_cast<std::size_t>(offset + row * stride + col);
            if(at >= data.size() || data[at] != value) return false;
        }
    }
    return true;
}

void skipUnlessThree(dai::Device& device) {
    if(device.getConnectedCameras().size() < 3) SKIP("fewer than three cameras");
}

std::filesystem::path makeHolistic(DeviceReplay& fx, const std::string& config) {
    skipUnlessThree(*fx.device);
    requireData();
    const auto info = cameraInfoFor(fx);
    if(info.empty()) SKIP("fewer than three cameras");
    const auto dir = fx.dir.path / "holistic";
    makeHolisticDir(dir, config, info);
    return dir;
}

std::shared_ptr<dai::MessageQueue> addCamera(dai::Pipeline& pipeline,
                                             dai::CameraBoardSocket socket,
                                             std::pair<std::uint32_t, std::uint32_t> size,
                                             dai::ImgFrame::Type type) {
    auto camera = pipeline.create<dai::node::Camera>()->build(socket);
    auto* output = camera->requestOutput(size, type, dai::ImgResizeMode::CROP, 30.f);
    return output->createOutputQueue(100, true);
}

std::vector<std::shared_ptr<dai::ImgFrame>> takeFor(dai::MessageQueue& queue, int count, std::chrono::milliseconds timeout) {
    std::vector<std::shared_ptr<dai::ImgFrame>> frames;
    frames.reserve(static_cast<std::size_t>(count));
    for(int index = 0; index < count; ++index) {
        auto frame = record_test::getFor<dai::ImgFrame>(queue, timeout);
        REQUIRE(frame != nullptr);
        frames.push_back(frame);
    }
    return frames;
}

void checkMeta60(const std::vector<std::shared_ptr<dai::ImgFrame>>& frames) {
    REQUIRE(frames.size() == 60);
    for(int index = 0; index < 60; ++index) {
        const auto expected = static_cast<std::int64_t>(1000 + 33 * index);
        CHECK(frames[static_cast<std::size_t>(index)]->getSequenceNum() == index);
        CHECK(timestampMs(frames[static_cast<std::size_t>(index)]->getTimestamp()) == expected);
        CHECK(timestampMs(frames[static_cast<std::size_t>(index)]->getTimestampDevice()) == expected);
    }
}

void checkSizeAndGap(const std::vector<std::shared_ptr<dai::ImgFrame>>& frames) {
    REQUIRE(frames.size() == 60);
    CHECK(frames[0]->getWidth() == 1920);
    CHECK(frames[0]->getHeight() == 1080);
    double sum = 0.0;
    for(int index = 1; index < 60; ++index) {
        sum += static_cast<double>(timestampMs(frames[static_cast<std::size_t>(index)]->getTimestampDevice())
                                   - timestampMs(frames[static_cast<std::size_t>(index - 1)]->getTimestampDevice()));
    }
    CHECK(std::fabs(sum / 59.0 - 33.0) <= 2.0);
}

void checkExactB(const std::vector<std::shared_ptr<dai::ImgFrame>>& frames) {
    REQUIRE(frames.size() == 60);
    const auto expected = dai::ImgTransformation(1920, 1080, record_test::intrinsicsT(1920, 1080));
    for(int index = 0; index < 60; ++index) {
        const auto& frame = *frames[static_cast<std::size_t>(index)];
        const auto packed = frameBytes(1920, 1080, index, dai::ImgFrame::Type::NV12, FrameFill::plainYuv(80, 128, 128));
        CHECK(frame.getSequenceNum() == index);
        const auto ts = static_cast<std::int64_t>(1000 + 33 * index);
        CHECK(timestampMs(frame.getTimestamp()) == ts);
        CHECK(timestampMs(frame.getTimestampDevice()) == ts);
        CHECK(pixelsEqual(frame, packed, 1920, 1080, dai::ImgFrame::Type::NV12));
        CHECK(frame.transformation.getSourceIntrinsicMatrix() == expected.getSourceIntrinsicMatrix());
        CHECK(frame.transformation.getTransformationMatrix() == expected.getTransformationMatrix());
    }
}

void checkImu(dai::MessageQueue& queue) {
    for(int index = 0; index < 10; ++index) {
        auto imu = record_test::getFor<dai::IMUData>(queue, std::chrono::seconds(60));
        REQUIRE(imu != nullptr);
        const auto expected = static_cast<std::int64_t>(index) * 100;
        CHECK(imu->getSequenceNum() == index);
        CHECK(timestampMs(imu->getTimestamp()) == expected);
        CHECK(timestampMs(imu->getTimestampDevice()) == expected);
        REQUIRE(!imu->packets.empty());
        const auto& report = imu->packets.front().acceleroMeter;
        CHECK(report.getSequenceNum() == index);
        CHECK(report.timestamp.sec == expected / 1000);
        CHECK(report.timestamp.nsec == (expected % 1000) * 1000000);
        CHECK(report.tsDevice.sec == expected / 1000);
        CHECK(report.tsDevice.nsec == (expected % 1000) * 1000000);
    }
}

struct HolisticOptions {
    bool camA = false;
    bool camB = false;
    bool camC = false;
    bool imu = false;
    bool meanB = false;
    bool exactB = false;
    bool sizeAndGapC = false;
    bool cacheStream = false;
    bool cachePredecode = false;
    bool cachePersistent = false;
    bool oneReplayVideo = false;
    bool metadataOnDevice = false;
};

void runHolistic(DeviceReplay& fx, const std::filesystem::path& recording, const HolisticOptions& options) {
    dropPipeline(fx);
    auto& pipeline = fx.begin();
    std::shared_ptr<dai::MessageQueue> queueA;
    std::shared_ptr<dai::MessageQueue> queueB;
    std::shared_ptr<dai::MessageQueue> queueC;
    std::shared_ptr<dai::MessageQueue> queueImu;
    if(options.camA) queueA = addCamera(pipeline, dai::CameraBoardSocket::CAM_A, {1920, 1080}, dai::ImgFrame::Type::NV12);
    if(options.camB) queueB = addCamera(pipeline, dai::CameraBoardSocket::CAM_B, {1920, 1080}, dai::ImgFrame::Type::NV12);
    if(options.camC) queueC = addCamera(pipeline, dai::CameraBoardSocket::CAM_C, {1920, 1080}, dai::ImgFrame::Type::NV12);
    if(options.imu) {
        auto imu = pipeline.create<dai::node::IMU>();
        imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 100);
        queueImu = imu->out.createOutputQueue(100, true);
    }
    pipeline.enableHolisticReplay(recording.string());
    pipeline.start();
    if(queueA) checkMeta60(takeFor(*queueA, 60, std::chrono::seconds(60)));
    if(queueB) {
        auto frames = takeFor(*queueB, 60, std::chrono::seconds(60));
        checkMeta60(frames);
        if(options.meanB) {
            for(const auto& frame : frames) CHECK(near(meanY(*frame), 80.0, 1.0));
        }
        if(options.exactB) checkExactB(frames);
    }
    if(queueC) {
        auto frames = takeFor(*queueC, 60, std::chrono::seconds(60));
        checkMeta60(frames);
        if(options.sizeAndGapC) checkSizeAndGap(frames);
    }
    if(queueImu) checkImu(*queueImu);
    if(options.oneReplayVideo) {
        int videos = 0;
        for(const auto& node : pipeline.getAllNodes()) {
            if(std::dynamic_pointer_cast<dai::node::ReplayVideo>(node)) ++videos;
        }
        CHECK(videos == 1);
    }
    if(options.metadataOnDevice) {
        int found = 0;
        bool onHost = true;
        for(const auto& node : pipeline.getAllNodes()) {
            if(auto meta = std::dynamic_pointer_cast<dai::node::ReplayMetadataOnly>(node)) {
                ++found;
                onHost = meta->runOnHost();
            }
        }
        CHECK(found == 1);
        CHECK(onHost == false);
    }
    if(options.cacheStream) {
        const auto during = getReplayCacheInfo(*fx.device);
        CHECK(countKind(during, CacheKind::SOURCE) == 1);
        CHECK(countKind(during, CacheKind::DECODED) == 0);
    }
    if(options.cachePredecode) CHECK(countKind(getReplayCacheInfo(*fx.device), CacheKind::DECODED) == 2);
    fx.stop();
    if(options.cacheStream) CHECK(getReplayCacheInfo(*fx.device).entries.empty());
    if(options.cachePersistent) CHECK(countKind(getReplayCacheInfo(*fx.device), CacheKind::SOURCE) == 1);
    if(options.cacheStream || options.cachePersistent) CHECK(needleCount(fx, "Replay cache upload") == 1);
}

HolisticOptions vc1Options() {
    HolisticOptions options;
    options.camA = true;
    options.camB = true;
    options.camC = true;
    options.imu = true;
    options.meanB = true;
    options.cacheStream = true;
    return options;
}

}  // namespace

TEST_CASE("VB1 h264 mean Y follows 16 plus 7n", "[replay][device]") {
    const auto source = videoFile("plain_h264.mp4");
    DeviceReplay fx;
    checkMeanY(playSource(fx, source, false, 30, false), 2.0);
}

TEST_CASE("VB3 ffv1 mean Y is exact", "[replay][device]") {
    const auto source = videoFile("plain_ffv1.avi");
    DeviceReplay fx;
    checkMeanY(playSource(fx, source, false, 30, false), 0.01);
}

TEST_CASE("VB5 predecode h264 matches stream", "[replay][device]") {
    const auto source = videoFile("plain_h264.mp4");
    DeviceReplay fx;
    const auto streamed = playSource(fx, source, false, 30, false);
    const auto decoded = playSource(fx, source, false, 30, true);
    checkMeanY(streamed, 2.0);
    REQUIRE(decoded.size() == 30);
    for(int index = 0; index < 30; ++index) {
        CHECK(pixelsWithin(*streamed[static_cast<std::size_t>(index)], *decoded[static_cast<std::size_t>(index)], 0));
    }
}

TEST_CASE("VB11 a short payload stops after two frames", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = defectiveFrames(fx.dir.path / "src", 2);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::STREAM);
    pipeline.start();
    CHECK(takeFrames(play.out, 2).size() == 2);
    CHECK(record_test::waitUntil([&] { return !pipeline.isRunning(); }, std::chrono::seconds(10)));
    CHECK(fx.devLog.count(LineLevel::ERROR, "cam_2.dai") + fx.hostLog.count(LineLevel::ERROR, "cam_2.dai") >= 1);
}

TEST_CASE("VB19 unset fps keeps a 33.3 ms device interval", "[replay][device]") {
    const auto source = videoFile("plain_h264.mp4");
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    auto node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*node);
    setSource(*node, source);
    setLoop(*node, false);
    setStopPipelineAtEnd(*node, false);
    auto out = node->out.createOutputQueue(4, false);
    pipeline.start();
    std::vector<std::shared_ptr<dai::ImgFrame>> frames;
    for(int index = 0; index < 30; ++index) {
        auto frame = record_test::getFor<dai::ImgFrame>(*out, std::chrono::seconds(5));
        REQUIRE(frame != nullptr);
        frames.push_back(frame);
    }
    fx.stop();
    double sum = 0.0;
    for(int index = 1; index < 30; ++index) {
        sum += static_cast<double>(timestampMs(frames[static_cast<std::size_t>(index)]->getTimestampDevice())
                                   - timestampMs(frames[static_cast<std::size_t>(index - 1)]->getTimestampDevice()));
    }
    CHECK(std::fabs(sum / 29.0 - 33.3) <= 2.0);
    double lowest = 0.0;
    double highest = 0.0;
    for(int index = 0; index < 30; ++index) {
        const double delta = static_cast<double>(timestampMs(frames[static_cast<std::size_t>(index)]->getTimestamp())
                                                 - timestampMs(frames[static_cast<std::size_t>(index)]->getTimestampDevice()));
        if(index == 0 || delta < lowest) lowest = delta;
        if(index == 0 || delta > highest) highest = delta;
    }
    CHECK(highest - lowest <= 20.0);
}

TEST_CASE("VC1 holistic tar replays cameras and imu", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    runHolistic(fx, tar, vc1Options());
}

TEST_CASE("VC17 an archive entry replays cam A metadata", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto& pipeline = fx.begin();
    auto node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*node);
    setSource(*node, tar);
    setArchiveEntry(*node, "CameraCAM_A");
    setLoop(*node, false);
    setStopPipelineAtEnd(*node, false);
    setFps(*node, 0.f);
    auto out = node->out.createOutputQueue(64, true);
    pipeline.start();
    checkMeta60(takeFor(*out, 60, std::chrono::seconds(60)));
    fx.stop();
    dropPipeline(fx);
    auto& again = fx.begin();
    auto missing = again.create<dai::node::ReplayVideo>();
    record_test::watchNode(*missing);
    setSource(*missing, tar);
    setArchiveEntry(*missing, "CameraCAM_X");
    setLoop(*missing, false);
    setStopPipelineAtEnd(*missing, false);
    setFps(*missing, 0.f);
    missing->out.createOutputQueue(4, true);
    requireStart(again, fx, "CameraCAM_X");
}

TEST_CASE("VC8 a camera built on replay keeps dai time", "[replay][device]") {
    DeviceReplay fx;
    const auto source = makeFrames(fx.dir.path / "src", 1920, 1080, 10);
    auto& pipeline = fx.begin();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    setSource(*replay, source);
    setFast(*replay);
    auto replayOut = replay->out.createOutputQueue(8, true);
    auto camera = buildCamera(pipeline, dai::CameraBoardSocket::CAM_A, *replay);
    auto* output = camera->requestOutput({1920, 1080}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.f);
    auto cameraOut = output->createOutputQueue(8, true);
    pipeline.start();
    for(int index = 0; index < 10; ++index) {
        auto replayed = record_test::getFor<dai::ImgFrame>(*replayOut, std::chrono::seconds(10));
        auto frame = record_test::getFor<dai::ImgFrame>(*cameraOut, std::chrono::seconds(10));
        REQUIRE(replayed != nullptr);
        REQUIRE(frame != nullptr);
        CHECK(replayed->getType() == dai::ImgFrame::Type::NV12);
        CHECK(timestampMs(frame->getTimestampDevice()) == static_cast<std::int64_t>(index) * 100);
    }
}

TEST_CASE("VC12 camera outputs keep the plain color", "[replay][device]") {
    DeviceReplay fx;
    const auto source = makeFrames(fx.dir.path / "src", 64, 48, 3, FrameFill::plainYuv(100, 128, 128));
    auto& pipeline = fx.begin();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    setSource(*replay, source);
    setFast(*replay);
    auto camera = buildCamera(pipeline, dai::CameraBoardSocket::CAM_A, *replay);
    auto* nv12 = camera->requestOutput({64, 48}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.f);
    auto* gray = camera->requestOutput({64, 48}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 30.f);
    auto nvQueue = nv12->createOutputQueue(8, true);
    auto grayQueue = gray->createOutputQueue(8, true);
    pipeline.start();
    for(int index = 0; index < 3; ++index) {
        auto color = record_test::getFor<dai::ImgFrame>(*nvQueue, std::chrono::seconds(10));
        auto mono = record_test::getFor<dai::ImgFrame>(*grayQueue, std::chrono::seconds(10));
        REQUIRE(color != nullptr);
        REQUIRE(mono != nullptr);
        CHECK(planeBytesAre(*color, 128, true));
        CHECK(planeBytesAre(*mono, 100, false));
    }
}
