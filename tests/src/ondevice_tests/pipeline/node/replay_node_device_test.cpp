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
using replay_test::hashFileAndMetadata;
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

std::uint64_t directoryBytes(const std::filesystem::path& dir) {
    std::uint64_t sum = 0;
    for(const auto& entry : std::filesystem::directory_iterator(dir)) {
        if(entry.is_regular_file()) sum += static_cast<std::uint64_t>(entry.file_size());
    }
    return sum;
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

TEST_CASE("VA4 notes.txt changes the directory hash", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        (void)play;
        pipeline.start();
        fx.stop();
    }
    const int uploads = replayLogCount(fx, "Replay cache upload");
    std::ofstream(dir / "notes.txt") << "notes";
    auto& pipeline = fx.nextPipeline();
    auto play = addPlay(pipeline, dir, true);
    (void)play;
    pipeline.start();
    CHECK(replayLogCount(fx, "Replay cache upload") == uploads + 1);
    CHECK(sourceHashes(fx.device).count(hashDir(dir)) == 1);
    fx.stop();
}

TEST_CASE("VA5 a dot file does not change the hash", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        (void)play;
        pipeline.start();
        fx.stop();
    }
    const auto hash = hashDir(dir);
    const int uploads = replayLogCount(fx, "Replay cache upload");
    std::ofstream(dir / "._x") << "dot";
    auto& pipeline = fx.nextPipeline();
    auto play = addPlay(pipeline, dir, true);
    (void)play;
    pipeline.start();
    CHECK(replayLogCount(fx, "Replay cache hit " + hash) >= 1);
    CHECK(replayLogCount(fx, "Replay cache upload") == uploads);
    fx.stop();
}

TEST_CASE("VA6 a tar hash differs from the directory hash", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    const auto tar = makeTar(fx.dir.path / "flat.tar", dir, TarKind::FLAT);
    auto play = addPlay(pipeline, tar, true);
    pipeline.start();
    CHECK(takeFrames(play.out, 3).size() == 3);
    fx.stop();
    const auto hash = hashFile(tar);
    CHECK(hash != hashDir(dir));
    CHECK(sourceHashes(fx.device) == std::set<std::string>{hash});
}

TEST_CASE("VA7 video plus metadata uses the combined hash", "[replay][device]") {
    requireData();
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto video = replayDataRoot() / "plain_h264.mp4";
    const auto meta = fx.dir.path / "meta30.mcap";
    replay_test::writeMeta(meta, 30, 100, 2000, 1920, 1080, 100);
    auto play = addPlay(pipeline, video, true);
    setMetadataFile(*play.node, meta);
    pipeline.start();
    fx.stop();
    const auto hash = hashFileAndMetadata(video, meta);
    CHECK(sourceHashes(fx.device) == std::set<std::string>{hash});
}

TEST_CASE("VA8 two nodes upload one source", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    auto first = addPlay(pipeline, dir, true);
    auto second = addPlay(pipeline, dir, true);
    pipeline.start();
    CHECK(takeFrames(first.out, 3).size() == 3);
    CHECK(takeFrames(second.out, 3).size() == 3);
    fx.stop();
    CHECK(replayLogCount(fx, "Replay cache upload") == 1);
    CHECK(sourceHashes(fx.device).size() == 1);
}

TEST_CASE("VA9 predecode keeps a source and a decoded entry", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 100);
    auto play = addPlay(pipeline, dir, true);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    pipeline.start();
    const bool sawDecodeDone = fx.devLog.waitFor("100/100", std::chrono::seconds(60)) || fx.hostLog.waitFor("100/100", std::chrono::seconds(1));
    REQUIRE(sawDecodeDone);
    fx.stop();
    const auto hash = hashDir(dir);
    const auto info = getReplayCacheInfo(*fx.device);
    CHECK(countKind(info, CacheKind::SOURCE) == 1);
    CHECK(countKind(info, CacheKind::DECODED) == 1);
    const auto* source = entryWith(info, CacheKind::SOURCE, hash);
    const auto* decoded = entryWith(info, CacheKind::DECODED, hash);
    REQUIRE(source != nullptr);
    REQUIRE(decoded != nullptr);
    CHECK(source->key != decoded->key);
}

TEST_CASE("VA10 two output types keep two decoded entries", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    auto color = addPlay(pipeline, dir, true);
    auto gray = addPlay(pipeline, dir, true);
    setDecodeMode(*color.node, DecodeMode::PRE_DECODE);
    setDecodeMode(*gray.node, DecodeMode::PRE_DECODE);
    setOutFrameType(*gray.node, dai::ImgFrame::Type::GRAY8);
    pipeline.start();
    auto grayFrames = takeFrames(gray.out, 3);
    auto colorFrames = takeFrames(color.out, 3);
    CHECK(grayFrames[0]->getType() == dai::ImgFrame::Type::GRAY8);
    CHECK(colorFrames[0]->getType() == dai::ImgFrame::Type::NV12);
    fx.stop();
    const auto info = getReplayCacheInfo(*fx.device);
    CHECK(countKind(info, CacheKind::SOURCE) == 1);
    CHECK(countKind(info, CacheKind::DECODED) == 2);
    REQUIRE(info.entries.size() >= 2);
    CHECK(info.entries[0].key != info.entries[1].key);
}

TEST_CASE("VA11 sibling directories stay separate cache entries", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto holistic = fx.dir.path / "holistic";
    makeFrames(holistic / "CameraCAM_C", 64, 48, 60, FrameFill::plainYuv(50, 128, 128));
    const auto other = makeFrames(fx.dir.path / "A", 640, 480, 3);
    auto nodeC = addPlay(pipeline, holistic / "CameraCAM_C", true);
    auto nodeA = addPlay(pipeline, other, true);
    setDecodeMode(*nodeC.node, DecodeMode::PRE_DECODE);
    setDecodeMode(*nodeA.node, DecodeMode::PRE_DECODE);
    setLoop(*nodeC.node, false);
    pipeline.start();
    auto framesC = takeFrames(nodeC.out, 60);
    auto framesA = takeFrames(nodeA.out, 3);
    CHECK(std::fabs(meanY(*framesC[0]) - 50.0) <= 1.0);
    CHECK(framesA.size() == 3);
    fx.stop();
    const auto info = getReplayCacheInfo(*fx.device);
    CHECK(countKind(info, CacheKind::SOURCE) == 2);
    CHECK(countKind(info, CacheKind::DECODED) == 2);
    CHECK(hashDir(holistic / "CameraCAM_C") != hashDir(other));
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

TEST_CASE("VA13 a one megabyte limit names the size of C", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 3000000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirB = makeFrames(fx.dir.path / "B", 640, 480, 3, FrameFill::plainYuv(20, 128, 128));
    const auto dirC = makeFrames(fx.dir.path / "C", 640, 480, 3, FrameFill::plainYuv(30, 128, 128));
    for(const auto& dir : {dirA, dirB, dirC, dirB, dirA}) {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        pipeline.start();
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    setReplayCacheLimit(*fx.device, 1000000);
    const auto kept = sourceHashes(fx.device);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dirC, true);
    requireStart(pipeline, fx, std::to_string(directoryBytes(dirC)).c_str());
    CHECK(sourceHashes(fx.device) == kept);
    CHECK(kept == std::set<std::string>({hashDir(dirA), hashDir(dirB)}));
}

TEST_CASE("VA14 two nodes evict B and keep A with C", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 3000000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirB = makeFrames(fx.dir.path / "B", 640, 480, 3, FrameFill::plainYuv(20, 128, 128));
    const auto dirC = makeFrames(fx.dir.path / "C", 640, 480, 3, FrameFill::plainYuv(30, 128, 128));
    {
        auto& pipeline = fx.begin();
        auto playA = addPlay(pipeline, dirA, true);
        auto playB = addPlay(pipeline, dirB, true);
        pipeline.start();
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    auto& pipeline = fx.begin();
    auto playA = addPlay(pipeline, dirA, true);
    auto playC = addPlay(pipeline, dirC, true);
    (void)playA;
    (void)playC;
    pipeline.start();
    fx.stop();
    CHECK(sourceHashes(fx.device) == std::set<std::string>({hashDir(dirA), hashDir(dirC)}));
}

TEST_CASE("VA15 predecode of C evicts A and B", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 3000000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirB = makeFrames(fx.dir.path / "B", 640, 480, 3, FrameFill::plainYuv(20, 128, 128));
    const auto dirC = makeFrames(fx.dir.path / "C", 640, 480, 3, FrameFill::plainYuv(30, 128, 128));
    {
        auto& pipeline = fx.begin();
        addPlay(pipeline, dirA, true);
        addPlay(pipeline, dirB, true);
        pipeline.start();
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dirC, true);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    pipeline.start();
    fx.stop();
    const auto info = getReplayCacheInfo(*fx.device);
    CHECK(countKind(info, CacheKind::SOURCE) == 1);
    CHECK(countKind(info, CacheKind::DECODED) == 1);
    CHECK(entryWith(info, CacheKind::SOURCE, hashDir(dirC)) != nullptr);
    CHECK(entryWith(info, CacheKind::DECODED, hashDir(dirC)) != nullptr);
}

TEST_CASE("VA16 a stream run drops the decoded unit", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 3000000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirC = makeFrames(fx.dir.path / "C", 640, 480, 3, FrameFill::plainYuv(30, 128, 128));
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dirC, true);
        setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
        pipeline.start();
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dirA, true);
    setDecodeMode(*play.node, DecodeMode::STREAM);
    pipeline.start();
    fx.stop();
    const auto info = getReplayCacheInfo(*fx.device);
    CHECK(sourceHashes(fx.device) == std::set<std::string>{hashDir(dirA)});
    CHECK(countKind(info, CacheKind::DECODED) == 0);
}

TEST_CASE("VA17 the larger entry at the same time is evicted first", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 4500000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirB = makeFrames(fx.dir.path / "B", 640, 480, 4, FrameFill::plainYuv(20, 128, 128));
    const auto dirC = makeFrames(fx.dir.path / "C", 640, 480, 3, FrameFill::plainYuv(30, 128, 128));
    {
        auto& pipeline = fx.begin();
        addPlay(pipeline, dirA, true);
        addPlay(pipeline, dirB, true);
        pipeline.start();
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dirC, true);
    pipeline.start();
    fx.stop();
    CHECK(sourceHashes(fx.device) == std::set<std::string>({hashDir(dirA), hashDir(dirC)}));
}

TEST_CASE("VA18 the cache limit survives a closed device", "[replay][device]") {
    auto first = record_test::openRvc4OrSkip();
    resetReplayCacheLimit(*first);
    const auto saved = getReplayCacheInfo(*first).limitBytes;
    first.reset();
    {
        dai::Device second;
        second.setReplayCacheLimit(3000000);
    }
    dai::Device third;
    replay_test::CacheGuard guard(third, saved);
    CHECK(getReplayCacheInfo(third).limitBytes == 3000000);
}

TEST_CASE("VA19 lowering the limit does not evict by itself", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 3000000);
    const auto dirA = makeFrames(fx.dir.path / "A", 640, 480, 3, FrameFill::plainYuv(10, 128, 128));
    const auto dirB = makeFrames(fx.dir.path / "B", 640, 480, 3, FrameFill::plainYuv(20, 128, 128));
    auto& pipeline = fx.begin();
    addPlay(pipeline, dirA, true);
    addPlay(pipeline, dirB, true);
    pipeline.start();
    fx.stop();
    setReplayCacheLimit(*fx.device, 1000000);
    CHECK(sourceHashes(fx.device) == std::set<std::string>({hashDir(dirA), hashDir(dirB)}));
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

TEST_CASE("VA22 stopping an upload returns an error and no entry", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 640, 480, 87);
    auto play = addPlay(pipeline, dir, true);
    std::exception_ptr error;
    std::atomic<bool> returned{false};
    std::thread worker([&] {
        try {
            pipeline.start();
            returned = true;
        } catch(...) {
            error = std::current_exception();
        }
    });
    const bool saw = fx.devLog.waitFor("Replay upload", std::chrono::seconds(30));
    fx.stop();
    worker.join();
    if(!saw || returned) SKIP("start was too fast");
    REQUIRE(error != nullptr);
    CHECK(getReplayCacheInfo(*fx.device).entries.empty());
}

TEST_CASE("VA23 a source over the limit errors before upload", "[replay][device]") {
    DeviceReplay fx;
    setReplayCacheLimit(*fx.device, 1000000);
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 640, 480, 3);
    auto play = addPlay(pipeline, dir, true);
    try {
        pipeline.start();
        FAIL("expected an error at the start");
    } catch(const std::exception& error) {
        const std::string text = error.what();
        INFO(text);
        CHECK(text.find(std::to_string(directoryBytes(dir))) != std::string::npos);
        CHECK(text.find("1000000") != std::string::npos);
    }
    CHECK(fx.devLog.countSubstring("Replay cache upload") == 0);
}

TEST_CASE("VA24 duplicate names error before upload", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = fx.dir.path / "src";
    makeDaiDir(dir, 64, 48, {1, 2}, {100, 200}, {}, {"cam_1.dai", "cam_01.dai"});
    auto play = addPlay(pipeline, dir, true);
    requireStart(pipeline, fx);
    CHECK(fx.devLog.countSubstring("upload") == 0);
}

TEST_CASE("VA25 a bad dai stays cached after the upload", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = fx.dir.path / "src";
    std::filesystem::create_directories(dir);
    replay_test::makeDaiOther(dir / "cam_0.dai", replay_test::OtherKind::IMU);
    auto play = addPlay(pipeline, dir, true);
    requireStart(pipeline, fx);
    CHECK(replayLogCount(fx, "Replay cache upload") >= 1);
    CHECK(sourceHashes(fx.device).size() == 1);
}

TEST_CASE("VA26 an exact byte limit starts and one byte less does not", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 640, 480, 3);
    const auto bytes = directoryBytes(dir);
    setReplayCacheLimit(*fx.device, bytes);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        pipeline.start();
        CHECK(pipeline.isRunning());
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    clearReplayCache(*fx.device);
    setReplayCacheLimit(*fx.device, bytes - 1);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, true);
    requireStart(pipeline, fx);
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

TEST_CASE("VA28 a non-persistent device source drops its decoded entry", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    const auto devicePath = makeDeviceSource(fx, dir);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, devicePath, false, Location::DEVICE);
        setPersistentUpload(*play.node, false);
        setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
        pipeline.start();
        CHECK(takeFrames(play.out, 3).size() == 3);
        fx.stop();
        const auto info = getReplayCacheInfo(*fx.device);
        CHECK(countKind(info, CacheKind::SOURCE) == 0);
        CHECK(countKind(info, CacheKind::DECODED) == 0);
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    const int decodes = replayLogCount(fx, "Replay decode");
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, devicePath, false, Location::DEVICE);
    setPersistentUpload(*play.node, false);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    pipeline.start();
    CHECK(takeFrames(play.out, 3).size() == 3);
    fx.stop();
    const auto info = getReplayCacheInfo(*fx.device);
    CHECK(countKind(info, CacheKind::DECODED) == 0);
    CHECK(countKind(info, CacheKind::SOURCE) == 0);
    // Fewer than 10 frames: the device logs one Replay decode line per frame.
    CHECK(replayLogCount(fx, "Replay decode") == decodes + 3);
    deleteRecording(*fx.device, std::filesystem::path(devicePath).parent_path().filename().string());
}

TEST_CASE("VA29 a missing device directory errors at start", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, "/data/depthai/no_such_dir", true, Location::DEVICE);
    requireStart(pipeline, fx);
}

TEST_CASE("VA30 a relative device source errors at start", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, "depthai/relative", true, Location::DEVICE);
    requireStart(pipeline, fx);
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

TEST_CASE("VA33 the default predecode keeps both entries", "[replay][device]") {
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
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    play.out = play.node->out.createOutputQueue(16, true);
    pipeline.start();
    REQUIRE(takeFrames(play.out, 1).size() == 1);
    const auto during = getReplayCacheInfo(*fx.device);
    CHECK(countKind(during, CacheKind::SOURCE) == 1);
    CHECK(countKind(during, CacheKind::DECODED) == 1);
    fx.stop();
    const auto after = getReplayCacheInfo(*fx.device);
    CHECK(countKind(after, CacheKind::SOURCE) == 1);
    CHECK(countKind(after, CacheKind::DECODED) == 1);
}

TEST_CASE("VA34 a later non-persistent run keeps the persistent entry", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    {
        auto& pipeline = fx.begin();
        auto play = addPlay(pipeline, dir, true);
        pipeline.start();
        fx.stop();
        fx.recordings.reset();
        fx.pipeline.reset();
    }
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    pipeline.start();
    fx.stop();
    CHECK(replayLogCount(fx, "Replay cache hit") >= 1);
    CHECK(sourceHashes(fx.device).count(hashDir(dir)) == 1);
}

TEST_CASE("VA35 one persistent node keeps the shared entry", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    auto kept = addPlay(pipeline, dir, true);
    auto transient = addPlay(pipeline, dir, false);
    (void)kept;
    (void)transient;
    pipeline.start();
    fx.stop();
    CHECK(replayLogCount(fx, "Replay cache upload") == 1);
    CHECK(sourceHashes(fx.device).size() == 1);
}

TEST_CASE("VA36 an error with the default upload keeps the entry", "[replay][device]") {
    DeviceReplay fx;
    auto& pipeline = fx.begin();
    const auto dir = fx.dir.path / "src";
    makeDaiDir(dir, 64, 48, {0, 1}, {0, 100});
    saveShortFrame(dir / "cam_2.dai", 2);
    Play play;
    play.node = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*play.node);
    setSource(*play.node, dir, Location::HOST);
    setLoop(*play.node, false);
    setStopPipelineAtEnd(*play.node, false);
    setFps(*play.node, 0.f);
    setDecodeMode(*play.node, DecodeMode::STREAM);
    play.out = play.node->out.createOutputQueue(16, true);
    pipeline.start();
    CHECK(record_test::waitUntil([&] { return !pipeline.isRunning(); }, std::chrono::seconds(15)));
    fx.reopenIfClosed();
    CHECK(sourceHashes(fx.device).count(hashDir(dir)) == 1);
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

std::vector<std::string> progressLines(const DeviceReplay& fx, const std::string& needle) {
    const auto deviceLines = fx.devLog.texts();
    const auto hostLines = fx.hostLog.texts();
    const auto& source = fx.devLog.countSubstring(needle) > 0 ? deviceLines : hostLines;
    std::vector<std::string> lines;
    for(const auto& line : source) {
        if(line.find(needle) != std::string::npos) lines.push_back(line);
    }
    return lines;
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

void compareSides(DeviceReplay& fx, const std::filesystem::path& source, int count, int tolerance) {
    const auto onDevice = playSource(fx, source, false, count, false);
    const auto onHost = playSource(fx, source, true, count, false);
    REQUIRE(onDevice.size() == static_cast<std::size_t>(count));
    REQUIRE(onHost.size() == static_cast<std::size_t>(count));
    for(int index = 0; index < count; ++index) {
        const auto& left = *onDevice[static_cast<std::size_t>(index)];
        const auto& right = *onHost[static_cast<std::size_t>(index)];
        CHECK(left.getSequenceNum() == right.getSequenceNum());
        CHECK(left.getWidth() == right.getWidth());
        CHECK(left.getHeight() == right.getHeight());
        CHECK(left.getType() == right.getType());
        CHECK(pixelsWithin(left, right, tolerance));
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

std::optional<dai::CameraBoardSocket> unusedSocket(dai::Device& device) {
    const auto connected = device.getConnectedCameras();
    const dai::CameraBoardSocket sockets[] = {dai::CameraBoardSocket::CAM_A,
                                              dai::CameraBoardSocket::CAM_B,
                                              dai::CameraBoardSocket::CAM_C,
                                              dai::CameraBoardSocket::CAM_D,
                                              dai::CameraBoardSocket::CAM_E,
                                              dai::CameraBoardSocket::CAM_F,
                                              dai::CameraBoardSocket::CAM_G,
                                              dai::CameraBoardSocket::CAM_H,
                                              dai::CameraBoardSocket::CAM_I,
                                              dai::CameraBoardSocket::CAM_J};
    for(const auto socket : sockets) {
        if(std::find(connected.begin(), connected.end(), socket) == connected.end()) return socket;
    }
    return std::nullopt;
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

TEST_CASE("VB2 h265 mean Y follows 16 plus 7n", "[replay][device]") {
    const auto source = videoFile("plain_h265.mp4");
    DeviceReplay fx;
    checkMeanY(playSource(fx, source, false, 30, false), 2.0);
}

TEST_CASE("VB3 ffv1 mean Y is exact", "[replay][device]") {
    const auto source = videoFile("plain_ffv1.avi");
    DeviceReplay fx;
    checkMeanY(playSource(fx, source, false, 30, false), 0.01);
}

TEST_CASE("VB4 mjpeg mean Y follows 16 plus 7n", "[replay][device]") {
    const auto source = videoFile("plain_mjpeg.mp4");
    DeviceReplay fx;
    checkMeanY(playSource(fx, source, false, 30, false), 2.0);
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

TEST_CASE("VB6 predecode logs ten upload and decode lines", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 640, 480, 20);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    pipeline.start();
    CHECK(takeFrames(play.out, 20).size() == 20);
    fx.stop();
    const auto uploads = progressLines(fx, "Replay upload");
    const auto decodes = progressLines(fx, "Replay decode");
    REQUIRE(uploads.size() == 10);
    REQUIRE(decodes.size() == 10);
    const auto total = std::to_string(directoryBytes(dir));
    CHECK(uploads.back().find(total + "/" + total + " bytes") != std::string::npos);
    CHECK(decodes.back().find("20/20 frames") != std::string::npos);
}

TEST_CASE("VB7 three frames log three decode lines", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    pipeline.start();
    CHECK(takeFrames(play.out, 3).size() == 3);
    fx.stop();
    const auto decodes = progressLines(fx, "Replay decode");
    REQUIRE(decodes.size() == 3);
    CHECK(decodes[0].find("1/3") != std::string::npos);
    CHECK(decodes[1].find("2/3") != std::string::npos);
    CHECK(decodes[2].find("3/3") != std::string::npos);
}

TEST_CASE("VB8 predecode returns after the last decode line", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 640, 480, 87);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    pipeline.start();
    const auto decodes = progressLines(fx, "Replay decode");
    REQUIRE(!decodes.empty());
    CHECK(decodes.back().find("87/87 frames") != std::string::npos);
    const auto marked = std::chrono::steady_clock::now();
    auto first = record_test::getFor<dai::ImgFrame>(*play.out, std::chrono::seconds(2));
    const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - marked).count();
    CHECK(first != nullptr);
    CHECK(elapsed <= 2.0);
}

TEST_CASE("VB10 a truncated frame errors at start", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeFrames(fx.dir.path / "src", 64, 48, 3);
    const auto file = dir / "cam_2.dai";
    std::filesystem::resize_file(file, std::filesystem::file_size(file) / 2);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::STREAM);
    requireStart(pipeline, fx, "cam_2.dai");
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

TEST_CASE("VB12 predecode rejects a short payload at start", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = defectiveFrames(fx.dir.path / "src", 2);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::PRE_DECODE);
    requireStart(pipeline, fx, "cam_2.dai");
}

TEST_CASE("VB13 a short first frame errors at start", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = defectiveFrames(fx.dir.path / "src", 0);
    auto& pipeline = fx.begin();
    auto play = addPlay(pipeline, dir, false);
    setDecodeMode(*play.node, DecodeMode::STREAM);
    requireStart(pipeline, fx, "cam_0.dai");
}

TEST_CASE("VB14 host and device h264 frames match", "[replay][device]") {
    const auto source = videoFile("plain_h264.mp4");
    DeviceReplay fx;
    compareSides(fx, source, 30, 0);
}

TEST_CASE("VB15 host and device ffv1 frames match", "[replay][device]") {
    const auto source = videoFile("plain_ffv1.avi");
    DeviceReplay fx;
    compareSides(fx, source, 30, 0);
}

TEST_CASE("VB16 host and device mjpeg frames match within 2", "[replay][device]") {
    const auto source = videoFile("plain_mjpeg.mp4");
    DeviceReplay fx;
    compareSides(fx, source, 30, 2);
}

TEST_CASE("VB17 host and device dai frames match", "[replay][device]") {
    DeviceReplay fx;
    const auto source = makeFrames(fx.dir.path / "src", 64, 48, 3);
    compareSides(fx, source, 3, 0);
}

TEST_CASE("VB18 device frames keep stride and pixels", "[replay][device]") {
    DeviceReplay fx;
    const auto source = makeFrames(fx.dir.path / "src", 64, 48, 3);
    const auto frames = playSource(fx, source, false, 3, false);
    REQUIRE(frames.size() == 3);
    for(int index = 0; index < 3; ++index) {
        const auto& frame = *frames[static_cast<std::size_t>(index)];
        CHECK(frame.getStride() >= 64);
        auto stored = loadImg(source / ("cam_" + std::to_string(index) + ".dai"));
        REQUIRE(stored != nullptr);
        const auto packed = std::vector<std::uint8_t>(stored->getData().begin(), stored->getData().end());
        CHECK(pixelsEqual(frame, packed, 64, 48, dai::ImgFrame::Type::NV12));
    }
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

TEST_CASE("VC2 one camera builds one replay node", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    HolisticOptions options;
    options.camA = true;
    options.oneReplayVideo = true;
    runHolistic(fx, tar, options);
}

TEST_CASE("VC3 an unconnected extra camera errors at start", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    const auto extra = unusedSocket(*fx.device);
    if(!extra) SKIP("fewer than three cameras");
    auto& pipeline = fx.begin();
    addCamera(pipeline, dai::CameraBoardSocket::CAM_A, {1920, 1080}, dai::ImgFrame::Type::NV12);
    addCamera(pipeline, dai::CameraBoardSocket::CAM_B, {1920, 1080}, dai::ImgFrame::Type::NV12);
    addCamera(pipeline, dai::CameraBoardSocket::CAM_C, {1920, 1080}, dai::ImgFrame::Type::NV12);
    addCamera(pipeline, *extra, {1920, 1080}, dai::ImgFrame::Type::NV12);
    pipeline.enableHolisticReplay(tar.string());
    requireStart(pipeline, fx);
}

TEST_CASE("VC4 predecode keeps two decoded entries", "[replay][device]") {
    DeviceReplay fx;
    record_test::EnvGuard decodeMode("DEPTHAI_REPLAY_DECODE_MODE", "PRE_DECODE");
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto options = vc1Options();
    options.cacheStream = false;
    options.cachePredecode = true;
    runHolistic(fx, tar, options);
}

TEST_CASE("VC15 persistent holistic upload is reused", "[replay][device]") {
    DeviceReplay fx;
    record_test::EnvGuard persistent("DEPTHAI_REPLAY_PERSISTENT_UPLOAD", "1");
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto options = vc1Options();
    options.cacheStream = false;
    options.cachePersistent = true;
    runHolistic(fx, tar, options);
    const int uploads = needleCount(fx, "Replay cache upload");
    const int hits = needleCount(fx, "Replay cache hit");
    runHolistic(fx, tar, options);
    CHECK(needleCount(fx, "Replay cache hit") == hits + 1);
    CHECK(needleCount(fx, "Replay cache upload") == uploads);
}

TEST_CASE("VC16 cam B matches the recorded frames", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto options = vc1Options();
    options.exactB = true;
    runHolistic(fx, tar, options);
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

TEST_CASE("VC18 metadata-only replays imu and cam B", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    {
        auto& pipeline = fx.begin();
        auto node = pipeline.create<dai::node::ReplayMetadataOnly>();
        record_test::watchNode(*node);
        setSource(*node, tar);
        setArchiveEntry(*node, "IMU");
        setLoop(*node, false);
        setFps(*node, 0.f);
        auto out = node->out.createOutputQueue(16, true);
        pipeline.start();
        checkImu(*out);
        fx.stop();
        dropPipeline(fx);
    }
    {
        auto& pipeline = fx.begin();
        auto node = pipeline.create<dai::node::ReplayMetadataOnly>();
        record_test::watchNode(*node);
        setSource(*node, tar);
        setArchiveEntry(*node, "CameraCAM_B");
        setLoop(*node, false);
        setFps(*node, 0.f);
        auto out = node->out.createOutputQueue(64, true);
        pipeline.start();
        checkExactB(takeFor(*out, 60, std::chrono::seconds(60)));
        fx.stop();
        dropPipeline(fx);
    }
    replay_test::makeImuMcap(fx.dir.path / "empty.mcap", 0);
    auto& pipeline = fx.begin();
    auto node = pipeline.create<dai::node::ReplayMetadataOnly>();
    record_test::watchNode(*node);
    setReplayFile(*node, fx.dir.path / "empty.mcap");
    setLoop(*node, false);
    setFps(*node, 0.f);
    node->out.createOutputQueue(4, true);
    requireStart(pipeline, fx);
}

TEST_CASE("VC19 a directory and a flat tar match the gzip recording", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    runHolistic(fx, dir, vc1Options());
    const auto tar = makeTar(fx.dir.path / "holistic.tar", dir, TarKind::FLAT);
    runHolistic(fx, tar, vc1Options());
}

TEST_CASE("VC5 cam C is 1920x1080 at 33 ms", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto options = vc1Options();
    options.sizeAndGapC = true;
    runHolistic(fx, tar, options);
}

TEST_CASE("VC6 a record config without streams still sizes cam C", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfigNoStreams);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto options = vc1Options();
    options.sizeAndGapC = true;
    runHolistic(fx, tar, options);
}

TEST_CASE("VC7 metadata replay runs on the device", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    auto options = vc1Options();
    options.metadataOnDevice = true;
    runHolistic(fx, tar, options);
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

TEST_CASE("VC9 a device source builds the camera at 1920x1080", "[replay][device]") {
    DeviceReplay fx;
    const auto host = makeFrames(fx.dir.path / "src", 1920, 1080, 10);
    const auto devicePath = makeDeviceSource(fx, host);
    auto& pipeline = fx.begin();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    setSource(*replay, devicePath, Location::DEVICE);
    setFast(*replay);
    auto camera = buildCamera(pipeline, dai::CameraBoardSocket::CAM_A, *replay);
    auto* output = camera->requestOutput({1920, 1080}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.f);
    auto cameraOut = output->createOutputQueue(8, true);
    pipeline.start();
    auto frames = takeFor(*cameraOut, 10, std::chrono::seconds(30));
    fx.stop();
    REQUIRE(frames.size() == 10);
    CHECK(frames[0]->getWidth() == 1920);
    CHECK(frames[0]->getHeight() == 1080);
    deleteRecording(*fx.device, std::filesystem::path(devicePath).parent_path().filename().string());
}

TEST_CASE("VC10 neural build resizes replay to the model input", "[replay][device]") {
    dai::NNModelDescription description;
    description.model = "yolov6-nano";
    std::filesystem::path modelPath;
    try {
        modelPath = dai::getModelFromZoo(description, true, "", "", "none");
    } catch(const std::exception&) {
        SKIP("needs yolov6-nano");
    }
    std::optional<std::pair<std::uint32_t, std::uint32_t>> inputSize;
    try {
        inputSize = dai::NNArchive(modelPath).getInputSize();
    } catch(const std::exception&) {
        SKIP("needs yolov6-nano");
    }
    if(!inputSize) SKIP("needs yolov6-nano");
    DeviceReplay fx;
    const auto source = makeFrames(fx.dir.path / "src", 1920, 1080, 10);
    auto& pipeline = fx.begin();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    setSource(*replay, source);
    setFast(*replay);
    auto network = pipeline.create<dai::node::NeuralNetwork>();
    try {
        network->build(replay, description);
    } catch(const std::exception& ex) {
        const std::string text = ex.what();
        const bool namesType = text.find("NV12") != std::string::npos || text.find("YUV") != std::string::npos || text.find("GRAY") != std::string::npos
                               || text.find("RGB") != std::string::npos || text.find("BGR") != std::string::npos;
        if(namesType) SKIP(text.c_str());
        throw;
    }
    auto out = replay->out.createOutputQueue(8, true);
    pipeline.start();
    auto frames = takeFor(*out, 10, std::chrono::seconds(60));
    fx.stop();
    for(const auto& frame : frames) {
        CHECK(frame->getWidth() == inputSize->first);
        CHECK(frame->getHeight() == inputSize->second);
        const auto type = frame->getType();
        const bool allowed = type == dai::ImgFrame::Type::NV12 || type == dai::ImgFrame::Type::YUV420p || type == dai::ImgFrame::Type::GRAY8
                             || type == dai::ImgFrame::Type::RGB888i || type == dai::ImgFrame::Type::BGR888i;
        CHECK(allowed);
    }
}

TEST_CASE("VC11 a changed mock size stops the pipeline", "[replay][device]") {
    DeviceReplay fx;
    const auto wide = makeFrames(fx.dir.path / "wide", 1920, 1080, 3);
    const auto small = makeFrames(fx.dir.path / "small", 1280, 720, 3);
    auto& pipeline = fx.begin();
    auto replayA = pipeline.create<dai::node::ReplayVideo>();
    auto replayB = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replayA);
    record_test::watchNode(*replayB);
    setSource(*replayA, wide);
    setSource(*replayB, small);
    setFast(*replayA);
    setFast(*replayB);
    auto camera = buildCamera(pipeline, dai::CameraBoardSocket::CAM_A, *replayA);
    replayA->out.unlink(camera->mockIsp);
    replayB->out.link(camera->mockIsp);
    pipeline.start();
    CHECK(record_test::waitUntil([&] { return !pipeline.isRunning(); }, std::chrono::seconds(10)));
    bool saw = false;
    for(const auto& line : fx.devLog.textsAt(LineLevel::ERROR)) {
        if(line.find("1280") != std::string::npos && line.find("1920") != std::string::npos) saw = true;
    }
    for(const auto& line : fx.hostLog.textsAt(LineLevel::ERROR)) {
        if(line.find("1280") != std::string::npos && line.find("1920") != std::string::npos) saw = true;
    }
    CHECK(saw);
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

TEST_CASE("VC13 an unconnected socket errors at start", "[replay][device]") {
    DeviceReplay fx;
    const auto extra = unusedSocket(*fx.device);
    if(!extra) SKIP("fewer than three cameras");
    const auto source = makeFrames(fx.dir.path / "src", 1920, 1080, 3);
    auto& pipeline = fx.begin();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    setSource(*replay, source);
    setFast(*replay);
    buildCamera(pipeline, *extra, *replay);
    requireStart(pipeline, fx, dai::toString(*extra).c_str());
}

TEST_CASE("VC14 the dai directory wins over the sibling video", "[replay][device]") {
    DeviceReplay fx;
    const auto dir = makeHolistic(fx, kHolisticConfig);
    replay_test::copyFile(replayDataRoot() / "plain60_h264.mp4", dir / "CameraCAM_C.mp4");
    writeMeta(dir / "CameraCAM_C.mcap", 60, 0, 1000, 1920, 1080, 33);
    const auto tar = makeTar(fx.dir.path / "holistic.tar.gz", dir, TarKind::GZ);
    dropPipeline(fx);
    auto& pipeline = fx.begin();
    auto queue = addCamera(pipeline, dai::CameraBoardSocket::CAM_C, {1920, 1080}, dai::ImgFrame::Type::NV12);
    pipeline.enableHolisticReplay(tar.string());
    pipeline.start();
    auto frames = takeFor(*queue, 60, std::chrono::seconds(60));
    fx.stop();
    for(const auto& frame : frames) CHECK(near(meanY(*frame), 50.0, 1.0));
}

