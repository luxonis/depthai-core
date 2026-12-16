extern "C" const char* __asan_default_options() {
    return "detect_container_overflow=0";
}

#include <unistd.h>

#include <fstream>
#include <regex>

#include "../../../helpers/replay_test_support.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/IMU.hpp"
#include "depthai/pipeline/node/MessageDemux.hpp"
#include "depthai/pipeline/node/Sync.hpp"
#include "depthai/pipeline/node/VideoEncoder.hpp"
#include "depthai/utility/Compression.hpp"
#include "nlohmann/json.hpp"

using Catch::Matchers::ContainsSubstring;
using record_test::allFiles;
using record_test::deleteRecording;
using record_test::DeviceLogCapture;
using record_test::downloadRecording;
using record_test::EnvGuard;
using record_test::fileCount;
using record_test::getStatus;
using record_test::isFrameFile;
using record_test::LineLevel;
using record_test::listRecordings;
using record_test::loadImg;
using record_test::LogCapture;
using record_test::makeImg;
using record_test::openRvc4OrSkip;
using record_test::RecordingGuard;
using record_test::sendFrame;
using record_test::setFormat;
using record_test::setFps;
using record_test::setKeepOnDevice;
using record_test::setMaxPreTriggerBytes;
using record_test::setOutputDirectory;
using record_test::setPreTriggerFrames;
using record_test::setRecordingName;
using record_test::setRecordMetadataFile;
using record_test::setRecordVideoFile;
using record_test::setRunOnHost;
using record_test::setStreamName;
using record_test::setTransferToHost;
using record_test::setWaitForTrigger;
using record_test::startControl;
using record_test::stopControl;
using record_test::TempDir;
using record_test::uniqueName;
using record_test::waitUntil;
using replay_test::makeDaiDir;
using replay_test::rangeSeq;
using replay_test::rangeTs;
using replay_test::setFast;
using replay_test::setLoop;
using replay_test::setMetadataFile;
using replay_test::setSource;
using replay_test::setStopPipelineAtEnd;

namespace {

struct Store {
    std::shared_ptr<dai::Device> device;
    EnvGuard unsetReplay;
    EnvGuard unsetRecord;
    TempDir dir;
    DeviceLogCapture devLog;
    LogCapture hostLog;
    std::unique_ptr<dai::Pipeline> pipeline;
    std::unique_ptr<RecordingGuard> guard;

    Store() : device(openRvc4OrSkip()), unsetReplay("DEPTHAI_REPLAY"), unsetRecord("DEPTHAI_RECORD"), devLog(*device, dai::LogLevel::DEBUG) {
        replay_test::resetReplayCacheLimit(*device);
        try {
            deleteRecording(*device, "test");
        } catch(const std::exception&) {
        }
    }

    ~Store() {
        try {
            if(pipeline && pipeline->isRunning()) pipeline->stop();
            reopenIfClosed(false);
            if(guard) guard->release();
        } catch(...) {
        }
    }

    void reopenIfClosed(bool skipIfMissing = true) {
        if(device && !device->isClosed()) return;
        auto fresh = skipIfMissing ? openRvc4OrSkip() : record_test::openFirst(dai::Platform::RVC4);
        if(!fresh) return;
        replay_test::resetReplayCacheLimit(*fresh);
        devLog.rebind(*fresh);
        if(guard) guard->rebind(*fresh);
        device = std::move(fresh);
    }

    void stop() {
        if(pipeline && pipeline->isRunning()) pipeline->stop();
        if(pipeline) pipeline->wait();
        reopenIfClosed();
    }

    dai::Pipeline& begin() {
        if(pipeline && pipeline->isRunning()) pipeline->stop();
        reopenIfClosed();
        if(guard) guard->release();
        guard.reset();
        pipeline.reset();
        pipeline = std::make_unique<dai::Pipeline>(device);
        guard = std::make_unique<RecordingGuard>(*device, *pipeline);
        return *pipeline;
    }

    dai::Pipeline& replacePipeline() {
        if(pipeline && pipeline->isRunning()) pipeline->stop();
        if(guard) guard->release();
        pipeline.reset();
        reopenIfClosed();
        pipeline = std::make_unique<dai::Pipeline>(device);
        if(guard) {
            guard->rebind(*device);
            guard->retarget(*pipeline);
        } else {
            guard = std::make_unique<RecordingGuard>(*device, *pipeline);
        }
        return *pipeline;
    }
};

struct RawNode {
    std::shared_ptr<dai::node::RecordVideo> node;
    std::shared_ptr<dai::InputQueue> frames;
    std::shared_ptr<dai::MessageQueue> status;
};

RawNode addRaw(
    dai::Pipeline& pipeline, const std::filesystem::path& dir, const std::string& name, bool setTransfer, bool transfer, const std::string& stream = "cam") {
    RawNode raw;
    raw.node = pipeline.create<dai::node::RecordVideo>();
    record_test::watchNode(*raw.node);
    setFormat(*raw.node, record_test::Format::RAW_FRAMES);
    setRecordingName(*raw.node, name);
    setOutputDirectory(*raw.node, dir);
    setStreamName(*raw.node, stream);
    if(setTransfer) setTransferToHost(*raw.node, transfer);
    raw.frames = raw.node->input.createInputQueue();
    raw.status = raw.node->status.createOutputQueue(16, true);
    return raw;
}

const record_test::RecordingView* findRecording(const std::vector<record_test::RecordingView>& rows, const std::string& name) {
    for(const auto& row : rows) {
        if(row.name == name) return &row;
    }
    return nullptr;
}

void sendWrote(const std::shared_ptr<dai::InputQueue>& queue, DeviceLogCapture& log, int index) {
    sendFrame(queue, makeImg(64, 48, index, index));
    REQUIRE(log.waitFor("Record wrote frame " + std::to_string(index), std::chrono::seconds(10)));
}

std::shared_ptr<dai::RecordStatus> takeStatus(const std::shared_ptr<dai::MessageQueue>& queue) {
    auto status = record_test::getFor<dai::RecordStatus>(*queue, std::chrono::seconds(15));
    REQUIRE(status != nullptr);
    return status;
}

void checkStopped(const dai::RecordStatus& status, std::int32_t segment, std::int64_t count, std::int64_t first, std::int64_t last, std::int64_t skipped) {
    CHECK(status.state == dai::RecordStatus::State::STOPPED);
    CHECK(status.segment == segment);
    CHECK(status.frameCount == count);
    CHECK(status.firstSequenceNum == first);
    CHECK(status.lastSequenceNum == last);
    CHECK(status.skippedFrames == skipped);
}

bool named(const std::vector<record_test::RecordingView>& rows, const std::string& name) {
    return findRecording(rows, name) != nullptr;
}

bool holisticNamed(const std::vector<record_test::RecordingView>& rows) {
    for(const auto& row : rows) {
        if(row.name.rfind("holistic_", 0) == 0) return true;
    }
    return false;
}

bool downloadFinished(const LogCapture& log) {
    std::string last;
    for(const auto& text : log.texts()) {
        if(text.find("Record download") != std::string::npos) last = text;
    }
    if(last.empty()) return false;
    std::smatch match;
    std::regex numbers("(\\d+)/(\\d+)");
    if(!std::regex_search(last, match, numbers)) return false;
    return match[1].str() == match[2].str();
}

void expectFiles(const std::filesystem::path& dir, const std::vector<std::string>& names) {
    CHECK(allFiles(dir) == names);
}

void skipUnlessThree(dai::Device& device) {
    if(device.getConnectedCameras().size() < 3) SKIP("fewer than three cameras");
}

struct CamOut {
    std::shared_ptr<dai::node::Camera> camera;
    dai::Node::Output* output = nullptr;
    std::shared_ptr<dai::MessageQueue> queue;
};

std::vector<CamOut> addCameras(dai::Pipeline& pipeline, std::uint32_t width, std::uint32_t height, float fps, unsigned queueSize, bool blocking) {
    std::vector<CamOut> cameras;
    for(const auto socket : {dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        CamOut cam;
        cam.camera = pipeline.create<dai::node::Camera>()->build(socket);
        cam.output = cam.camera->requestOutput({width, height}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, fps);
        cam.queue = cam.output->createOutputQueue(queueSize, blocking);
        cameras.push_back(std::move(cam));
    }
    return cameras;
}

std::filesystem::path oneTar(const std::filesystem::path& out) {
    const std::regex name("^recording_\\d{4}-\\d{2}-\\d{2}_\\d{2}-\\d{2}-\\d{2}\\.tar\\.gz$");
    std::filesystem::path found;
    for(const auto& entry : std::filesystem::directory_iterator(out)) {
        if(!entry.is_regular_file()) continue;
        if(!std::regex_match(entry.path().filename().string(), name)) continue;
        REQUIRE(found.empty());
        found = entry.path();
    }
    REQUIRE(!found.empty());
    return found;
}

void checkGzip(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    unsigned char magic[2] = {0, 0};
    input.read(reinterpret_cast<char*>(magic), 2);
    CHECK(magic[0] == 0x1f);
    CHECK(magic[1] == 0x8b);
}

int countPrefixed(const std::vector<std::string>& names, const std::string& prefix) {
    int count = 0;
    for(const auto& name : names) {
        if(name.rfind(prefix, 0) != 0 || !record_test::endsWith(name, ".dai")) continue;
        const auto digits = name.substr(prefix.size(), name.size() - prefix.size() - 4);
        if(digits.size() != 8) continue;
        bool numeric = true;
        for(const char ch : digits) numeric = numeric && ch >= '0' && ch <= '9';
        if(numeric) ++count;
    }
    return count;
}

std::filesystem::path recordFive(Store& store, const std::string& name, bool setTransfer, bool transfer) {
    auto& pipeline = store.begin();
    auto raw = addRaw(pipeline, store.dir.path, name, setTransfer, transfer);
    pipeline.start();
    auto started = takeStatus(raw.status);
    CHECK(started->state == dai::RecordStatus::State::STARTED);
    CHECK(started->segment == 0);
    for(int index = 0; index < 5; ++index) sendWrote(raw.frames, store.devLog, index);
    store.stop();
    auto stopped = getStatus(*raw.node);
    REQUIRE(stopped != nullptr);
    checkStopped(*stopped, 0, 5, 0, 4, 0);
    CHECK(record_test::endsWith(stopped->path, "/" + name));
    return std::filesystem::path(stopped->path);
}

}  // namespace

TEST_CASE("VR2 downloaded frames match the sent rows", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR2");
    auto& pipeline = store.begin();
    auto raw = addRaw(pipeline, store.dir.path, name, true, false);
    pipeline.start();
    REQUIRE(takeStatus(raw.status)->state == dai::RecordStatus::State::STARTED);
    std::vector<std::vector<std::uint8_t>> sent;
    for(int index = 0; index < 5; ++index) {
        auto frame = makeImg(64, 48, index, index);
        auto data = frame->getData();
        sent.emplace_back(data.begin(), data.end());
        sendFrame(raw.frames, frame);
        REQUIRE(store.devLog.waitFor("Record wrote frame " + std::to_string(index), std::chrono::seconds(10)));
    }
    store.stop();
    downloadRecording(*store.device, name, store.dir.path);
    for(int index = 0; index < 5; ++index) {
        auto loaded = loadImg(store.dir.path / name / "cam" / record_test::frameFileName("cam", index));
        REQUIRE(loaded);
        CHECK(loaded->fb.width == 64);
        CHECK(loaded->fb.height == 48);
        CHECK(loaded->getType() == dai::ImgFrame::Type::NV12);
        CHECK(loaded->fb.stride >= 64);
        CHECK(loaded->getSequenceNum() == index);
        CHECK(replay_test::pixelsEqual(*loaded, sent[static_cast<std::size_t>(index)], 64, 48, dai::ImgFrame::Type::NV12));
    }
}

static std::shared_ptr<dai::InputQueue> armControl(const RawNode& raw) {
    return raw.node->inputControl.createInputQueue();
}

static void sendIdleFrame(Store& store, const RawNode& raw, int index, std::int64_t sequence) {
    sendFrame(raw.frames, makeImg(64, 48, index, sequence));
    REQUIRE(store.devLog.waitFor("Record idle frame " + std::to_string(sequence), std::chrono::seconds(10)));
}

static void sendWroteFrame(Store& store, const RawNode& raw, int index, std::int64_t sequence) {
    const auto needle = "Record wrote frame " + std::to_string(sequence);
    const int before = store.devLog.countSubstring(needle);
    sendFrame(raw.frames, makeImg(64, 48, index, sequence));
    REQUIRE(record_test::waitUntil([&] { return store.devLog.countSubstring(needle) > before; }, std::chrono::seconds(10)));
}

static std::vector<std::string> archiveNames(const std::filesystem::path& tar) {
    auto names = dai::utility::filenamesInArchive(tar);
    std::sort(names.begin(), names.end());
    return names;
}

static void checkRawMembers(const std::filesystem::path& tar, bool imu) {
    checkGzip(tar);
    const auto names = archiveNames(tar);
    int other = 0;
    bool config = false;
    bool cameraInfo = false;
    bool imuFile = false;
    for(const auto& name : names) {
        if(name == "record_config.json") {
            config = true;
            continue;
        }
        if(name == "camera_info.json") {
            cameraInfo = true;
            continue;
        }
        if(name == "IMU.mcap") {
            imuFile = true;
            continue;
        }
        const bool frame = name.rfind("CameraCAM_", 0) == 0;
        if(!frame) ++other;
    }
    CHECK(config);
    CHECK(cameraInfo);
    CHECK(imuFile == imu);
    CHECK(other == 0);
    const int countA = countPrefixed(names, "CameraCAM_A/CameraCAM_A_");
    const int countB = countPrefixed(names, "CameraCAM_B/CameraCAM_B_");
    const int countC = countPrefixed(names, "CameraCAM_C/CameraCAM_C_");
    CHECK(countA >= 80);
    CHECK(countA <= 120);
    CHECK(countB >= 80);
    CHECK(countB <= 120);
    CHECK(countC >= 80);
    CHECK(countC <= 120);
    CHECK(std::abs(countA - countB) <= 1);
    CHECK(std::abs(countB - countC) <= 1);
    CHECK(std::abs(countA - countC) <= 1);
    const auto configBytes = dai::utility::readFileInArchive(tar, "record_config.json");
    const auto parsed = nlohmann::json::parse(configBytes.begin(), configBytes.end());
    CHECK(parsed["format"] == "RAW_FRAMES");
    CHECK(parsed["streams"]["CameraCAM_A"]["fps"] == 10);
    CHECK(parsed["streams"]["CameraCAM_B"]["fps"] == 10);
    CHECK(parsed["streams"]["CameraCAM_C"]["fps"] == 10);
}

static std::filesystem::path runHolistic(Store& store, dai::RecordConfig config, bool imu, int seconds) {
    skipUnlessThree(*store.device);
    auto& pipeline = store.begin();
    auto cameras = addCameras(pipeline, 1280, 720, 10.f, 4, false);
    std::shared_ptr<dai::MessageQueue> imuQueue;
    if(imu) {
        auto node = pipeline.create<dai::node::IMU>();
        node->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 100);
        imuQueue = node->out.createOutputQueue(16, false);
    }
    pipeline.enableHolisticRecord(config);
    pipeline.start();
    std::this_thread::sleep_for(std::chrono::seconds(seconds));
    store.stop();
    (void)cameras;
    (void)imuQueue;
    return oneTar(store.dir.path);
}

TEST_CASE("VR8 delete removes the recording", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR8");
    recordFive(store, name, true, false);
    deleteRecording(*store.device, name);
    CHECK(findRecording(listRecordings(*store.device), name) == nullptr);
    REQUIRE_THROWS(deleteRecording(*store.device, name));
}

TEST_CASE("VR10 the default transfer copies five files and removes the device copy", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR10");
    auto& pipeline = store.begin();
    auto raw = addRaw(pipeline, store.dir.path, name, false, false);
    pipeline.start();
    REQUIRE(takeStatus(raw.status)->state == dai::RecordStatus::State::STARTED);
    for(int index = 0; index < 5; ++index) sendWrote(raw.frames, store.devLog, index);
    store.stop();
    CHECK(fileCount(store.dir.path / name / "cam") == 5);
    CHECK(findRecording(listRecordings(*store.device), name) == nullptr);
    CHECK(store.hostLog.count(LineLevel::WARN, "Record download") >= 1);
    CHECK(downloadFinished(store.hostLog));
}

TEST_CASE("VR11 keep on device leaves the recording listed", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR11");
    auto& pipeline = store.begin();
    auto raw = addRaw(pipeline, store.dir.path, name, false, false);
    setKeepOnDevice(*raw.node, true);
    pipeline.start();
    REQUIRE(takeStatus(raw.status)->state == dai::RecordStatus::State::STARTED);
    for(int index = 0; index < 5; ++index) sendWrote(raw.frames, store.devLog, index);
    store.stop();
    CHECK(fileCount(store.dir.path / name / "cam") == 5);
    CHECK(named(listRecordings(*store.device), name));
}

TEST_CASE("VR15 a device recording replays its raw frames", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR15");
    const auto path = recordFive(store, name, true, false);
    auto& pipeline = store.replacePipeline();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    replay_test::setSource(*replay, std::filesystem::path(path.string() + "/cam"), replay_test::Location::DEVICE);
    replay_test::setLoop(*replay, false);
    replay_test::setStopPipelineAtEnd(*replay, false);
    replay_test::setFps(*replay, 0.f);
    auto out = replay->out.createOutputQueue(16, true);
    pipeline.start();
    for(int index = 0; index < 5; ++index) {
        auto frame = record_test::getFor<dai::ImgFrame>(*out, std::chrono::seconds(15));
        REQUIRE(frame != nullptr);
        CHECK(frame->getSequenceNum() == index);
        CHECK(record_test::timestampMs(frame->getTimestampDevice()) == static_cast<std::int64_t>(index) * 100);
        auto sent = makeImg(64, 48, index, index);
        const auto bytes = sent->getData();
        CHECK(replay_test::pixelsEqual(*frame, {bytes.begin(), bytes.end()}, 64, 48, dai::ImgFrame::Type::NV12));
    }
}

struct EncodedRecording {
    std::filesystem::path directory;
    std::shared_ptr<dai::RecordStatus> stopped;
};

static EncodedRecording recordEncoded(Store& store, const std::string& name, dai::VideoEncoderProperties::Profile profile, bool changeProfile) {
    auto& pipeline = store.begin();
    const auto source = store.dir.path / "src";
    // 320x240: the host sends the frames over the link at 10 fps; 1080p needs 31 MB/s and can lose a frame on USB2.
    makeDaiDir(source, 320, 240, rangeSeq(50), rangeTs(50));
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    replay_test::setRunOnHost(*replay, true);
    replay_test::setSource(*replay, source);
    replay_test::setLoop(*replay, false);
    replay_test::setStopPipelineAtEnd(*replay, false);
    replay_test::setFps(*replay, 10.f);
    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(25.f, dai::VideoEncoderProperties::Profile::H264_MAIN);
    if(changeProfile) encoder->setProfile(profile);
    replay->out.link(encoder->input);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record_test::watchNode(*record);
    setFormat(*record, record_test::Format::VIDEO);
    setRecordingName(*record, name);
    setOutputDirectory(*record, store.dir.path);
    setStreamName(*record, "enc");
    setFps(*record, 25u);
    setTransferToHost(*record, false);
    encoder->out.link(record->input);
    auto status = record->status.createOutputQueue(16, true);
    pipeline.start();
    REQUIRE(takeStatus(status)->state == dai::RecordStatus::State::STARTED);
    REQUIRE(record_test::waitUntil([&] { return store.devLog.countSubstring("Record wrote frame") >= 50; }, std::chrono::seconds(60)));
    store.stop();
    EncodedRecording done;
    done.directory = std::filesystem::path(getStatus(*record)->path);
    done.stopped = getStatus(*record);
    return done;
}

static void checkEncodedFiles(Store& store, const EncodedRecording& done) {
    downloadRecording(*store.device, done.directory.filename().string(), store.dir.path);
    const auto hostDir = store.dir.path / done.directory.filename();
    expectFiles(hostDir, {"enc.mcap", "enc.mp4"});
    const auto messages = record_test::readMcap(hostDir / "enc.mcap");
    REQUIRE(messages.size() == 50);
    for(std::size_t index = 1; index < messages.size(); ++index) {
        CHECK(messages[index].sequenceNum == messages[index - 1].sequenceNum + 1);
    }
    REQUIRE(done.stopped != nullptr);
    checkStopped(*done.stopped, 0, 50, messages.front().sequenceNum, messages.back().sequenceNum, 0);
    CHECK(record_test::countVideoFrames(hostDir / "enc.mp4", hostDir / "enc.mcap") == 50);
    CHECK(std::fabs(record_test::videoDurationS(hostDir / "enc.mp4") - 2.0) <= 0.04);
    CHECK(store.devLog.countSubstring("expected write rate") == 0);
    CHECK(store.hostLog.countSubstring("expected write rate") == 0);
}

TEST_CASE("VR19 two triggered segments on the device", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR19");
    auto& pipeline = store.begin();
    auto raw = addRaw(pipeline, store.dir.path, name, true, false);
    setWaitForTrigger(*raw.node, true);
    setPreTriggerFrames(*raw.node, 0);
    auto control = armControl(raw);
    pipeline.start();
    for(int index = 0; index < 3; ++index) sendIdleFrame(store, raw, index, index);
    control->send(record_test::startControl());
    auto started = takeStatus(raw.status);
    CHECK(started->state == dai::RecordStatus::State::STARTED);
    CHECK(started->segment == 0);
    for(int index = 3; index <= 5; ++index) sendWroteFrame(store, raw, index, index);
    control->send(record_test::stopControl());
    auto stopped = takeStatus(raw.status);
    checkStopped(*stopped, 0, 3, 3, 5, 0);
    for(int index = 6; index <= 7; ++index) sendIdleFrame(store, raw, index, index);
    control->send(record_test::startControl());
    auto startedAgain = takeStatus(raw.status);
    CHECK(startedAgain->state == dai::RecordStatus::State::STARTED);
    CHECK(startedAgain->segment == 1);
    sendWroteFrame(store, raw, 8, 8);
    sendWroteFrame(store, raw, 9, 9);
    control->send(record_test::stopControl());
    auto stoppedAgain = takeStatus(raw.status);
    checkStopped(*stoppedAgain, 1, 2, 8, 9, 0);
    store.stop();
    downloadRecording(*store.device, name, store.dir.path);
    expectFiles(store.dir.path / name / "cam", {"cam_00000003.dai", "cam_00000004.dai", "cam_00000005.dai", "cam_00000008.dai", "cam_00000009.dai"});
}

TEST_CASE("VR22 two streams land in one recording", "[record][device]") {
    Store store;
    const auto name = uniqueName("VR22");
    auto& pipeline = store.begin();
    auto left = addRaw(pipeline, store.dir.path, name, true, false, "left");
    auto right = addRaw(pipeline, store.dir.path, name, true, false, "right");
    pipeline.start();
    for(int index = 0; index < 2; ++index) {
        sendWroteFrame(store, left, index, index);
        sendWroteFrame(store, right, index, index);
    }
    store.stop();
    downloadRecording(*store.device, name, store.dir.path);
    expectFiles(store.dir.path / name / "left", {"left_00000000.dai", "left_00000001.dai"});
    expectFiles(store.dir.path / name / "right", {"right_00000000.dai", "right_00000001.dai"});
}

TEST_CASE("VR24 legacy encoded files transfer to the host", "[record][device]") {
    Store store;
    const auto before = listRecordings(*store.device);
    auto& pipeline = store.begin();
    const auto source = store.dir.path / "src";
    makeDaiDir(source, 130, 130, rangeSeq(10), rangeTs(10));
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    replay_test::setRunOnHost(*replay, true);
    replay_test::setSource(*replay, source);
    replay_test::setFast(*replay);
    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(30.f, dai::VideoEncoderProperties::Profile::H264_MAIN);
    replay->out.link(encoder->input);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record_test::watchNode(*record);
    setRecordVideoFile(*record, store.dir.path / "v.mp4");
    setRecordMetadataFile(*record, store.dir.path / "v.mcap");
    encoder->out.link(record->input);
    pipeline.start();
    CHECK(record->runOnHost() == false);
    REQUIRE(record_test::waitUntil([&] { return store.devLog.countSubstring("Record wrote frame") >= 10; }, std::chrono::seconds(30)));
    store.stop();
    CHECK(std::filesystem::is_regular_file(store.dir.path / "v.mp4"));
    CHECK(std::filesystem::is_regular_file(store.dir.path / "v.mcap"));
    CHECK(record_test::countVideoFrames(store.dir.path / "v.mp4", store.dir.path / "v.mcap") == 10);
    CHECK(listRecordings(*store.device).size() == before.size());
    CHECK(store.hostLog.countSubstring("Record download") >= 1);
}

TEST_CASE("VR26 a legacy image recording runs on the host", "[record][device]") {
    Store store;
    auto& pipeline = store.begin();
    auto camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto* output = camera->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 10.f);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record_test::watchNode(*record);
    setRecordVideoFile(*record, store.dir.path / "v.avi");
    setRecordMetadataFile(*record, store.dir.path / "v.mcap");
    output->link(record->input);
    // The record input gets every frame this queue gets. Counting them keeps the camera start time out of the check.
    auto seen = output->createOutputQueue(32, false);
    pipeline.start();
    CHECK(record->runOnHost());
    int received = 0;
    while(received < 15 && record_test::getFor<dai::ImgFrame>(*seen, std::chrono::seconds(5)) != nullptr) ++received;
    REQUIRE(received == 15);
    store.stop();
    CHECK(std::filesystem::is_regular_file(store.dir.path / "v.avi"));
    CHECK(std::filesystem::is_regular_file(store.dir.path / "v.mcap"));
    const int frames = record_test::countVideoFrames(store.dir.path / "v.avi", store.dir.path / "v.mcap");
    CHECK(frames >= 15);
    CHECK(frames <= 25);

    auto& again = store.replacePipeline();
    auto cameraAgain = again.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto* outputAgain = cameraAgain->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 10.f);
    auto recordAgain = again.create<dai::node::RecordVideo>();
    record_test::watchNode(*recordAgain);
    setRecordVideoFile(*recordAgain, store.dir.path / "v2.avi");
    setRecordMetadataFile(*recordAgain, store.dir.path / "v2.mcap");
    setRunOnHost(*recordAgain, false);
    outputAgain->link(recordAgain->input);
    REQUIRE_THROWS(again.start());
}

TEST_CASE("VV3 fifty encoded frames keep consecutive sequence numbers", "[record][device]") {
    Store store;
    const auto done = recordEncoded(store, uniqueName("VV3"), dai::VideoEncoderProperties::Profile::H264_MAIN, false);
    checkEncodedFiles(store, done);
}

TEST_CASE("VV5 MJPEG video keeps fifty frames", "[record][device]") {
    Store store;
    const auto name = uniqueName("VV5");
    auto& pipeline = store.begin();
    const auto source = store.dir.path / "src";
    makeDaiDir(source, 1920, 1080, rangeSeq(50), rangeTs(50));
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    replay_test::setRunOnHost(*replay, true);
    replay_test::setSource(*replay, source);
    replay_test::setLoop(*replay, false);
    replay_test::setStopPipelineAtEnd(*replay, false);
    replay_test::setFps(*replay, 10.f);
    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(25.f, dai::VideoEncoderProperties::Profile::H264_MAIN);
    encoder->setProfile(dai::VideoEncoderProperties::Profile::MJPEG);
    replay->out.link(encoder->input);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record_test::watchNode(*record);
    setFormat(*record, record_test::Format::VIDEO);
    setRecordingName(*record, name);
    setOutputDirectory(*record, store.dir.path);
    setStreamName(*record, "enc");
    setFps(*record, 25u);
    setTransferToHost(*record, false);
    encoder->out.link(record->input);
    pipeline.start();
    REQUIRE(record_test::waitUntil([&] { return store.devLog.countSubstring("Record wrote frame") >= 50; }, std::chrono::seconds(60)));
    store.stop();
    downloadRecording(*store.device, name, store.dir.path);
    expectFiles(store.dir.path / name, {"enc.mcap", "enc.mp4"});
    CHECK(record_test::countVideoFrames(store.dir.path / name / "enc.mp4", store.dir.path / name / "enc.mcap") == 50);
}

TEST_CASE("VH1 holistic raw frames from three cameras", "[record][device]") {
    Store store;
    dai::RecordConfig config;
    config.outputDir = store.dir.path;
    config.format = dai::RecordFormat::RAW_FRAMES;
    const auto tar = runHolistic(store, config, false, 10);
    checkRawMembers(tar, false);
    int files = 0;
    for(const auto& entry : std::filesystem::directory_iterator(store.dir.path)) {
        if(entry.is_regular_file()) ++files;
    }
    CHECK(files == 1);
    CHECK_FALSE(holisticNamed(listRecordings(*store.device)));
}

TEST_CASE("VH3 holistic raw frames include the IMU", "[record][device]") {
    Store store;
    dai::RecordConfig config;
    config.outputDir = store.dir.path;
    config.format = dai::RecordFormat::RAW_FRAMES;
    const auto tar = runHolistic(store, config, true, 10);
    checkRawMembers(tar, true);
}

TEST_CASE("VH4 holistic video writes one mp4 and mcap per camera", "[record][device]") {
    Store store;
    skipUnlessThree(*store.device);
    dai::RecordConfig config;
    config.outputDir = store.dir.path;
    config.format = dai::RecordFormat::VIDEO;
    auto& pipeline = store.begin();
    auto cameras = addCameras(pipeline, 1280, 720, 10.f, 4, false);
    (void)cameras;
    pipeline.enableHolisticRecord(config);
    pipeline.start();
    std::this_thread::sleep_for(std::chrono::seconds(10));
    store.stop();
    const auto tar = oneTar(store.dir.path);
    const auto names = archiveNames(tar);
    const std::vector<std::string> expected = {"CameraCAM_A.mcap",
                                               "CameraCAM_A.mp4",
                                               "CameraCAM_B.mcap",
                                               "CameraCAM_B.mp4",
                                               "CameraCAM_C.mcap",
                                               "CameraCAM_C.mp4",
                                               "camera_info.json",
                                               "record_config.json"};
    CHECK(names == expected);
    const auto configBytes = dai::utility::readFileInArchive(tar, "record_config.json");
    const auto parsed = nlohmann::json::parse(configBytes.begin(), configBytes.end());
    CHECK(parsed["format"] == "VIDEO");
}

TEST_CASE("VH11 holistic replay returns frames from each camera", "[record][device]") {
    Store store;
    dai::RecordConfig config;
    config.outputDir = store.dir.path;
    config.format = dai::RecordFormat::RAW_FRAMES;
    const auto tar = runHolistic(store, config, false, 10);
    auto& pipeline = store.replacePipeline();
    skipUnlessThree(*store.device);
    auto cameras = addCameras(pipeline, 1280, 720, 10.f, 16, true);
    pipeline.enableHolisticReplay(tar.string());
    pipeline.start();
    for(const auto& camera : cameras) {
        int count = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while(count < 50 && std::chrono::steady_clock::now() < deadline) {
            auto frame = record_test::getFor<dai::ImgFrame>(*camera.queue, std::chrono::seconds(5));
            if(frame == nullptr) break;
            CHECK(frame->getWidth() == 1280);
            CHECK(frame->getHeight() == 720);
            ++count;
        }
        CHECK(count >= 50);
    }
}
