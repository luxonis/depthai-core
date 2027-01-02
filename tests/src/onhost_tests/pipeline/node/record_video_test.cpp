#include <catch2/catch_all.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <optional>
#include <sstream>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/datatype/RecordControl.hpp"
#include "depthai/pipeline/datatype/RecordStatus.hpp"
#include "depthai/pipeline/node/host/Record.hpp"
#include "depthai/utility/RecordReplay.hpp"
#include "depthai/utility/Serialization.hpp"

namespace {

struct TempDir {
    std::filesystem::path path;
    TempDir() {
        path = std::filesystem::temp_directory_path() / ("dai-record-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
};

std::shared_ptr<dai::ImgFrame> makeFrame(std::int64_t sequence, std::uint32_t width, std::uint32_t height, std::uint8_t fill) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(dai::ImgFrame::Type::NV12);
    const std::size_t bytes = static_cast<std::size_t>(width) * height * 3 / 2;
    frame->setData(std::vector<std::uint8_t>(bytes, fill));
    frame->setSequenceNum(sequence);
    frame->setTimestamp(std::chrono::steady_clock::now());
    return frame;
}

std::optional<dai::RecordStatus> waitForState(dai::node::RecordVideo& node, dai::RecordStatus::State state, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while(std::chrono::steady_clock::now() < deadline) {
        auto status = node.getStatus();
        if(status && status->state == state) return status;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return node.getStatus();
}

void waitForFile(const std::filesystem::path& path) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(std::chrono::steady_clock::now() < deadline) {
        if(std::filesystem::is_regular_file(path)) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

}  // namespace

TEST_CASE("RecordControl and RecordStatus round-trip") {
    REQUIRE(dai::RecordControl::start(4, std::chrono::milliseconds(250))->maxSizeKb == -1);
    REQUIRE(dai::RecordControl::stop()->maxSizeKb == -1);
    auto control = dai::RecordControl::start(4, std::chrono::milliseconds(250), 8);
    control->setSequenceNum(7);
    dai::RecordControl restoredControl;
    dai::utility::deserialize(dai::utility::serialize(*control), restoredControl);
    REQUIRE(restoredControl.command == dai::RecordControl::Command::START);
    REQUIRE(restoredControl.maxFrames == 4);
    REQUIRE(restoredControl.maxDurationMs == 250);
    REQUIRE(restoredControl.maxSizeKb == 8);
    REQUIRE(restoredControl.getSequenceNum() == 7);
    REQUIRE(restoredControl.getDatatype() == dai::DatatypeEnum::RecordControl);

    dai::RecordStatus status;
    status.state = dai::RecordStatus::State::FAILED;
    status.segment = 2;
    status.frameCount = 3;
    status.firstSequenceNum = 8;
    status.lastSequenceNum = 11;
    status.skippedFrames = 1;
    status.path = "recording/frames";
    status.error = "Record storage is full";
    status.setSequenceNum(1);
    dai::RecordStatus restoredStatus;
    dai::utility::deserialize(dai::utility::serialize(status), restoredStatus);
    REQUIRE(restoredStatus.state == dai::RecordStatus::State::FAILED);
    REQUIRE(restoredStatus.segment == 2);
    REQUIRE(restoredStatus.frameCount == 3);
    REQUIRE(restoredStatus.firstSequenceNum == 8);
    REQUIRE(restoredStatus.lastSequenceNum == 11);
    REQUIRE(restoredStatus.skippedFrames == 1);
    REQUIRE(restoredStatus.path == "recording/frames");
    REQUIRE(restoredStatus.error == "Record storage is full");
    REQUIRE(restoredStatus.getSequenceNum() == 1);
    REQUIRE(restoredStatus.getDatatype() == dai::DatatypeEnum::RecordStatus);
}

TEST_CASE("RecordConfig format JSON") {
    dai::RecordConfig config;
    config.outputDir = "/tmp/recordings";
    config.compressionLevel = dai::RecordConfig::CompressionLevel::NONE;
    config.videoEncoding.enabled = false;
    config.format = dai::RecordFormat::RAW_FRAMES;
    config.keepOnDevice = true;
    config.streams["CameraCAM_A"] = dai::RecordConfig::StreamConfig{30.5f};
    const nlohmann::json written = config;
    REQUIRE(written.at("format") == "RAW_FRAMES");
    REQUIRE(written.at("keepOnDevice") == true);
    REQUIRE(written.at("streams").at("CameraCAM_A").at("fps") == 30.5f);

    auto parsed = written.get<dai::RecordConfig>();
    REQUIRE(parsed.format == dai::RecordFormat::RAW_FRAMES);
    REQUIRE(parsed.keepOnDevice);
    REQUIRE(parsed.streams.at("CameraCAM_A").fps == 30.5f);

    auto unknown = written;
    unknown["format"] = "NOPE";
    REQUIRE_THROWS_WITH(unknown.get<dai::RecordConfig>(), Catch::Matchers::ContainsSubstring("Unknown record format: NOPE"));
}

TEST_CASE("RecordConfig optional JSON keys") {
    const auto minimal = nlohmann::json::parse(R"({"outputDir":"output-minimal","videoEncoding":{"enabled":false}})");
    const auto parsed = minimal.get<dai::RecordConfig>();
    REQUIRE(parsed.outputDir.string() == "output-minimal");
    REQUIRE_FALSE(parsed.videoEncoding.enabled);
    REQUIRE(parsed.videoEncoding.bitrate == 0);
    REQUIRE(parsed.videoEncoding.profile == dai::RecordConfig::Profile::H264_MAIN);
    REQUIRE_FALSE(parsed.videoEncoding.lossless);
    REQUIRE(parsed.videoEncoding.quality == 80);
    REQUIRE(parsed.compressionLevel == dai::RecordConfig::CompressionLevel::DEFAULT);
    REQUIRE(parsed.syncCameraOutputs);
    REQUIRE(parsed.format == dai::RecordFormat::VIDEO);
    REQUIRE_FALSE(parsed.keepOnDevice);

    const auto outputOnly = nlohmann::json::parse(R"({"outputDir":"out"})");
    const auto defaults = outputOnly.get<dai::RecordConfig>();
    REQUIRE(defaults.videoEncoding.enabled);
    REQUIRE(defaults.compressionLevel == dai::RecordConfig::CompressionLevel::DEFAULT);
    REQUIRE(defaults.videoEncoding.profile == dai::RecordConfig::Profile::H264_MAIN);

    const auto encodingOn = nlohmann::json::parse(R"({"outputDir":"out","videoEncoding":{"enabled":true}})");
    const auto encoded = encodingOn.get<dai::RecordConfig>();
    REQUIRE(encoded.videoEncoding.enabled);
    REQUIRE(encoded.videoEncoding.bitrate == 0);
    REQUIRE(encoded.videoEncoding.profile == dai::RecordConfig::Profile::H264_MAIN);

    REQUIRE_THROWS_WITH(nlohmann::json::parse(R"({"videoEncoding":{"enabled":false}})").get<dai::RecordConfig>(),
                        Catch::Matchers::ContainsSubstring("outputDir"));
}

TEST_CASE("RecordVideo pipeline stop drains frames already received before START", "[spec-quick]") {
    TempDir dir;
    dai::Pipeline pipeline(false);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record->setFormat(dai::RecordFormat::RAW_FRAMES).setOutputDirectory(dir.path).setRecordingName("stop-flush");
    record->setWaitForTrigger(true).setPreTriggerFrames(8);
    record->input.setMaxSize(16);
    auto control = record->inputControl.createInputQueue();
    auto status = record->status.createOutputQueue(16, false);
    std::promise<void> started;
    auto startedFuture = started.get_future();
    std::promise<void> allowWrites;
    auto allowed = allowWrites.get_future().share();
    status->addCallback([&](const std::shared_ptr<dai::ADatatype>& message) {
        auto value = std::dynamic_pointer_cast<dai::RecordStatus>(message);
        if(value && value->state == dai::RecordStatus::State::STARTED) {
            started.set_value();
            allowed.wait();
        }
    });
    pipeline.start();
    for(int index = 0; index < 8; ++index) record->input.send(makeFrame(index, 64, 48, 90));
    const auto idleDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(record->input.getSize() && std::chrono::steady_clock::now() < idleDeadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    control->send(dai::RecordControl::start());
    const bool signalled = startedFuture.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
    if(!signalled) {
        allowWrites.set_value();
        pipeline.stop();
        pipeline.wait();
    }
    REQUIRE(signalled);
    auto shutdown = std::async(std::launch::async, [&] {
        pipeline.stop();
        pipeline.wait();
    });
    const auto stoppingDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(record->isRunning() && std::chrono::steady_clock::now() < stoppingDeadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    allowWrites.set_value();
    shutdown.get();
    auto stopped = record->getStatus();
    REQUIRE(stopped);
    REQUIRE(stopped->state == dai::RecordStatus::State::STOPPED);
    REQUIRE(stopped->frameCount == 8);
    REQUIRE(stopped->firstSequenceNum == 0);
    REQUIRE(stopped->lastSequenceNum == 7);
}

TEST_CASE("RecordVideo publishes ERROR when metadata cannot flush at close", "[spec-quick][close-error]") {
    if(!std::filesystem::exists("/dev/full")) SKIP("Requires /dev/full for a deterministic close-time storage error");
    TempDir dir;
    dai::Pipeline pipeline(false);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record->setOutputDirectory(dir.path).setRecordingName("close-error").setPreTriggerFrames(0);
    auto input = record->input.createInputQueue();
    auto control = record->inputControl.createInputQueue();
    pipeline.start();
    std::filesystem::create_symlink("/dev/full", dir.path / "close-error" / "frames.mcap");
    input->send(makeFrame(0, 64, 48, 90));
    waitForFile(dir.path / "close-error" / "frames.avi");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto active = record->getStatus();
    REQUIRE(active);
    REQUIRE(active->state == dai::RecordStatus::State::STARTED);
    control->send(dai::RecordControl::stop());
    const auto error = waitForState(*record, dai::RecordStatus::State::FAILED, std::chrono::seconds(2));
    REQUIRE(error);
    REQUIRE(error->state == dai::RecordStatus::State::FAILED);
    REQUIRE_THAT(error->error, Catch::Matchers::ContainsSubstring("metadata close failed"));
    REQUIRE(error->frameCount == 1);
    pipeline.stop();
    pipeline.wait();
}
