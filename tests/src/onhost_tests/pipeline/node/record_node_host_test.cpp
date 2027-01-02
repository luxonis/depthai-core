#include <cmath>
#include <cstdlib>
#include <regex>

#include "../../../helpers/record_test_support.hpp"

namespace {

using Catch::Matchers::ContainsSubstring;
using record_test::expectFiles;
using record_test::expectStatus;
using record_test::HostRecord;
using record_test::makeEnc;
using record_test::makeEnc265;
using record_test::makeEncPad;
using record_test::makeImg;
using record_test::sendFrame;

constexpr auto kWait = std::chrono::seconds(10);

void wrote(record_test::HostRecord& fx, std::int64_t sequence) {
    REQUIRE(fx.log.waitFor("Record wrote frame " + std::to_string(sequence), kWait));
}

void idle(record_test::HostRecord& fx, std::int64_t sequence) {
    REQUIRE(fx.log.waitFor("Record idle frame " + std::to_string(sequence), kWait));
}

void sendRaw(record_test::HostRecord& fx, int n, std::int64_t sequence) {
    sendFrame(fx.frames, makeImg(64, 48, n, sequence));
}

void sendRawWrote(record_test::HostRecord& fx, int n) {
    sendRaw(fx, n, n);
    wrote(fx, n);
}

void armTrigger(record_test::HostRecord& fx, std::int32_t preTriggerFrames) {
    record_test::setWaitForTrigger(*fx.node, true);
    record_test::setPreTriggerFrames(*fx.node, preTriggerFrames);
    fx.control();
}

int warnCount(const record_test::HostRecord& fx, const std::string& substring = "") {
    return fx.log.count(record_test::LineLevel::WARN, substring);
}

std::shared_ptr<dai::RecordStatus> readStopped(record_test::HostRecord& fx) {
    auto stopped = record_test::stopAndStatus(fx.pipeline, fx.status, *fx.node);
    REQUIRE(stopped != nullptr);
    CHECK(stopped->state == dai::RecordStatus::State::STOPPED);
    return stopped;
}

std::shared_ptr<dai::RecordStatus> stoppedOf(
    record_test::HostRecord& fx, std::int32_t segment, std::int32_t frames, std::int64_t first, std::int64_t last, std::int32_t skipped) {
    auto stopped = readStopped(fx);
    REQUIRE(stopped->skippedFrames == skipped);
    CHECK(stopped->segment == segment);
    CHECK(stopped->frameCount == frames);
    CHECK(stopped->firstSequenceNum == first);
    CHECK(stopped->lastSequenceNum == last);
    return stopped;
}

void sendControl(record_test::HostRecord& fx, const std::shared_ptr<dai::RecordControl>& control) {
    fx.control()->send(control);
}

}  // namespace

void legacyFiles(HostRecord& fx) {
    record_test::setRecordVideoFile(*fx.node, fx.dir.path / "v.avi");
    record_test::setRecordMetadataFile(*fx.node, fx.dir.path / "v.mcap");
}

void sendAt(HostRecord& fx, int n, const std::chrono::steady_clock::time_point& origin, int offsetMs) {
    std::this_thread::sleep_until(origin + std::chrono::milliseconds(offsetMs));
    sendRawWrote(fx, n);
}

TEST_CASE("trigger, duration, and the pre-trigger buffer", "[record][host]") {
    {
        HostRecord fx;
        armTrigger(fx, 0);
        fx.pipeline.start();
        for(int n = 0; n < 3; ++n) {
            sendRaw(fx, n, n);
            idle(fx, n);
        }
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        for(int n = 3; n <= 5; ++n) sendRawWrote(fx, n);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 3, 3, 5, 0);
        for(int n = 6; n <= 7; ++n) {
            sendRaw(fx, n, n);
            idle(fx, n);
        }
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 1, 0, -1, -1, 0);
        sendRawWrote(fx, 8);
        sendRawWrote(fx, 9);
        stoppedOf(fx, 1, 2, 8, 9, 0);
        expectFiles(fx.streamDir(), {"cam_00000003.dai", "cam_00000004.dai", "cam_00000005.dai", "cam_00000008.dai", "cam_00000009.dai"});
    }
    {
        HostRecord fx;
        armTrigger(fx, 0);
        fx.pipeline.start();
        sendRaw(fx, 0, 0);
        idle(fx, 0);
        sendRaw(fx, 1, 1);
        idle(fx, 1);
        sendControl(fx, record_test::startControl(2, -1));
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        sendRawWrote(fx, 2);
        sendRawWrote(fx, 3);
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 2, 2, 3, 0);
        for(int n = 4; n <= 6; ++n) {
            sendRaw(fx, n, n);
            idle(fx, n);
        }
        expectFiles(fx.streamDir(), {"cam_00000002.dai", "cam_00000003.dai"});
        sendControl(fx, record_test::stopControl());
        REQUIRE(fx.log.waitFor("Record ignored stop", kWait));
        CHECK(warnCount(fx) == 0);
        fx.pipeline.stop();
        fx.pipeline.wait();
    }
    {
        HostRecord fx;
        armTrigger(fx, 0);
        fx.pipeline.start();
        sendControl(fx, record_test::startControl(-1, 1000));
        auto started = expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        const auto origin = started->getTimestamp();
        sendAt(fx, 10, origin, 200);
        sendAt(fx, 11, origin, 600);
        sendAt(fx, 12, origin, 900);
        auto stopped = expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 3, 10, 12, 0);
        const auto span = std::chrono::duration_cast<std::chrono::milliseconds>(stopped->getTimestamp() - started->getTimestamp()).count();
        CHECK(span >= 1000);
        CHECK(span <= 1100);
        sendRaw(fx, 13, 13);
        idle(fx, 13);
        expectFiles(fx.streamDir(), {"cam_00000010.dai", "cam_00000011.dai", "cam_00000012.dai"});
        fx.pipeline.stop();
        fx.pipeline.wait();
    }
    {
        HostRecord fx;
        armTrigger(fx, 2);
        fx.pipeline.start();
        for(int n = 0; n <= 4; ++n) {
            sendRaw(fx, n, n);
            idle(fx, n);
        }
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        sendRawWrote(fx, 5);
        sendRawWrote(fx, 6);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 4, 3, 6, 0);
        for(int n = 7; n <= 9; ++n) {
            sendRaw(fx, n, n);
            idle(fx, n);
        }
        sendControl(fx, record_test::startControl(3, -1));
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 1, 0, -1, -1, 0);
        sendRawWrote(fx, 10);
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 1, 3, 8, 10, 0);
        fx.pipeline.stop();
        fx.pipeline.wait();
        expectFiles(
            fx.streamDir(),
            {"cam_00000003.dai", "cam_00000004.dai", "cam_00000005.dai", "cam_00000006.dai", "cam_00000008.dai", "cam_00000009.dai", "cam_00000010.dai"});
    }
    {
        record_test::requireRecordData();
        HostRecord fx;
        armTrigger(fx, 3);
        record_test::setMaxPreTriggerBytes(*fx.node, 40000000);
        fx.pipeline.start();
        sendFrame(fx.frames, makeEncPad(0, 10000000));
        idle(fx, 0);
        sendFrame(fx.frames, makeEncPad(1, 18000000));
        idle(fx, 1);
        sendFrame(fx.frames, makeEncPad(2, 18000000));
        idle(fx, 2);
        sendFrame(fx.frames, makeEncPad(3, 18000000));
        idle(fx, 3);
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 2, 2, 3, 0);
        CHECK(warnCount(fx, "Record pre-trigger buffer full") == 1);
        expectFiles(fx.streamDir(), {"cam_00000002.dai", "cam_00000003.dai"});
        fx.pipeline.stop();
        fx.pipeline.wait();
    }
}

void beginVideo(HostRecord& fx, float fps) {
    record_test::setFormat(*fx.node, record_test::Format::VIDEO);
    record_test::setStreamName(*fx.node, "enc");
    record_test::setFps(*fx.node, fps);
    fx.pipeline.start();
    expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
}

TEST_CASE("video files, legacy layout, and a rejected HEVC profile", "[record][host]") {
    {
        HostRecord fx;
        beginVideo(fx, 30.f);
        sendFrame(fx.frames, makeImg(64, 48, 0));
        wrote(fx, 0);
        sendFrame(fx.frames, makeImg(64, 48, 1));
        wrote(fx, 1);
        stoppedOf(fx, 0, 2, 0, 1, 0);
        expectFiles(fx.recDir(), {"enc.avi", "enc.mcap"});
        CHECK(record_test::countVideoFrames(fx.recDir() / "enc.avi", fx.recDir() / "enc.mcap") == 2);
    }
    {
        HostRecord fx(false);
        legacyFiles(fx);
        fx.pipeline.start();
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        sendRaw(fx, 0, 0);
        sendRaw(fx, 1, 1);
        stoppedOf(fx, 0, 2, 0, 1, 0);
        expectFiles(fx.dir.path, {"v.avi", "v.mcap"});
        CHECK(record_test::countVideoFrames(fx.dir.path / "v.avi", fx.dir.path / "v.mcap") == 2);
    }
    {
        HostRecord fx(false);
        legacyFiles(fx);
        record_test::setWaitForTrigger(*fx.node, true);
        record_test::setFps(*fx.node, 30u);
        fx.control();
        fx.pipeline.start();
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        sendRawWrote(fx, 0);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 1, 0, 0, 0);
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 1, 0, -1, -1, 0);
        sendRawWrote(fx, 1);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 1, 1, 1, 1, 0);
        fx.pipeline.stop();
        fx.pipeline.wait();
        expectFiles(fx.dir.path, {"v.avi", "v.mcap", "v_s1.avi", "v_s1.mcap"});
        CHECK(record_test::countVideoFrames(fx.dir.path / "v.avi", fx.dir.path / "v.mcap") == 1);
        CHECK(record_test::countVideoFrames(fx.dir.path / "v_s1.avi", fx.dir.path / "v_s1.mcap") == 1);
    }
    {
        record_test::requireRecordData();
        HostRecord fx;
        beginVideo(fx, 25.f);
        std::vector<std::shared_ptr<dai::ADatatype>> frames;
        for(int n = 0; n < 20; ++n) frames.push_back(makeEnc(n));
        record_test::sendPaced(fx.frames, frames, 20, &fx.pipeline);
        REQUIRE(fx.log.waitFor("Record wrote frame 19", kWait));
        stoppedOf(fx, 0, 20, 0, 19, 0);
        expectFiles(fx.recDir(), {"enc.mcap", "enc.mp4"});
        CHECK(record_test::countVideoFrames(fx.recDir() / "enc.mp4", fx.recDir() / "enc.mcap") == 20);
        const auto messages = record_test::readMcap(fx.recDir() / "enc.mcap");
        REQUIRE(messages.size() == 20);
        for(int n = 0; n < 20; ++n) {
            CHECK(messages[static_cast<std::size_t>(n)].sequenceNum == n);
            CHECK(messages[static_cast<std::size_t>(n)].tsMs == 100 * n);
        }
        CHECK(record_test::videoDurationS(fx.recDir() / "enc.mp4") == Catch::Approx(0.8).margin(0.04));
    }
    {
        record_test::requireRecordData();
        HostRecord fx;
        record_test::setFormat(*fx.node, record_test::Format::VIDEO);
        record_test::setStreamName(*fx.node, "enc");
        record_test::setFps(*fx.node, 30u);
        record_test::setWaitForTrigger(*fx.node, true);
        record_test::setPreTriggerFrames(*fx.node, 0);
        fx.control();
        fx.pipeline.start();
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        for(int n = 0; n <= 3; ++n) {
            sendFrame(fx.frames, makeEnc(n));
            wrote(fx, n);
        }
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 0, 4, 0, 3, 0);
        sendFrame(fx.frames, makeEnc(4));
        idle(fx, 4);
        sendFrame(fx.frames, makeEnc(5));
        idle(fx, 5);
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 1, 0, -1, -1, 0);
        sendFrame(fx.frames, makeEnc(6));
        wrote(fx, 6);
        sendFrame(fx.frames, makeEnc(7));
        wrote(fx, 7);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 1, 2, 6, 7, 0);
        sendControl(fx, record_test::startControl());
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 2, 0, -1, -1, 0);
        sendControl(fx, record_test::stopControl());
        expectStatus(fx.status, dai::RecordStatus::State::STOPPED, 2, 0, -1, -1, 0);
        fx.pipeline.stop();
        fx.pipeline.wait();
        expectFiles(fx.recDir(), {"enc.mcap", "enc.mp4", "enc_s1.mcap", "enc_s1.mp4"});
        CHECK(record_test::countVideoFrames(fx.recDir() / "enc.mp4", fx.recDir() / "enc.mcap") == 4);
        CHECK(record_test::countVideoFrames(fx.recDir() / "enc_s1.mp4", fx.recDir() / "enc_s1.mcap") == 2);
    }
    {
        record_test::requireRecordData();
        HostRecord fx;
        beginVideo(fx, 30.f);
        sendFrame(fx.frames, makeEnc265(0));
        expectStatus(fx.status, dai::RecordStatus::State::FAILED, 0, 0, -1, -1, 0);
        REQUIRE(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, kWait));
        CHECK(record_test::allFiles(fx.recDir()).empty());
    }
}

TEST_CASE("pipeline stop returns after the files are closed and the final status is set", "[record][host]") {
    HostRecord fx;
    record_test::setFormat(*fx.node, record_test::Format::VIDEO);
    record_test::setFps(*fx.node, 30u);
    const auto fullStatusQueue = fx.node->status.createOutputQueue(1, false);
    std::mutex statesMtx;
    std::vector<dai::RecordStatus::State> sent;
    fx.status->addCallback([&](const std::shared_ptr<dai::ADatatype>& message) {
        const auto status = std::dynamic_pointer_cast<dai::RecordStatus>(message);
        std::lock_guard<std::mutex> lock(statesMtx);
        if(status) sent.push_back(status->state);
    });
    fx.pipeline.start();
    sendRaw(fx, 0, 0);
    const auto isStarted = [&] {
        std::lock_guard<std::mutex> lock(statesMtx);
        return !sent.empty();
    };
    REQUIRE(record_test::waitUntil(isStarted, kWait));
    for(int n = 1; n < 5; ++n) sendRaw(fx, n, n);
    fx.pipeline.stop();

    const auto last = record_test::getStatus(*fx.node);
    REQUIRE(last != nullptr);
    CHECK(last->state == dai::RecordStatus::State::STOPPED);
    CHECK(last->frameCount == 5);
    CHECK(last->firstSequenceNum == 0);
    CHECK(last->lastSequenceNum == 4);
    CHECK(last->skippedFrames == 0);
    CHECK_FALSE(std::filesystem::exists(fx.recDir() / ".dai_closed_cam"));
    CHECK(record_test::countVideoFrames(fx.recDir() / "cam.avi", fx.recDir() / "cam.mcap") == 5);
    {
        std::lock_guard<std::mutex> lock(statesMtx);
        CHECK(sent.front() == dai::RecordStatus::State::STARTED);
        CHECK(sent.size() <= 2);
        if(sent.size() == 2) CHECK(sent.back() == dai::RecordStatus::State::STOPPED);
    }
    fx.pipeline.wait();
}

TEST_CASE("a recording name that is in use is refused and its files are kept", "[record][host]") {
    {
        HostRecord fx;
        std::filesystem::create_directories(fx.streamDir());
        std::ofstream(fx.recDir() / ".dai_closed_cam") << "open";
        const auto kept = fx.streamDir() / "cam_00000000.dai";
        std::ofstream(kept) << "keep";
        REQUIRE_THROWS_WITH(fx.pipeline.start(), ContainsSubstring("Record recording already exists: test"));
        std::ifstream input(kept);
        std::string text;
        input >> text;
        CHECK(text == "keep");
    }
    {
        HostRecord first;
        first.pipeline.start();
        expectStatus(first.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        dai::Pipeline second(false);
        auto other = second.create<dai::node::RecordVideo>();
        record_test::setFormat(*other, record_test::Format::RAW_FRAMES);
        record_test::setRecordingName(*other, "test");
        record_test::setOutputDirectory(*other, first.dir.path);
        record_test::setStreamName(*other, "cam");
        REQUIRE_THROWS_WITH(second.start(), ContainsSubstring("Record recording already exists: test"));
        sendRawWrote(first, 0);
        stoppedOf(first, 0, 1, 0, 0, 0);
        expectFiles(first.streamDir(), {"cam_00000000.dai"});
    }
}

TEST_CASE("VIDEO reports ERROR for a frame type that is not 8 bits", "[record][host]") {
    for(const auto type : {dai::ImgFrame::Type::RAW16, dai::ImgFrame::Type::GRAYF16, dai::ImgFrame::Type::RGB161616}) {
        CAPTURE(static_cast<int>(type));
        HostRecord fx;
        record_test::setFormat(*fx.node, record_test::Format::VIDEO);
        record_test::setFps(*fx.node, 30u);
        fx.pipeline.start();
        auto frame = makeImg(64, 48, 0);
        frame->setType(type);
        const std::size_t channels = type == dai::ImgFrame::Type::RGB161616 ? 3 : 1;
        frame->setData(std::vector<std::uint8_t>(64 * 48 * 2 * channels, 0x40));
        sendFrame(fx.frames, frame);
        REQUIRE(record_test::waitUntil(
            [&] {
                const auto status = record_test::getStatus(*fx.node);
                return status != nullptr && status->state == dai::RecordStatus::State::FAILED;
            },
            kWait));
        CHECK_THAT(record_test::getStatus(*fx.node)->error, ContainsSubstring("cannot be written as video"));
        CHECK(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, kWait));
        fx.pipeline.wait();
    }
}
