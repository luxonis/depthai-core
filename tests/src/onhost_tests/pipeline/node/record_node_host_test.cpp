extern "C" const char* __asan_default_options() {
    return "detect_container_overflow=0";
}

#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <regex>

#include "../../../helpers/record_test_support.hpp"

namespace {

using Catch::Matchers::ContainsSubstring;
using record_test::expectStatus;
using record_test::HostRecord;
using record_test::makeEnc;
using record_test::makeEnc265;
using record_test::makeEncPad;
using record_test::makeImg;
using record_test::makeMcap;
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
    // inputControl must exist before start(); createInputQueue throws once the pipeline is built.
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

void expectFiles(const std::filesystem::path& dir, const std::vector<std::string>& names) {
    CHECK(record_test::allFiles(dir) == names);
}

void beginRecord(record_test::HostRecord& fx) {
    record_test::setFps(*fx.node, 30u);
    fx.pipeline.start();
    expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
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

using Catch::Matchers::ContainsSubstring;
using record_test::expectStatus;
using record_test::HostRecord;
using record_test::makeEnc;
using record_test::makeEnc265;
using record_test::makeEncPad;
using record_test::makeImg;
using record_test::makeMcap;
using record_test::sendFrame;

TEST_CASE("data record helpers", "[record][data]") {
    if(!record_test::recordDataAvailable()) SKIP("needs the generated data");
    const auto units = record_test::accessUnits(record_test::recordDataRoot() / "plain_h264_small.h264");
    REQUIRE(units.size() == 20);
    for(const auto& unit : units) {
        REQUIRE(unit.size() >= 5);
        CHECK(unit[0] == 0x00);
        CHECK(unit[1] == 0x00);
        CHECK(unit[2] == 0x00);
        CHECK(unit[3] == 0x01);
        CHECK(unit[4] == 0x67);
    }

    record_test::TempDir dir;
    std::vector<record_test::McapEntry> entries;
    for(int n = 0; n < 20; ++n) entries.push_back(record_test::McapEntry{n, 100 * n, 64, 48});
    const auto mcap = dir.path / "plain_h264_small.mcap";
    makeMcap(mcap, entries);
    CHECK(record_test::countVideoFrames(record_test::recordDataRoot() / "plain_h264_small.mp4", mcap) == 20);

    const auto imgPath = dir.path / "frame.dai";
    auto sent = makeImg(64, 48, 3);
    sent->save(imgPath);
    auto loaded = record_test::loadImg(imgPath);
    CHECK(loaded->getSequenceNum() == 3);
    CHECK(loaded->event == dai::FrameEvent::NONE);
    CHECK(loaded->getWidth() == 64);
    CHECK(loaded->getHeight() == 48);
    CHECK(loaded->cam.exposureTimeUs == 1003);
    CHECK(loaded->cam.sensitivityIso == 100);
    CHECK(loaded->category == 7);
    CHECK(loaded->instanceNum == 1);
    CHECK_FALSE(loaded->getTimestampSystem().has_value());
    CHECK(record_test::timestampMs(loaded->getTimestamp()) == 300);
    CHECK(record_test::timestampMs(loaded->getTimestampDevice()) == 300);

    const auto encPath = dir.path / "enc.dai";
    auto enc = makeEnc(3);
    const auto bits = enc->getData();
    enc->save(encPath);
    auto encLoaded = record_test::loadEnc(encPath);
    CHECK(encLoaded->getSequenceNum() == 3);
    CHECK(encLoaded->getProfile() == dai::EncodedFrame::Profile::AVC);
    CHECK(encLoaded->getWidth() == 64);
    CHECK(encLoaded->getQuality() == 80);
    CHECK(encLoaded->getData().size() == bits.size());

    const auto none = dir.path / "none.mcap";
    const auto def = dir.path / "default.mcap";
    makeMcap(none, {record_test::McapEntry{0, 0, 64, 48}}, dai::RecordConfig::CompressionLevel::NONE);
    makeMcap(def, {record_test::McapEntry{0, 0, 64, 48}}, dai::RecordConfig::CompressionLevel::DEFAULT);
    CHECK(record_test::mcapCompression(none) == "");
    CHECK(record_test::mcapCompression(def) == "lz4");
}

void legacyFiles(HostRecord& fx) {
    record_test::setRecordVideoFile(*fx.node, fx.dir.path / "v.avi");
    record_test::setRecordMetadataFile(*fx.node, fx.dir.path / "v.mcap");
}

void sendAt(HostRecord& fx, int n, const std::chrono::steady_clock::time_point& origin, int offsetMs) {
    std::this_thread::sleep_until(origin + std::chrono::milliseconds(offsetMs));
    sendRawWrote(fx, n);
}

TEST_CASE("trigger, duration, and the pre-trigger buffer", "[record][host]") {
    {  // T2 two triggered segments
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
    {  // T4 a frame limit closes the segment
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
    {  // T7 a duration limit closes the segment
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
    {  // P1 pre-trigger keeps the newest frames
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
    {  // P10 the pre-trigger byte cap drops the oldest encoded frames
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

TEST_CASE("raw frames keep their fields, sequence rules, and stream layout", "[record][host]") {
    {  // R2 loaded raw frames keep the sent fields
        HostRecord fx;
        beginRecord(fx);
        for(int n = 0; n < 5; ++n) sendRawWrote(fx, n);
        stoppedOf(fx, 0, 5, 0, 4, 0);
        for(int n = 0; n < 5; ++n) {
            auto loaded = record_test::loadImg(fx.streamDir() / record_test::frameFileName("cam", n));
            auto sent = makeImg(64, 48, n);
            CHECK(loaded->getSequenceNum() == n);
            CHECK(record_test::timestampMs(loaded->getTimestamp()) == n * 100);
            CHECK(record_test::timestampMs(loaded->getTimestampDevice()) == n * 100);
            CHECK_FALSE(loaded->getTimestampSystem().has_value());
            CHECK(loaded->getType() == dai::ImgFrame::Type::NV12);
            CHECK(loaded->getWidth() == 64);
            CHECK(loaded->getHeight() == 48);
            CHECK(loaded->sourceFb.width == 64);
            CHECK(loaded->cam.exposureTimeUs == 1000 + n);
            CHECK(loaded->cam.sensitivityIso == 100);
            CHECK(loaded->category == 7);
            CHECK(loaded->instanceNum == 1);
            CHECK(loaded->event == dai::FrameEvent::NONE);
            CHECK(loaded->transformation.getSize().first == 64);
            CHECK(loaded->transformation.getSize().second == 48);
            const auto intrinsics = loaded->transformation.getIntrinsicMatrix();
            CHECK(intrinsics[0][0] == 32.f);
            CHECK(std::equal(loaded->getData().begin(), loaded->getData().end(), sent->getData().begin()));
            CHECK(loaded->getData().size() == sent->getData().size());
        }
    }
    {  // R6 a repeated sequence stops the pipeline
        HostRecord fx;
        beginRecord(fx);
        sendRawWrote(fx, 0);
        sendRawWrote(fx, 1);
        sendRaw(fx, 2, 1);
        auto err = expectStatus(fx.status, dai::RecordStatus::State::ERROR, 0, 2, 0, 1, 0);
        CHECK(fx.status->tryGet<dai::RecordStatus>() == nullptr);
        REQUIRE(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, kWait));
        CHECK(record_test::fileCount(fx.streamDir()) == 2);
        CHECK(fx.log.countSubstring("Record sequence went back (1 -> 1)") == 1);
        (void)err;
    }
    {  // R12 sequence going back still writes the files
        HostRecord fx;
        beginRecord(fx);
        sendRaw(fx, 0, 3);
        wrote(fx, 3);
        sendRaw(fx, 1, 1);
        wrote(fx, 1);
        sendRaw(fx, 2, 2);
        wrote(fx, 2);
        stoppedOf(fx, 0, 3, 3, 2, 0);
        expectFiles(fx.streamDir(), {"cam_00000001.dai", "cam_00000002.dai", "cam_00000003.dai"});
        CHECK(warnCount(fx, "Record sequence went back (3 -> 1)") == 1);
        CHECK(fx.log.countSubstring("Record skipped") == 0);
    }
    {  // A20 two streams in one recording
        HostRecord fx;
        auto right = fx.pipeline.create<dai::node::RecordVideo>();
        record_test::watchNode(*right);
        record_test::setFormat(*right, record_test::Format::RAW_FRAMES);
        record_test::setRecordingName(*right, "test");
        record_test::setOutputDirectory(*right, fx.dir.path);
        record_test::setStreamName(*fx.node, "left");
        record_test::setStreamName(*right, "right");
        auto rightIn = right->input.createInputQueue();
        auto rightStatus = right->status.createOutputQueue(16, true);
        beginRecord(fx);
        expectStatus(rightStatus, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        for(int n = 0; n < 2; ++n) {
            sendFrame(fx.frames, makeImg(64, 48, n));
            sendFrame(rightIn, makeImg(64, 48, n));
            REQUIRE(record_test::waitUntil(
                [&] {
                    return record_test::fileCount(fx.recDir() / "left", "left") == n + 1 && record_test::fileCount(fx.recDir() / "right", "right") == n + 1;
                },
                kWait));
        }
        fx.pipeline.stop();
        fx.pipeline.wait();
        auto leftStopped = record_test::getStatus(*fx.node);
        auto rightStopped = record_test::getStatus(*right);
        REQUIRE(leftStopped != nullptr);
        REQUIRE(rightStopped != nullptr);
        REQUIRE(leftStopped->skippedFrames == 0);
        REQUIRE(rightStopped->skippedFrames == 0);
        expectFiles(fx.recDir() / "left", {"left_00000000.dai", "left_00000001.dai"});
        expectFiles(fx.recDir() / "right", {"right_00000000.dai", "right_00000001.dai"});
        int entries = 0;
        for(const auto& entry : std::filesystem::directory_iterator(fx.recDir())) {
            (void)entry;
            ++entries;
        }
        CHECK(entries == 2);
    }
    {  // K1 gaps warn and add to skippedFrames
        HostRecord fx;
        beginRecord(fx);
        for(int seq : {0, 1, 5, 6, 10}) {
            sendRaw(fx, seq, seq);
            wrote(fx, seq);
        }
        stoppedOf(fx, 0, 5, 0, 10, 6);
        CHECK(warnCount(fx, "Record skipped 3 frames (1 -> 5)") == 1);
        CHECK(warnCount(fx, "Record skipped 3 frames (6 -> 10)") == 1);
        CHECK(record_test::fileCount(fx.streamDir()) == 5);
    }
    {  // K5 a 12 megapixel frame warns at 30 fps
        HostRecord fx;
        record_test::setFps(*fx.node, 30.f);
        fx.pipeline.start();
        expectStatus(fx.status, dai::RecordStatus::State::STARTED, 0, 0, -1, -1, 0);
        sendFrame(fx.frames, makeImg(4000, 3000, 0));
        wrote(fx, 0);
        CHECK(warnCount(fx, "Record expected write rate 540 MB/s") == 1);
        fx.pipeline.stop();
        fx.pipeline.wait();
    }
    {  // R3 encoded frames round trip in raw mode
        record_test::requireRecordData();
        HostRecord fx;
        beginRecord(fx);
        sendFrame(fx.frames, makeEnc(0));
        wrote(fx, 0);
        sendFrame(fx.frames, makeEnc(1));
        wrote(fx, 1);
        stoppedOf(fx, 0, 2, 0, 1, 0);
        CHECK(warnCount(fx) == 1);
        for(int n = 0; n < 2; ++n) {
            auto loaded = record_test::loadEnc(fx.streamDir() / record_test::frameFileName("cam", n));
            auto sent = makeEnc(n);
            CHECK(loaded->getProfile() == dai::EncodedFrame::Profile::AVC);
            CHECK(loaded->getSequenceNum() == n);
            CHECK(loaded->getWidth() == 64);
            CHECK(loaded->getHeight() == 48);
            CHECK(loaded->getQuality() == 80);
            CHECK(loaded->getData().size() == sent->getData().size());
            CHECK(std::equal(loaded->getData().begin(), loaded->getData().end(), sent->getData().begin()));
        }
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
    {  // V6 raw frames in video mode become an avi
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
    {  // A24 legacy video and metadata files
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
    {  // A26 legacy trigger writes one file per segment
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
    {  // V1 twenty encoded frames become one mp4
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
    {  // V2 video segments and an empty third segment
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
    {  // V3 hevc is rejected in video mode
        record_test::requireRecordData();
        HostRecord fx;
        beginVideo(fx, 30.f);
        sendFrame(fx.frames, makeEnc265(0));
        expectStatus(fx.status, dai::RecordStatus::State::ERROR, 0, 0, -1, -1, 0);
        REQUIRE(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, kWait));
        CHECK(record_test::allFiles(fx.recDir()).empty());
    }
}

TEST_CASE("H2 a short status queue still delivers the last status", "[record][host]") {
    record_test::TempDir dir;
    record_test::LogCapture log;
    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::RecordVideo>();
    record_test::watchNode(*node);
    record_test::setFormat(*node, record_test::Format::RAW_FRAMES);
    record_test::setRecordingName(*node, "test");
    record_test::setOutputDirectory(*node, dir.path);
    record_test::setStreamName(*node, "cam");
    record_test::setFps(*node, 30u);
    auto frames = node->input.createInputQueue();
    auto status = node->status.createOutputQueue(1, false);
    pipeline.start();
    for(int n = 0; n < 5; ++n) {
        sendFrame(frames, makeImg(64, 48, n));
        REQUIRE(log.waitFor("Record wrote frame " + std::to_string(n), kWait));
    }
    pipeline.stop();
    pipeline.wait();
    std::shared_ptr<dai::RecordStatus> queued;
    try {
        while(auto message = status->tryGet<dai::RecordStatus>()) queued = message;
    } catch(const std::exception&) {
    }
    REQUIRE(queued != nullptr);
    CHECK(queued->state == dai::RecordStatus::State::STOPPED);
    CHECK(queued->frameCount == 5);
    auto last = record_test::getStatus(*node);
    REQUIRE(last != nullptr);
    CHECK(last->state == dai::RecordStatus::State::STOPPED);
    CHECK(last->frameCount == 5);
    CHECK(last->firstSequenceNum == 0);
    CHECK(last->lastSequenceNum == 4);
    CHECK(last->skippedFrames == 0);

    HostRecord blocking;
    beginRecord(blocking);
    for(int n = 0; n < 5; ++n) sendRawWrote(blocking, n);
    auto started = record_test::getStatus(*blocking.node);
    REQUIRE(started != nullptr);
    CHECK(started->state == dai::RecordStatus::State::STARTED);
    stoppedOf(blocking, 0, 5, 0, 4, 0);
}

TEST_CASE("pipeline stop returns after the files are closed and the final status is sent", "[record][host]") {
    HostRecord fx;
    record_test::setFormat(*fx.node, record_test::Format::VIDEO);
    record_test::setFps(*fx.node, 30u);
    std::mutex statesMtx;
    std::vector<dai::RecordStatus::State> sent;
    fx.status->addCallback([&](const std::shared_ptr<dai::ADatatype>& message) {
        const auto status = std::dynamic_pointer_cast<dai::RecordStatus>(message);
        std::lock_guard<std::mutex> lock(statesMtx);
        if(status) sent.push_back(status->state);
    });
    fx.pipeline.start();
    // No wait for the writes: stop() must still write what the input queue already accepted
    for(int n = 0; n < 5; ++n) sendRaw(fx, n, n);
    fx.pipeline.stop();

    const auto last = record_test::getStatus(*fx.node);
    REQUIRE(last != nullptr);
    CHECK(last->state == dai::RecordStatus::State::STOPPED);
    CHECK(last->frameCount == 5);
    CHECK(last->firstSequenceNum == 0);
    CHECK(last->lastSequenceNum == 4);
    CHECK_FALSE(std::filesystem::exists(fx.recDir() / ".dai_closed_cam"));
    CHECK(record_test::countVideoFrames(fx.recDir() / "cam.avi", fx.recDir() / "cam.mcap") == 5);
    {
        std::lock_guard<std::mutex> lock(statesMtx);
        CHECK(sent == std::vector<dai::RecordStatus::State>{dai::RecordStatus::State::STARTED, dai::RecordStatus::State::STOPPED});
    }
    fx.pipeline.wait();
}

TEST_CASE("a recording name that is in use is refused and its files are kept", "[record][host]") {
    {  // Interrupted: a killed recorder leaves the marker "open"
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
    {  // Running: a second pipeline uses the same folder and name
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
                return status != nullptr && status->state == dai::RecordStatus::State::ERROR;
            },
            kWait));
        CHECK_THAT(record_test::getStatus(*fx.node)->error, ContainsSubstring("cannot be written as video"));
        CHECK(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, kWait));
        fx.pipeline.wait();
    }
}
