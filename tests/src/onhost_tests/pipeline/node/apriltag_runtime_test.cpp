#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <initializer_list>
#include <memory>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "buffer_test_utils.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/AprilTags.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"
#include "depthai/pipeline/node/AprilTag.hpp"
#include "depthai/pipeline/node/Gate.hpp"

namespace {
using Family = dai::AprilTagConfig::Family;
using Type = dai::ImgFrame::Type;
using namespace std::chrono_literals;

std::shared_ptr<dai::ImgFrame> makeFrame(Type type, int sequence, bool blank) {
    // Keep each plane aligned for RVC4 so transport preserves the whole buffer, including padding.
    constexpr unsigned WIDTH = 384;
    constexpr unsigned HEIGHT = 256;
    const unsigned stride = type == Type::GRAY8 ? WIDTH : WIDTH + 128;
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setSourceSize(WIDTH * 2, HEIGHT * 2).setSize(WIDTH, HEIGHT).setType(type).setStride(stride);
    frame->getTransformation().addScale(0.5f, 0.5f);
    frame->setSequenceNum(sequence);
    frame->setTimestamp(std::chrono::steady_clock::time_point(1s + sequence * 1ms));
    frame->setTimestampDevice(std::chrono::steady_clock::time_point(2s + sequence * 1ms));
    frame->setTimestampSystem(std::chrono::system_clock::time_point(3s + sequence * 1ms));
    frame->fb.p1Offset = type == Type::GRAY8 ? 0 : 16;
    std::vector<uint8_t> pixels(frame->fb.p1Offset + HEIGHT * stride, 255);
    if(type == Type::NV12 || type == Type::NV16) {
        frame->fb.p2Offset = frame->fb.p1Offset + HEIGHT * stride;
        frame->fb.p3Offset = frame->fb.p2Offset + (type == Type::NV12 ? HEIGHT / 2 : HEIGHT) * stride;
        pixels.resize(frame->fb.p3Offset, 128);
    }

    // Two canonical apriltag_to_image patterns, black border included. Changing family must select the other tag in the same scene.
    auto draw = [&](std::pair<size_t, size_t> origin, std::initializer_list<std::string_view> rows) {
        auto [left, top] = origin;
        constexpr unsigned CELL = 16;
        for(auto row : rows) {
            for(size_t x = 0; x < row.size(); ++x) {
                if(row[x] == '1') continue;
                for(size_t y = top; y < top + CELL; ++y) {
                    std::fill_n(&pixels[frame->fb.p1Offset + y * stride + left + x * CELL], CELL, 0);
                }
            }
            top += CELL;
        }
    };
    if(!blank) {
        draw({48, 64}, {"000000", "011100", "001110", "001000", "001010", "000000"});                                       // 16h5, ID 7
        draw({192, 48}, {"00000000", "01101000", "01010010", "00000100", "01010100", "00111010", "01110110", "00000000"});  // 36h11, ID 42
    }
    frame->setData(std::move(pixels));
    return frame;
}

void checkMetadata(const dai::Buffer& output, const dai::ImgFrame& input) {
    REQUIRE(output.getSequenceNum() == input.getSequenceNum());
    REQUIRE(output.getTimestamp() == input.getTimestamp());
    REQUIRE(output.getTimestampDevice() == input.getTimestampDevice());
    REQUIRE(output.getTimestampSystem() == input.getTimestampSystem());
}

void checkCorners(const dai::AprilTag& tag, const dai::AprilTag& expected, float tolerance) {
    auto check = [tolerance](dai::Point2f actual, dai::Point2f target) {
        REQUIRE(actual.x == Catch::Approx(target.x).margin(tolerance));
        REQUIRE(actual.y == Catch::Approx(target.y).margin(tolerance));
    };
    check(tag.topLeft, expected.topLeft);
    check(tag.topRight, expected.topRight);
    check(tag.bottomRight, expected.bottomRight);
    check(tag.bottomLeft, expected.bottomLeft);
}

std::shared_ptr<dai::AprilTagConfig> makeConfig(Family family, int sequence) {
    auto config = std::make_shared<dai::AprilTagConfig>();
    config->setFamily(family);
    config->quadDecimate = 2;
    config->quadThresholds.minClusterPixels = 17;
    config->setSequenceNum(sequence);
    return config;
}

void checkResultMetadata(const dai::AprilTags& result, const dai::ImgFrame& frame) {
    checkMetadata(result, frame);
    if(const auto& transformation = result.transformation) {
        REQUIRE(transformation->isEqualTransformation(frame.transformation));
    } else {
        FAIL("Missing input image transformation");
    }
}

void checkPassthrough(const dai::ImgFrame& passed, const dai::ImgFrame& frame, const std::vector<uint8_t>& original) {
    checkMetadata(passed, frame);
    REQUIRE(passed.getType() == frame.getType());
    REQUIRE(passed.getStride() == frame.getStride());
    REQUIRE(std::tie(passed.fb.p1Offset, passed.fb.p2Offset, passed.fb.p3Offset) == std::tie(frame.fb.p1Offset, frame.fb.p2Offset, frame.fb.p3Offset));
    REQUIRE(passed.transformation.isEqualTransformation(frame.transformation));
    REQUIRE(std::equal(original.begin(), original.end(), passed.getData().begin(), passed.getData().end()));
}

dai::AprilTag checkDetection(const dai::AprilTags& result, bool use36h11) {
    REQUIRE(result.aprilTags.size() == 1);
    const auto& tag = result.aprilTags.front();
    const dai::AprilTag expected =
        use36h11 ? dai::AprilTag{42, 0, 0, {192, 48}, {320, 48}, {320, 176}, {192, 176}} : dai::AprilTag{7, 0, 0, {48, 64}, {144, 64}, {144, 160}, {48, 160}};
    REQUIRE(tag.id == expected.id);
    REQUIRE(tag.hamming == 0);
    REQUIRE(tag.decisionMargin > 0);
    checkCorners(tag, expected, 1.0f);
    return tag;
}

std::vector<dai::AprilTag> detect(bool onDevice, bool syncConfig, Type yuvType) {
    CAPTURE(onDevice, syncConfig);
    dai::Pipeline pipeline(onDevice);
    auto detector = pipeline.create<dai::node::AprilTag>();
    detector->initialConfig->setFamily(Family::TAG_16H5);
    detector->setWaitForConfigInput(syncConfig);
    auto config = syncConfig ? detector->inputConfig.createInputQueue() : nullptr;
    auto input = detector->inputImage.createInputQueue();
    auto output = detector->out.createOutputQueue();
    auto passthrough = detector->passthroughInputImage.createOutputQueue();
    pipeline.start();
    REQUIRE(detector->runOnHost() == !onDevice);
    std::vector<dai::AprilTag> tags;
    for(int sequence : {1, 2, 3}) {
        CAPTURE(sequence, yuvType);
        const bool blank = sequence == 3;
        const bool use36h11 = syncConfig && sequence == 1;
        auto frame = makeFrame(sequence == 1 ? Type::GRAY8 : yuvType, sequence, blank);
        const auto data = frame->getData();
        const std::vector<uint8_t> original(data.begin(), data.end());
        input->send(frame);
        if(config) config->send(makeConfig(use36h11 ? Family::TAG_36H11 : Family::TAG_16H5, sequence));
        auto result = buffer_test::take<dai::AprilTags>(output);
        checkResultMetadata(*result, *frame);
        checkPassthrough(*buffer_test::take<dai::ImgFrame>(passthrough), *frame, original);
        if(blank) {
            REQUIRE(result->aprilTags.empty());
            continue;
        }
        tags.push_back(checkDetection(*result, use36h11));
    }
    pipeline.stop();
    pipeline.wait();
    return tags;
}

void compareWithHost(bool syncConfig, Type yuvType) {
    const auto host = detect(false, syncConfig, yuvType);
    const auto device = detect(true, syncConfig, yuvType);
    REQUIRE(device.size() == host.size());
    for(size_t i = 0; i < host.size(); ++i) {
        REQUIRE(device[i].id == host[i].id);
        REQUIRE(device[i].hamming == host[i].hamming);
        REQUIRE(device[i].decisionMargin == Catch::Approx(host[i].decisionMargin).margin(0.01));
        checkCorners(device[i], host[i], 0.1f);
    }
}
}  // namespace

TEST_CASE("AprilTagConfig carries runtime settings over the stream") {
    auto config = makeConfig(Family::TAG_16H5, 8);
    auto bytes = dai::StreamMessageParser::serializeMetadata(config);
    streamPacketDesc_t packet{};
    packet.fd = -1;
    packet.data = bytes.data();
    packet.length = static_cast<uint32_t>(bytes.size());
    auto received = std::dynamic_pointer_cast<dai::AprilTagConfig>(dai::StreamMessageParser::parseMessage(&packet));
    REQUIRE(received != nullptr);
    REQUIRE(received->family == config->family);
    REQUIRE(received->quadDecimate == config->quadDecimate);
    REQUIRE(received->quadThresholds.minClusterPixels == config->quadThresholds.minClusterPixels);
    REQUIRE(received->getSequenceNum() == config->getSequenceNum());
}

TEST_CASE("AprilTag rejects a truncated padded image") {
    dai::Pipeline pipeline(false);
    auto detector = pipeline.create<dai::node::AprilTag>();
    auto input = detector->inputImage.createInputQueue();
    auto output = detector->out.createOutputQueue();
    auto frame = makeFrame(Type::NV12, 1, false);
    frame->data->setSize(frame->fb.p2Offset - 1);
    pipeline.start();
    input->send(frame);
    bool timedOut = false;
    REQUIRE_THROWS_AS(output->get<dai::AprilTags>(5s, timedOut), dai::MessageQueue::QueueException);
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("AprilTag detects the configured family and preserves image metadata on host") {
    detect(false, GENERATE(false, true), GENERATE(Type::NV12, Type::NV16));
}

TEST_CASE("Device AprilTag matches the host on identical images", "[.][device]") {
    compareWithHost(GENERATE(false, true), Type::NV12);
}

TEST_CASE("Device AprilTag accepts NV16 camera output", "[.][nv16]") {
    compareWithHost(false, Type::NV16);
}

TEST_CASE("AprilTagConfig survives a device round trip", "[.][config]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4) {
        // Device CI supplies the firmware under test. The embedded RVC4 package still sends empty config metadata.
        const auto* firmware = std::getenv("DEPTHAI_DEVICE_RVC4_FWP");
        if(firmware == nullptr || *firmware == '\0') SKIP("AprilTagConfig return requires updated RVC4 firmware via DEPTHAI_DEVICE_RVC4_FWP");
    }
    auto gate = pipeline.create<dai::node::Gate>();
    gate->setRunOnHost(false);
    gate->initialConfig->open = true;
    auto input = gate->input.createInputQueue();
    auto output = gate->output.createOutputQueue();
    auto config = makeConfig(Family::TAG_16H5, 8);
    pipeline.start();
    input->send(config);
    auto received = buffer_test::take<dai::AprilTagConfig>(output);
    REQUIRE_FALSE(gate->runOnHost());
    REQUIRE(dai::utility::serialize(*received) == dai::utility::serialize(*config));
    pipeline.stop();
    pipeline.wait();
}
