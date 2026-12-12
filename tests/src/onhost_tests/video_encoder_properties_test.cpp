#include <catch2/catch_all.hpp>
#include <vector>

#include "depthai/pipeline/node/VideoEncoder.hpp"

namespace {
using Props = dai::VideoEncoderProperties;

// Frozen record used by firmware predating frame modes.
struct LegacyEncoder : Props {};
NOP_EXTERNAL_STRUCTURE(
    LegacyEncoder, bitrate, keyframeFrequency, maxBitrate, numBFrames, numFramesPool, outputFrameSize, profile, quality, lossless, rateCtrlMode, frameRate);
}  // namespace

TEST_CASE("AUTO preserves the eleven-field VideoEncoder record") {
    LegacyEncoder original;
    original.bitrate = 5000000;
    original.keyframeFrequency = 60;
    original.maxBitrate = 6000000;
    original.numBFrames = 2;
    original.numFramesPool = 4;
    original.outputFrameSize = 1000000;
    original.profile = Props::Profile::H265_MAIN;
    original.quality = 67;
    original.lossless = true;
    original.rateCtrlMode = Props::RateControlMode::VBR;
    original.frameRate = 59.5f;

    std::vector<std::uint8_t> expected;
    std::vector<std::uint8_t> actual;
    REQUIRE(dai::utility::serialize<dai::SerializationType::LIBNOP>(original, expected));
    Props current = original;
    current.serialize(actual);
    REQUIRE(actual == expected);

    Props restored;
    restored.frameMode = Props::FrameMode::PAIRED;
    REQUIRE(dai::utility::deserialize(expected, restored));
    REQUIRE(restored.frameMode == Props::FrameMode::AUTO);
    REQUIRE(restored.profile == original.profile);
    REQUIRE(restored.rateCtrlMode == original.rateCtrlMode);
}

TEST_CASE("VideoEncoder frame mode survives pipeline serialization") {
    using Mode = dai::VideoEncoderProperties::FrameMode;
    const auto mode = GENERATE(Mode::AUTO, Mode::SINGLE, Mode::PAIRED);
    auto encoder = dai::node::VideoEncoder::create();
    REQUIRE(encoder->getFrameMode() == Mode::AUTO);
    encoder->setFrameMode(mode);
    encoder->setRateControlMode(Props::RateControlMode::VBR);
    encoder->setDefaultProfilePreset(50, Props::Profile::H264_HIGH);
    REQUIRE(encoder->getFrameMode() == mode);
    std::vector<std::uint8_t> data;
    encoder->getProperties().serialize(data, dai::SerializationType::LIBNOP);
    dai::VideoEncoderProperties props;
    REQUIRE(dai::utility::deserialize(data, props));
    REQUIRE(props.frameMode == mode);
    REQUIRE(props.profile == Props::Profile::H264_HIGH);
    REQUIRE(props.rateCtrlMode == Props::RateControlMode::VBR);
    REQUIRE(props.frameRate == 50);
    REQUIRE(props.keyframeFrequency == 50);
}
