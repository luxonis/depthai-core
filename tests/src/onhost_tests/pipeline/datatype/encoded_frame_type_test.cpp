#include <catch2/catch_all.hpp>
#include <cstdint>
#include <random>
#include <vector>

#include "depthai/pipeline/datatype/EncodedFrame.hpp"

using Profile = dai::EncodedFrame::Profile;
using FrameType = dai::EncodedFrame::FrameType;

static FrameType frameTypeOf(Profile profile, const std::vector<std::uint8_t>& data) {
    dai::EncodedFrame frame;
    frame.setProfile(profile);
    frame.setFrameType(FrameType::Unknown);
    frame.setData(data);
    return frame.getFrameType();
}

TEST_CASE("EncodedFrame::getFrameType returns Unknown on malformed bitstreams") {
    std::mt19937 rng(42);
    std::vector<std::uint8_t> junk(256);
    for(auto& b : junk) b = static_cast<std::uint8_t>(rng());

    const std::vector<std::vector<std::uint8_t>> malformed = {
        {},                                                                     // empty
        {0, 0, 1},                                                              // start code only
        {0, 0, 0, 1, 0x65, 0x00},                                               // truncated IDR slice: exp-Golomb code runs past the end
        {0, 0, 0, 1, 0x26},                                                     // truncated HEVC NAL header
        {0, 0, 0, 1, 0x65, 0, 0, 0, 0, 1, 0x65, 0xff, 0xff, 0xff, 0xff, 0xff},  // exp-Golomb code longer than 32 bits
    };
    for(auto profile : {Profile::AVC, Profile::HEVC}) {
        REQUIRE_NOTHROW(frameTypeOf(profile, junk));  // Random bytes may parse as any type
        for(const auto& data : malformed) {
            FrameType type = FrameType::I;
            REQUIRE_NOTHROW(type = frameTypeOf(profile, data));
            CHECK(type == FrameType::Unknown);
        }
    }
}

TEST_CASE("EncodedFrame::getFrameType parses a minimal I slice") {
    // IDR NAL (type 5), first_mb_in_slice ue=0 ('1'), slice_type ue=7 ('0001000')
    CHECK(frameTypeOf(Profile::AVC, {0, 0, 0, 1, 0x65, 0x88, 0x80}) == FrameType::I);
    // IDR_W_RADL NAL (type 19), first_slice=1, no_output_of_prior_pics=0, pps_id ue=0 ('1'), slice_type ue=2 ('011')
    CHECK(frameTypeOf(Profile::HEVC, {0, 0, 0, 1, 0x26, 0x01, 0xAC, 0x80}) == FrameType::I);
}
