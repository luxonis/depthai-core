#include <catch2/catch_all.hpp>
#include <cstdint>
#include <random>
#include <utility>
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

    using Bytes = std::vector<std::uint8_t>;
    const std::vector<Bytes> malformedAnyCodec = {{}, {0, 0, 1}};  // empty, start code only
    const std::vector<std::pair<Profile, std::vector<Bytes>>> malformed = {
        {Profile::AVC,
         {
             {0, 0, 0, 1, 0x65, 0x00},                                               // truncated IDR slice: exp-Golomb code runs past the end
             {0, 0, 0, 1, 0x65, 0, 0, 0, 0, 1, 0x65, 0xff, 0xff, 0xff, 0xff, 0xff},  // exp-Golomb code longer than 32 bits
         }},
        {Profile::HEVC,
         {
             {0, 0, 0, 1, 0x26},                                                        // truncated NAL header
             {0, 0, 0, 1, 0x42, 0x01},                                                  // SPS cut off after its NAL header
             {0, 0, 1, 0x02, 0x01, 0x60},                                               // non-first slice segment without an SPS
             {0, 0, 1, 0x42, 0x01, 0x00, 0xF7, 0x70, 0xF4, 0, 0, 1, 0x02, 0x01, 0x60},  // SPS with a 2^32 coding block, then a slice
         }},
    };
    for(const auto& [profile, codecMalformed] : malformed) {
        REQUIRE_NOTHROW(frameTypeOf(profile, junk));  // Random bytes may parse as any type
        auto cases = malformedAnyCodec;
        cases.insert(cases.end(), codecMalformed.begin(), codecMalformed.end());
        for(const auto& data : cases) {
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
    // SPS for a 16x16 picture with 64x64 coding tree blocks (one CTB), then a non-first TRAIL_R slice segment, slice_type ue=2 ('011')
    CHECK(frameTypeOf(Profile::HEVC, {0, 0, 0, 1, 0x42, 0x01, 0x01, 0xC2, 0x21, 0x17, 0x79, 0x20, 0, 0, 0, 1, 0x02, 0x01, 0x5C}) == FrameType::I);
}

TEST_CASE("EncodedFrame::getFrameType parses a minimal P slice") {
    // non-IDR NAL (type 1), first_mb_in_slice ue=0 ('1'), slice_type ue=5 ('00110')
    CHECK(frameTypeOf(Profile::AVC, {0, 0, 0, 1, 0x41, 0x9A}) == FrameType::P);
    // TRAIL_R NAL (type 1), first_slice=1, pps_id ue=0 ('1'), slice_type ue=1 ('010')
    CHECK(frameTypeOf(Profile::HEVC, {0, 0, 0, 1, 0x02, 0x01, 0xD0}) == FrameType::P);
}
