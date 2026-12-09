#include <catch2/catch_all.hpp>
#include <string>
#include <vector>

#include "camera/CameraStreamLimits.hpp"

using dai::CameraStreamRequest;
using dai::checkWideStreams;
TEST_CASE("A full width processed stream alone is accepted") {
    CHECK_FALSE(checkWideStreams("CAM_A", {{8000, 6000, false}}).has_value());
}

TEST_CASE("Streams of at most 5760 pixels in width are accepted, also in the 8000x6000 sensor mode") {
    CHECK_FALSE(checkWideStreams("CAM_A", {{4000, 3000, false}, {800, 600, false}}).has_value());
    CHECK_FALSE(checkWideStreams("CAM_A", {{4000, 3000, true}}).has_value());
    CHECK_FALSE(checkWideStreams("CAM_A", std::vector<CameraStreamRequest>{}).has_value());
}

TEST_CASE("The limit is the widest stream of one front end") {
    constexpr auto limit = dai::kMaxSingleIfeWidth;
    CHECK_FALSE(checkWideStreams("CAM_A", {{limit, 4320, false}, {800, 600, false}}).has_value());
    CHECK(checkWideStreams("CAM_A", {{limit + 2, 4320, false}, {800, 600, false}}).has_value());
    CHECK_FALSE(checkWideStreams("CAM_A", {{limit, 4320, true}}).has_value());
    CHECK(checkWideStreams("CAM_A", {{limit + 2, 4320, true}}).has_value());
}

TEST_CASE("A full width processed stream next to another processed stream is rejected") {
    const auto error = checkWideStreams("CAM_A", {{8000, 6000, false}, {800, 600, false}});
    REQUIRE(error.has_value());
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("Camera CAM_A"));
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("8000x6000 output must be the only output"));
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("2 streams (8000x6000, 800x600)"));
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("ImageManip"));
}

TEST_CASE("A full width raw stream is rejected, alone or next to a processed stream") {
    for(const auto& streams : std::vector<std::vector<CameraStreamRequest>>{
            {{8000, 6000, true}}, {{8000, 6000, true}, {4000, 3000, false}}, {{8000, 6000, false}, {8000, 6000, true}}}) {
        const auto error = checkWideStreams("CAM_A", streams);
        REQUIRE(error.has_value());
        CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("cannot give the raw output of the 8000x6000 sensor mode"));
    }
}
