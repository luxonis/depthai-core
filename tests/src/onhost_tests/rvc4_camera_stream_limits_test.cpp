#include <catch2/catch_all.hpp>
#include <string>
#include <vector>

#include "camera/CameraStreamLimits.hpp"

using dai::CameraStreamRequest;
using dai::checkWideStreams;

TEST_CASE("A full width processed stream alone is accepted") {
    CHECK_FALSE(checkWideStreams("CAM_A", {{8000, 6000, false, 8000, 6000}}).has_value());
}

TEST_CASE("Processed streams of at most 5760 pixels in width are accepted in the 8000x6000 sensor mode") {
    CHECK_FALSE(checkWideStreams("CAM_A", {{4000, 3000, false, 4000, 3000}, {800, 600, false, 768, 576}}).has_value());
    CHECK_FALSE(checkWideStreams("CAM_A", {{4608, 3456, false, 4608, 3456}, {800, 600, false, 768, 576}}).has_value());
}

TEST_CASE("A raw stream of at most 5760 pixels in width is accepted") {
    CHECK_FALSE(checkWideStreams("CAM_A", {{4000, 3000, true}}).has_value());
}

TEST_CASE("No streams are accepted") {
    CHECK_FALSE(checkWideStreams("CAM_A", std::vector<CameraStreamRequest>{}).has_value());
}

TEST_CASE("A processed stream wider than one front end next to another stream is rejected") {
    constexpr auto limit = dai::kMaxSingleIfeWidth;
    CHECK(checkWideStreams("CAM_A", {{limit + 2, 4320, false, limit + 2, 4320}, {800, 600, false, 768, 576}}).has_value());
}

TEST_CASE("The error names the requested outputs and the stream that they use") {
    const auto error = checkWideStreams("CAM_A", {{8000, 6000, false, 8000, 6000}, {800, 600, false, 768, 576}});
    REQUIRE(error.has_value());
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("Camera CAM_A"));
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("an output that uses the 8000x6000 stream must be the only output"));
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("2 outputs (8000x6000, 768x576 (made from the 800x600 stream))"));
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("ImageManip"));
}

TEST_CASE("A requested size that needs the full width stream is named in the error") {
    const auto error = checkWideStreams("CAM_A", {{8000, 6000, false, 5000, 3750}, {800, 600, false, 768, 576}});
    REQUIRE(error.has_value());
    CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("5000x3750 (made from the 8000x6000 stream)"));
}

TEST_CASE("A full width raw stream is rejected, alone or next to a processed stream") {
    for(const auto& streams : std::vector<std::vector<CameraStreamRequest>>{
            {{8000, 6000, true}}, {{8000, 6000, true}, {4000, 3000, false, 4000, 3000}}, {{8000, 6000, false, 8000, 6000}, {8000, 6000, true}}}) {
        const auto error = checkWideStreams("CAM_A", streams);
        REQUIRE(error.has_value());
        CHECK_THAT(*error, Catch::Matchers::ContainsSubstring("cannot give the raw output of the 8000x6000 sensor mode"));
    }
}
