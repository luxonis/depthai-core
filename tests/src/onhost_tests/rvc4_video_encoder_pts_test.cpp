#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/node/rvc4/VideoEncoderPts.hpp"

using dai::gate::VideoEncoderPts;
using std::chrono::milliseconds;

namespace {

using TimePoint = std::chrono::steady_clock::time_point;

// Timestamps of one frame, in milliseconds; std::nullopt leaves the timestamp at its default (not set)
struct FrameTimestamps {
    std::optional<int64_t> hostMs;
    std::optional<int64_t> deviceMs;
};

TimePoint at(int64_t ms) {
    return TimePoint(milliseconds(ms));
}

std::vector<uint64_t> ptsOf(const std::vector<FrameTimestamps>& frames, float frameRate = 25.0f) {
    VideoEncoderPts pts(frameRate);
    std::vector<uint64_t> result;
    for(const auto& timestamps : frames) {
        dai::ImgFrame frame;
        if(timestamps.hostMs) {
            frame.setTimestamp(at(*timestamps.hostMs));
        }
        if(timestamps.deviceMs) {
            frame.setTimestampDevice(at(*timestamps.deviceMs));
        }
        result.push_back(pts.next(frame));
    }
    return result;
}

constexpr uint64_t MS = 1000000;  // nanoseconds

}  // namespace

TEST_CASE("PTS follows the device timestamps when they are set") {
    // The host timestamps have another spacing: the device timestamps must win
    const auto pts = ptsOf({{5000, 1000}, {5010, 1033}, {5020, 1066}, {5030, 1200}});
    CHECK(pts == std::vector<uint64_t>{0, 33 * MS, 66 * MS, 200 * MS});
}

TEST_CASE("PTS advances by one frame interval when the device timestamps are not set, whatever the host timestamps") {
    // A host timestamp can be the time when the host made the frame, not its presentation time
    const auto pts = ptsOf({{5000, std::nullopt}, {5010, std::nullopt}, {5020, std::nullopt}, {5200, std::nullopt}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS, 120 * MS});
}

TEST_CASE("PTS advances by one frame interval when no timestamp is set") {
    // A default ImgFrame has the host timestamp of its creation: frames made in a loop are microseconds apart
    const auto pts = ptsOf({{}, {}, {}, {}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS, 120 * MS});
}

TEST_CASE("PTS advances by one frame interval when the timestamps repeat") {
    const auto pts = ptsOf({{1000, 1000}, {1000, 1000}, {1000, 1000}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS});
}

TEST_CASE("PTS keeps increasing when the timestamps go back") {
    // A jump back takes one frame interval; after it the PTS follows the timestamps again
    const auto pts = ptsOf({{1000, 1000}, {1040, 1040}, {1080, 1080}, {500, 500}, {520, 520}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS, 120 * MS, 140 * MS});
}

TEST_CASE("PTS advances by one frame interval when the device timestamps do not advance, whatever the host timestamps") {
    const auto pts = ptsOf({{2000, 1000}, {2050, 1000}, {2100, 900}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS});
}

TEST_CASE("PTS handles device timestamps that are set on some frames only") {
    // Frame 1 has no device timestamp: one frame interval. Frame 2 has no previous device timestamp to compare with:
    // one frame interval. Frame 3 has a device timestamp after the one of frame 2: the device time.
    const auto pts = ptsOf({{5000, 1000}, {5010, std::nullopt}, {5020, 1100}, {5030, 1130}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS, 110 * MS});
}

TEST_CASE("PTS is strictly increasing for any timestamps") {
    const std::vector<FrameTimestamps> frames = {
        {}, {1000, std::nullopt}, {1000, 1000}, {900, 2000}, {std::nullopt, 1500}, {-50, -50}, {-40, -40}, {}, {0, 0}, {10, 10}};
    const auto pts = ptsOf(frames, 30.0f);
    REQUIRE(pts.size() == frames.size());
    CHECK(pts.front() == 0);
    for(size_t i = 1; i < pts.size(); ++i) {
        CAPTURE(i);
        CHECK(pts[i] > pts[i - 1]);
    }
}

TEST_CASE("PTS follows the device timestamps across a second boundary") {
    const auto pts = ptsOf({{std::nullopt, 1960}, {std::nullopt, 1993}, {std::nullopt, 2026}});
    CHECK(pts == std::vector<uint64_t>{0, 33 * MS, 66 * MS});
}

TEST_CASE("PTS keeps a gap of up to one hour between device timestamps") {
    const auto pts = ptsOf({{std::nullopt, 1000}, {std::nullopt, 1000 + 600000}, {std::nullopt, 1000 + 600000 + 3600000}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 600000 * MS, (600000 + 3600000) * MS});
}

TEST_CASE("PTS advances by one frame interval when the device timestamps jump by more than one hour") {
    const auto pts = ptsOf({{std::nullopt, 1000}, {std::nullopt, 1000 + 3600001}, {std::nullopt, 1000 + 3600001 + 40}}, 25.0f);
    CHECK(pts == std::vector<uint64_t>{0, 40 * MS, 80 * MS});
}

TEST_CASE("PTS is strictly increasing and steps at most one hour for extreme device timestamp fields") {
    constexpr int64_t MAX_FIELD = std::numeric_limits<int64_t>::max();
    constexpr int64_t MIN_FIELD = std::numeric_limits<int64_t>::min();
    const std::vector<dai::Timestamp> deviceTimestamps = {
        {1000, 0}, {MAX_FIELD, 999999999}, {1001, 0}, {MIN_FIELD, 0}, {MAX_FIELD, MAX_FIELD}, {0, MIN_FIELD}, {MIN_FIELD, MIN_FIELD}, {1002, 0}, {1003, 0}};
    VideoEncoderPts pts(30.0f);
    std::vector<uint64_t> result;
    for(const auto& timestamp : deviceTimestamps) {
        dai::ImgFrame frame;
        frame.tsDevice = timestamp;
        result.push_back(pts.next(frame));
    }
    CHECK(result.front() == 0);
    for(size_t i = 1; i < result.size(); ++i) {
        CAPTURE(i, result[i - 1], result[i]);
        CHECK(result[i] > result[i - 1]);
        CHECK(result[i] - result[i - 1] <= 3600ULL * 1000 * MS);
    }
    CHECK(result.back() - result[result.size() - 2] == 1000 * MS);
}

TEST_CASE("Frame interval comes from the frame rate") {
    CHECK(VideoEncoderPts(25.0f).getFrameIntervalNs() == 40 * MS);
    CHECK(VideoEncoderPts(60.0f).getFrameIntervalNs() == 16666667);
    CHECK(VideoEncoderPts(29.97f).getFrameIntervalNs() == 33366701);  // 1e9 / 29.9699993f
}

TEST_CASE("Frame interval is the one of 30 FPS when the frame rate is not a positive number") {
    const uint64_t interval30Fps = 33333333;
    CHECK(VideoEncoderPts(0.0f).getFrameIntervalNs() == interval30Fps);
    CHECK(VideoEncoderPts(-25.0f).getFrameIntervalNs() == interval30Fps);
    CHECK(VideoEncoderPts(std::numeric_limits<float>::quiet_NaN()).getFrameIntervalNs() == interval30Fps);
    CHECK(VideoEncoderPts(std::numeric_limits<float>::infinity()).getFrameIntervalNs() == interval30Fps);
}

TEST_CASE("Used frame rate is the requested one when it is a positive number, else 30 FPS") {
    CHECK(VideoEncoderPts::isValidFrameRate(25.0f));
    CHECK(VideoEncoderPts(25.0f).getFrameRate() == 25.0);
    CHECK(VideoEncoderPts(29.97f).getFrameRate() == static_cast<double>(29.97f));
    for(const float invalid : {0.0f, -25.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
        CAPTURE(invalid);
        CHECK_FALSE(VideoEncoderPts::isValidFrameRate(invalid));
        CHECK(VideoEncoderPts(invalid).getFrameRate() == 30.0);
    }
}

TEST_CASE("Frame interval stays at least 1 ns and at most one hour for extreme frame rates") {
    CHECK(VideoEncoderPts(std::numeric_limits<float>::max()).getFrameIntervalNs() == 1);
    CHECK(VideoEncoderPts(std::numeric_limits<float>::min()).getFrameIntervalNs() == 3600ULL * 1000 * MS);
}
