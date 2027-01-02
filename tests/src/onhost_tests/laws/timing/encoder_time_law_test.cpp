#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/node/rvc4/VideoEncoderPts.hpp"

using dai::gate::VideoEncoderPts;
using std::chrono::nanoseconds;
using Time = std::chrono::steady_clock::time_point;

namespace {
constexpr int64_t SECOND = 1'000'000'000, HOUR = 3600 * SECOND;
}

TEST_CASE("the encoder time advances by the step of the device clock, or by one frame interval when this step is not usable") {
    const auto seed = GENERATE(range(0u, 200u));
    std::mt19937_64 random(seed);
    const auto below = [&random](int64_t limit) { return static_cast<int64_t>(random() % static_cast<uint64_t>(limit)); };
    const int fixedUntil = seed % 2 == 0 ? 9 : 1;
    const float rates[] = {25, 29.97f, 60};
    const float fps = rates[below(3)];
    VideoEncoderPts pts(fps);
    const auto interval = static_cast<int64_t>(pts.getFrameIntervalNs());
    const int64_t starts[] = {SECOND / 2, 10 * HOUR, -100 * HOUR};
    int64_t device = starts[below(3)], last = 0;
    bool hadStamp = false;
    for(int i = 0; i < 40; ++i) {
        const int64_t special[] = {0, -5'000'000, 1, 999, 1000, 33'333'333, HOUR, HOUR + 1};
        const auto kind = i < fixedUntil ? i - 1 : below(12);
        const int64_t step = i == 0 ? 0 : kind < 8 ? special[kind] : 1 + below(kind < 10 ? SECOND / 10 : HOUR);
        const bool hasStamp = (i > 0 && i < fixedUntil) || below(4) > 0;
        dai::ImgFrame frame;
        frame.setTimestamp(Time(nanoseconds(below(SECOND))));
        if(hasStamp) {
            device += step;
            frame.setTimestampDevice(Time(nanoseconds(device)));
        }
        const bool usable = hadStamp && hasStamp && step >= 1 && step <= HOUR;
        const auto now = static_cast<int64_t>(pts.next(frame));
        CAPTURE(i, step, fps, hadStamp, hasStamp);
        REQUIRE(now - last == (i == 0 ? 0 : usable ? step : interval));
        last = now;
        hadStamp = hasStamp;
    }
}

TEST_CASE("the encoder time increases by at most one hour when the device clock is damaged, and follows the clock again after that") {
    constexpr auto lowest = std::numeric_limits<int64_t>::min(), highest = std::numeric_limits<int64_t>::max();
    VideoEncoderPts pts(30);
    int64_t last = -1, step = 0;
    for(const dai::Timestamp stamp :
        {dai::Timestamp{1000, 0}, {highest, 999'999'999}, {1001, 0}, {lowest, 0}, {highest, highest}, {0, lowest}, {lowest, lowest}, {1002, 0}, {1003, 0}}) {
        dai::ImgFrame frame;
        frame.tsDevice = stamp;
        const auto now = static_cast<int64_t>(pts.next(frame));
        step = now - last;
        CHECK(step > 0);
        CHECK(step <= HOUR);
        last = now;
    }
    CHECK(step == SECOND);
}

TEST_CASE("the frame interval is one over a valid rate, else one over 30") {
    using Limits = std::numeric_limits<float>;
    std::vector<float> rates = {25, 29.97f, 60, Limits::max(), Limits::min(), Limits::denorm_min()};
    for(int i = 0; i <= 100; ++i) rates.push_back(static_cast<float>(std::pow(10, -3 + 0.06 * i)));
    for(const float fps : rates) {
        CAPTURE(fps);
        CHECK(VideoEncoderPts::isValidFrameRate(fps));
        CHECK(VideoEncoderPts(fps).getFrameRate() == static_cast<double>(fps));
        const double exact = std::clamp(1e9 / static_cast<double>(fps), 1.0, static_cast<double>(HOUR));
        CHECK_THAT(static_cast<double>(VideoEncoderPts(fps).getFrameIntervalNs()), Catch::Matchers::WithinAbs(exact, 0.501));
    }
    CHECK(VideoEncoderPts(29.97f).getFrameIntervalNs() == 33'366'701);
    for(const float bad : {0.0f, -0.0f, -25.0f, Limits::quiet_NaN(), Limits::infinity(), -Limits::infinity()}) {
        CAPTURE(bad);
        CHECK_FALSE(VideoEncoderPts::isValidFrameRate(bad));
        CHECK(VideoEncoderPts(bad).getFrameRate() == 30);
        CHECK(VideoEncoderPts(bad).getFrameIntervalNs() == 33'333'333);
    }
}
