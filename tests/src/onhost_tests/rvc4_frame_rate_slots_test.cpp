#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <random>
#include <set>

#include "utilities/FrameRateSlots.hpp"

using dai::gate::FrameRateSlots;

namespace {

std::chrono::nanoseconds frameTime(double start, int frame, double fps) {
    return std::chrono::nanoseconds(std::llround((start + frame / fps) * 1e9));
}

}  // namespace

TEST_CASE("Two synced cameras keep the frames of the same moment", "[FrameRateSlots]") {
    std::mt19937 random(1);
    std::uniform_int_distribution<int> jitterNs(-50'000, 50'000);
    for(int round = 0; round < 500; ++round) {
        const double start = random() % 100'000;
        const int firstLeft = random() % 5, firstRight = random() % 5;
        const int lostLeft = 100 + random() % 100, lostRight = 300 + random() % 100;
        FrameRateSlots left(60, 30), right(60, 30);
        std::set<int> keptLeft, keptRight;
        for(int frame = 0; frame < 600; ++frame) {
            const auto time = frameTime(start, frame, 60);
            if(frame >= firstLeft && frame != lostLeft && left.keep(time + std::chrono::nanoseconds(jitterNs(random)))) keptLeft.insert(frame);
            if(frame >= firstRight && frame != lostRight && right.keep(time + std::chrono::nanoseconds(jitterNs(random)))) keptRight.insert(frame);
        }
        int alone = 0;
        for(int frame = 0; frame < 600; ++frame) alone += keptLeft.count(frame) != keptRight.count(frame);
        INFO("round " << round << ": first frames " << firstLeft << " and " << firstRight << ", lost frames " << lostLeft << " and " << lostRight);
        REQUIRE(keptLeft.size() >= 297);
        REQUIRE(alone <= 7);  // At most 3 until both have started, and 2 per lost frame
    }
}

TEST_CASE("The kept frames have the requested rate", "[FrameRateSlots]") {
    struct Rates {
        double nominal, real, output, expected;
    };
    const Rates cases[] = {
        {60, 60, 30, 30}, {30, 30, 20, 20}, {60, 60, 25, 25}, {120, 120, 1, 1}, {30, 30, 29.5, 29.5}, {60, 59.94, 30, 30}, {60, 40, 30, 30}, {60, 20, 30, 20}};
    for(const auto& rates : cases) {
        FrameRateSlots slots(rates.nominal, rates.output);
        const int frames = static_cast<int>(100 * rates.real);
        int kept = 0;
        for(int frame = 0; frame < frames; ++frame) kept += slots.keep(frameTime(1234.5678, frame, rates.real));
        INFO(rates.nominal << " FPS (real " << rates.real << ") to " << rates.output << " FPS");
        REQUIRE(std::abs(kept - 100 * rates.expected) <= 1);
    }
}

TEST_CASE("Frames without own timestamps are counted", "[FrameRateSlots]") {
    FrameRateSlots slots(60, 30);
    int kept = 0;
    for(int frame = 0; frame < 600; ++frame) kept += slots.keep(std::chrono::nanoseconds(0));
    REQUIRE(kept == 300);
}
