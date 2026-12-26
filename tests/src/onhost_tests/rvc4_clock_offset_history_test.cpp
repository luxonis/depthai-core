#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>

#include "utilities/ClockOffsetHistory.hpp"

using namespace std::chrono_literals;
using std::chrono::nanoseconds;

namespace {

struct SlewingClock {
    double slewRate;
    nanoseconds slewStart;
    nanoseconds now{0};

    nanoseconds offsetAt(nanoseconds reference) const {
        if(reference <= slewStart) return 0ns;
        return nanoseconds(std::llround(slewRate * static_cast<double>((reference - slewStart).count())));
    }

    ClockOffsetSample measure() const {
        return {now, offsetAt(now)};
    }
};

nanoseconds distance(nanoseconds a, nanoseconds b) {
    return a > b ? a - b : b - a;
}

}  // namespace

TEST_CASE("Frames of one FSYNC pulse get one device time while the clock slews") {
    const double slewRate = GENERATE(0.0, 330e-6, 1500e-6, 0.083, -0.083);
    const nanoseconds rightCallbackDelay = GENERATE(0us, 200us, 20ms);
    CAPTURE(slewRate, rightCallbackDelay.count());

    const auto start = 100s;
    const auto framePeriod = 54054us;
    const auto frameLatency = 15ms;
    SlewingClock clock{slewRate, start + 1s};
    ClockOffsetHistory history([&clock]() { return clock.measure(); });

    for(int i = 0; i < 100; ++i) {
        CAPTURE(i);
        const nanoseconds left = start + i * framePeriod;
        const nanoseconds right = left + 1us;

        clock.now = left + frameLatency;
        const auto leftOffset = history.offsetAt(left);
        clock.now += rightCallbackDelay;
        const auto rightOffset = history.offsetAt(right);

        REQUIRE(distance(leftOffset, rightOffset) <= 100ns);
        const bool slewStartedSinceLastFrame = distance(left, clock.slewStart) <= framePeriod;
        if(i > 0 && !slewStartedSinceLastFrame) REQUIRE(distance(leftOffset, clock.offsetAt(left)) <= 100ns);
    }
}

TEST_CASE("A frame keeps its device time when newer frames were converted after it") {
    SlewingClock clock{0.083, 0s};
    ClockOffsetHistory history([&clock]() { return clock.measure(); });

    clock.now = 10s;
    history.offsetAt(clock.now - 15ms);
    const nanoseconds frame = 10s + 20ms;
    clock.now = frame + 15ms;
    const auto first = history.offsetAt(frame);
    for(int i = 1; i <= 100; ++i) {
        clock.now += 5ms;
        history.offsetAt(clock.now - 1ms);
        REQUIRE(history.offsetAt(frame) == first);
    }
}

TEST_CASE("A clock that is set is not interpolated") {
    nanoseconds now = 10s;
    nanoseconds offset = 0ns;
    ClockOffsetHistory history([&]() { return ClockOffsetSample{now, offset}; });

    REQUIRE(history.offsetAt(now) == 0ns);
    now += 33ms;
    offset = 1h;
    REQUIRE(history.offsetAt(now - 15ms) == offset);
    now += 33ms;
    REQUIRE(history.offsetAt(now - 15ms) == offset);
}
