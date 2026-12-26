#include "ClockOffset.hpp"

#include <chrono>
#include <ctime>

#include "ClockOffsetHistory.hpp"
#include "Timesync.hpp"
#include "utilities/OSUtils.hpp"

namespace {

constexpr uint64_t CAM_IFE_CSID_QTIMER_MUL_FACTOR = 10000;
constexpr uint64_t CAM_IFE_CSID_QTIMER_DIV_FACTOR = 192;

constexpr int MEASURE_ATTEMPTS = 5;

std::chrono::nanoseconds readMonotonicRaw() {
    timespec tsRaw{};
    clock_gettime(CLOCK_MONOTONIC_RAW, &tsRaw);
    return std::chrono::seconds(tsRaw.tv_sec) + std::chrono::nanoseconds(tsRaw.tv_nsec);
}

std::chrono::nanoseconds readQTimer() {
    return std::chrono::nanoseconds(qtimerTicksToNs(qtimerGetTicks()));
}

template <typename Clock, std::chrono::nanoseconds (*readReference)()>
ClockOffsetSample measureOffset() {
    using namespace std::chrono;
    ClockOffsetSample sample{};
    nanoseconds shortestRead = nanoseconds::max();
    for(int i = 0; i < MEASURE_ATTEMPTS; ++i) {
        const auto before = readReference();
        const auto clockNow = Clock::now().time_since_epoch();
        const auto after = readReference();
        if(after - before < shortestRead) {
            shortestRead = after - before;
            sample.reference = before + (after - before) / 2;
            sample.offset = duration_cast<nanoseconds>(clockNow) - sample.reference;
        }
    }
    return sample;
}

template <typename Clock, std::chrono::nanoseconds (*readReference)()>
typename Clock::time_point toClock(std::chrono::nanoseconds reference) {
    static ClockOffsetHistory offsets(measureOffset<Clock, readReference>);
    return typename Clock::time_point(std::chrono::duration_cast<typename Clock::duration>(reference + offsets.offsetAt(reference)));
}

}  // namespace

uint64_t qtimerTicksToNs(uint64_t ticks) {
    return (ticks * CAM_IFE_CSID_QTIMER_MUL_FACTOR / CAM_IFE_CSID_QTIMER_DIV_FACTOR);
}

uint64_t qtimerGetTicks() {
    unsigned long long val = 0;
    asm volatile("mrs %0, cntvct_el0" : "=r"(val));
    return val;
}

std::chrono::steady_clock::time_point qtimerToSteady(std::chrono::nanoseconds qtimer) {
    return toClock<std::chrono::steady_clock, readQTimer>(qtimer);
}

std::chrono::system_clock::time_point qtimerToSystem(std::chrono::nanoseconds qtimer) {
    return toClock<std::chrono::system_clock, readQTimer>(qtimer);
}

std::chrono::steady_clock::time_point steadyToHost(std::chrono::steady_clock::time_point device) {
    using namespace std::chrono;
    const auto offset = Timesync::getDefaultSynchronizedOffset();
    return device + duration_cast<steady_clock::duration>(seconds(offset.tv_sec) + nanoseconds(offset.tv_nsec));
}

FrameTimestamps frameTimestamps(std::chrono::nanoseconds sensorTime) {
    using namespace std::chrono;
    static const bool qtimer = dai::gate::getOSVersion() >= dai::Version(1, 21, 0);
    FrameTimestamps t;
    if(qtimer) {
        t.device = qtimerToSteady(sensorTime);
        t.system = qtimerToSystem(sensorTime);
    } else {
        t.device = toClock<steady_clock, readMonotonicRaw>(sensorTime);
    }
    t.host = steadyToHost(t.device);
    return t;
}
