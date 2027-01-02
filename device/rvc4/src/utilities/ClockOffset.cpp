#include "ClockOffset.hpp"

#include <chrono>
#include <ctime>
#include <limits>

#include "ClockOffsetHistory.hpp"
#include "Timesync.hpp"
#include "utilities/OSUtils.hpp"

namespace {

constexpr uint64_t CAM_IFE_CSID_QTIMER_MUL_FACTOR = 10000;
constexpr uint64_t CAM_IFE_CSID_QTIMER_DIV_FACTOR = 192;
constexpr int MEASURE_ATTEMPTS = 5;

ClockOffsetSample measureClockMinusQtimer(clockid_t clock) {
    using namespace std::chrono;
    ClockOffsetSample sample{};
    int64_t shortestRead = std::numeric_limits<int64_t>::max();
    for(int i = 0; i < MEASURE_ATTEMPTS; ++i) {
        timespec now{};
        const int64_t before = qtimerNowNs();
        clock_gettime(clock, &now);
        const int64_t after = qtimerNowNs();
        if(after - before < shortestRead) {
            shortestRead = after - before;
            sample.reference = nanoseconds(before + shortestRead / 2);
            sample.offset = seconds(now.tv_sec) + nanoseconds(now.tv_nsec) - sample.reference;
        }
    }
    return sample;
}

std::chrono::nanoseconds deviceMinusQtimer() {
    static const auto offset = measureClockMinusQtimer(CLOCK_MONOTONIC_RAW).offset;
    return offset;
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

int64_t qtimerNowNs() {
    return static_cast<int64_t>(qtimerTicksToNs(qtimerGetTicks()));
}

std::chrono::steady_clock::time_point qtimerToDevice(std::chrono::nanoseconds qtimer) {
    using namespace std::chrono;
    return steady_clock::time_point(duration_cast<steady_clock::duration>(qtimer + deviceMinusQtimer()));
}

std::chrono::system_clock::time_point qtimerToSystem(std::chrono::nanoseconds qtimer) {
    using namespace std::chrono;
    static ClockOffsetHistory systemMinusQtimer([] { return measureClockMinusQtimer(CLOCK_REALTIME); });
    return system_clock::time_point(duration_cast<system_clock::duration>(qtimer + systemMinusQtimer.offsetAt(qtimer)));
}

std::chrono::steady_clock::time_point deviceToHost(std::chrono::steady_clock::time_point device) {
    using namespace std::chrono;
    const nanoseconds qtimer = device.time_since_epoch() - deviceMinusQtimer();
    int64_t hostNs = 0;
    if(Timesync::qtimerToHost(qtimer.count(), hostNs)) return steady_clock::time_point(duration_cast<steady_clock::duration>(nanoseconds(hostNs)));
    static ClockOffsetHistory steadyMinusQtimer([] { return measureClockMinusQtimer(CLOCK_MONOTONIC); });
    const auto hostMinusSteady = Timesync::getDefaultSynchronizedOffset();
    const nanoseconds steady = qtimer + steadyMinusQtimer.offsetAt(qtimer);
    return steady_clock::time_point(duration_cast<steady_clock::duration>(steady + seconds(hostMinusSteady.tv_sec) + nanoseconds(hostMinusSteady.tv_nsec)));
}

FrameTimestamps frameTimestamps(std::chrono::nanoseconds sensorTime) {
    using namespace std::chrono;
    static const bool qtimer = dai::gate::getOSVersion() >= dai::Version(1, 21, 0);
    FrameTimestamps t;
    if(qtimer) {
        t.device = qtimerToDevice(sensorTime);
        t.system = qtimerToSystem(sensorTime);
    } else {
        t.device = steady_clock::time_point(duration_cast<steady_clock::duration>(sensorTime));
    }
    t.host = deviceToHost(t.device);
    return t;
}
