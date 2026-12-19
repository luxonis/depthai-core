#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

template <class Clock = std::chrono::steady_clock>
class ClockOffsetSynchronizer {
   public:
    std::chrono::nanoseconds offset();

    void shutdown();

    virtual ~ClockOffsetSynchronizer();

   private:
    using ReferenceClockReader = std::function<typename Clock::time_point()>;

   protected:
    explicit ClockOffsetSynchronizer(ReferenceClockReader reader);
    ClockOffsetSynchronizer(const ClockOffsetSynchronizer&) = delete;
    ClockOffsetSynchronizer& operator=(const ClockOffsetSynchronizer&) = delete;

    std::chrono::nanoseconds measureOffset();
    std::chrono::nanoseconds computeMedian(const std::deque<std::chrono::nanoseconds>& samples);

    static constexpr size_t SAMPLING_WINDOW_SIZE = 10;  // Number of samples used for the rolling median.

    ReferenceClockReader referenceClockReader;
    std::atomic<bool> running;
    std::thread worker;
    std::mutex mtx;
    std::mutex cvmtx;
    std::condition_variable cv;

    std::deque<std::chrono::nanoseconds> offsets;
    std::chrono::nanoseconds median{0};  // Current median offset between steady clock and reference clock.
};

template class ClockOffsetSynchronizer<std::chrono::steady_clock>;
template class ClockOffsetSynchronizer<std::chrono::system_clock>;

class SteadyToRawOffset final : public ClockOffsetSynchronizer<std::chrono::steady_clock> {
   public:
    static SteadyToRawOffset& instance();

private:
    SteadyToRawOffset();
};

class SteadyToQTimerOffset final : public ClockOffsetSynchronizer<std::chrono::steady_clock> {
   public:
    static SteadyToQTimerOffset& instance();

private:
    SteadyToQTimerOffset();
};

class SystemToQTimerOffset final : public ClockOffsetSynchronizer<std::chrono::system_clock> {
public:
    static SystemToQTimerOffset& instance();

private:
    SystemToQTimerOffset();
};

int64_t qtimerNowNs();
uint64_t qtimerGetTicks();  // the QTimer counter, which camera frames and the IMU samples are timestamped with
uint64_t qtimerTicksToNs(uint64_t ticks);
std::chrono::steady_clock::time_point qtimerToSteady(std::chrono::nanoseconds qtimer);             // device time of a QTimer time
std::chrono::system_clock::time_point qtimerToSystem(std::chrono::nanoseconds qtimer);             // system (wall clock) time of a QTimer time
std::chrono::steady_clock::time_point steadyToHost(std::chrono::steady_clock::time_point device);  // host time of a device time, from the time sync

struct FrameTimestamps {  // the times of a camera frame, the same in every node that publishes camera frames
    std::chrono::steady_clock::time_point device;
    std::optional<std::chrono::system_clock::time_point> system;  // known for QTimer frame times only
    std::chrono::steady_clock::time_point host;
};
FrameTimestamps frameTimestamps(std::chrono::nanoseconds sensorTime);  // QTimer time on OS 1.21 and later, CLOCK_MONOTONIC_RAW time before
