#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

int64_t qtimerNowNs();
uint64_t qtimerGetTicks();  // the QTimer counter, which camera frames and the IMU samples are timestamped with
uint64_t qtimerTicksToNs(uint64_t ticks);
std::chrono::steady_clock::time_point qtimerToDevice(std::chrono::nanoseconds qtimer);             // device time: CLOCK_MONOTONIC_RAW, which NTP never slews
std::chrono::system_clock::time_point qtimerToSystem(std::chrono::nanoseconds qtimer);             // system (wall clock) time of a QTimer time
std::chrono::steady_clock::time_point deviceToHost(std::chrono::steady_clock::time_point device);  // host time of a device time, from the time sync

struct FrameTimestamps {  // the times of a camera frame, the same in every node that publishes camera frames
    std::chrono::steady_clock::time_point device;
    std::optional<std::chrono::system_clock::time_point> system;  // known for QTimer frame times only
    std::chrono::steady_clock::time_point host;
};
FrameTimestamps frameTimestamps(std::chrono::nanoseconds sensorTime);  // QTimer time on OS 1.21 and later, CLOCK_MONOTONIC_RAW time before
