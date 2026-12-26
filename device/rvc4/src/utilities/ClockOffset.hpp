#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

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
