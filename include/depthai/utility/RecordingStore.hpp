#pragma once

#include <cstdint>
#include <string>

namespace dai {

/**
 * One recording in the device store.
 */
struct RecordingInfo {
    std::string name;
    std::uint64_t sizeBytes = 0;
    std::int64_t createdMs = 0;
    bool complete = false;
    /** Absolute path of the recording directory on the device. */
    std::string absolutePath;
};

/**
 * Default recording directory name from the host local clock, with milliseconds.
 */
std::string makeDefaultRecordingName();

/**
 * Host local time as YYYY-MM-DD_HH-MM-SS-mmm.
 */
std::string makeRecordingTimestamp();

}  // namespace dai
