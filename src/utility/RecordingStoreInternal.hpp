#pragma once

#include <filesystem>
#include <string>

namespace dai {

/**
 * Reject a recording name that fails the record-node name rules.
 * @throws std::invalid_argument naming recordingName and the value.
 */
void validateRecordingName(const std::string& name);

/**
 * Reject a stream name that fails the record-node name rules.
 * @throws std::invalid_argument naming streamName and the value.
 */
void validateStreamName(const std::string& name);

/**
 * Insert _s<segment> before the extension. Segment 0 returns the path unchanged.
 */
std::filesystem::path pathWithSegment(const std::filesystem::path& file, int segment);

}  // namespace dai
