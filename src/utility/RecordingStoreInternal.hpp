#pragma once

#include <filesystem>
#include <string>

namespace dai {

void validateRecordingName(const std::string& name);

void validateStreamName(const std::string& name);

std::filesystem::path pathWithSegment(const std::filesystem::path& file, int segment);

}  // namespace dai
