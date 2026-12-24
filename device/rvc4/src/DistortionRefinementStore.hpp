#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/DistortionRefinement.hpp"

namespace dai {

using DistortionRefinements = std::unordered_map<CameraBoardSocket, DistortionRefinement>;

DistortionRefinements loadDistortionRefinements(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const std::string& deviceId);

void storeDistortionRefinements(const std::filesystem::path& file,
                                const std::vector<uint8_t>& eeprom,
                                const DistortionRefinements& refinements,
                                const std::string& deviceId);

}  // namespace dai
