#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

#include "depthai/common/BsplineCalibration.hpp"
#include "depthai/common/CameraBoardSocket.hpp"

namespace dai {

using BsplineLenses = std::unordered_map<CameraBoardSocket, BsplineCameraCalibration>;

// Lens models in file, if it was stored for this EEPROM content and device; empty if there is no file.
// Throws if the file is stale (other EEPROM content or device) or corrupt.
BsplineLenses loadBsplineCalibration(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const std::string& deviceId);

// Replace the lens models in file atomically; empty lenses remove the file.
void storeBsplineCalibration(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const BsplineLenses& lenses, const std::string& deviceId);

}  // namespace dai
