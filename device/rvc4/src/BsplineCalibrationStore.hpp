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

BsplineLenses loadBsplineCalibration(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const std::string& deviceId);

void storeBsplineCalibration(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const BsplineLenses& lenses, const std::string& deviceId);

}  // namespace dai
