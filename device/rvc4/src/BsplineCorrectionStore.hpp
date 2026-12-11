#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

#include "depthai/common/BsplineCorrection.hpp"
#include "depthai/common/CameraBoardSocket.hpp"

namespace dai {

using BsplineCorrections = std::unordered_map<CameraBoardSocket, BsplineCorrection>;

BsplineCorrections loadBsplineCorrections(const std::filesystem::path& file, const std::vector<uint8_t>& eeprom, const std::string& deviceId);

void storeBsplineCorrections(const std::filesystem::path& file,
                             const std::vector<uint8_t>& eeprom,
                             const BsplineCorrections& corrections,
                             const std::string& deviceId);

}  // namespace dai
