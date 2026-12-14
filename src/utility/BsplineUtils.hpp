#pragma once

#include <array>

#include "depthai/common/BsplineCorrection.hpp"
#include "depthai/common/EepromData.hpp"
#include "depthai/utility/BsplineProjection.hpp"

namespace dai {
namespace utility {

void validateBspline(const BsplineCorrection& correction);

BsplineCorrection requireBsplineCorrection(const EepromData& eeprom, CameraBoardSocket socket);

std::array<double, 2> correctBspline(const BsplineCorrection& correction, const std::array<double, 4>& intrinsics, const std::array<double, 2>& pixel);
std::array<double, 2> correctBspline(const BsplineCorrection& correction,
                                     const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                     const std::array<double, 2>& pixel);

}  // namespace utility
}  // namespace dai
