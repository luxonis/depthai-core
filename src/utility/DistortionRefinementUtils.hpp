#pragma once

#include <array>
#include <optional>
#include <vector>

#include "depthai/common/DistortionRefinement.hpp"
#include "depthai/common/EepromData.hpp"
#include "depthai/utility/ApplyDistortionRefinement.hpp"

namespace dai {
namespace utility {

void validateDistortionRefinement(const DistortionRefinement& refinement);

std::optional<DistortionRefinement> findDistortionRefinement(const EepromData& eeprom, CameraBoardSocket socket);

bool hasCalibratedDistortion(const EepromData& eeprom, CameraBoardSocket socket, std::vector<float> imageDistortion);  // False for a rectified image

std::array<double, 2> refinePixel(const DistortionRefinement& refinement,
                                  const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                  const std::array<double, 2>& pixel);

}  // namespace utility
}  // namespace dai
