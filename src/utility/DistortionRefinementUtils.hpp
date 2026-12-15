#pragma once

#include <array>
#include <optional>

#include "depthai/common/DistortionRefinement.hpp"
#include "depthai/common/EepromData.hpp"
#include "depthai/utility/ApplyDistortionRefinement.hpp"

namespace dai {
namespace utility {

void validateDistortionRefinement(const DistortionRefinement& refinement);

/** The distortion refinement of a camera, if it has one. Throws if it is invalid. */
std::optional<DistortionRefinement> findDistortionRefinement(const EepromData& eeprom, CameraBoardSocket socket);

std::array<double, 2> refinePixel(const DistortionRefinement& refinement,
                                  const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                  const std::array<double, 2>& pixel);

}  // namespace utility
}  // namespace dai
