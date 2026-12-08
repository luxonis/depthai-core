#pragma once

#include <array>

#include "depthai/common/BsplineCalibration.hpp"
#include "depthai/utility/BsplineProjection.hpp"

namespace dai {
namespace utility {

void validateBspline(const BsplineCameraCalibration& correction);

/// Raw pixel of a pixel the OpenCV model projected, in an image with intrinsics fx, fy, cx, cy
std::array<double, 2> correctBspline(const BsplineCameraCalibration& correction, const std::array<double, 4>& intrinsics, const std::array<double, 2>& pixel);

}  // namespace utility
}  // namespace dai
