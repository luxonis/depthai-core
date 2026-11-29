#pragma once

#include <array>

#include "depthai/common/BsplineCalibration.hpp"
#include "depthai/utility/BsplineProjection.hpp"

namespace dai {
namespace utility {

void validateBspline(const BsplineCameraCalibration& lens);

std::array<double, 2> projectBspline(const BsplineCameraCalibration& lens, const std::array<double, 3>& ray);

std::array<double, 3> unprojectBspline(const BsplineCameraCalibration& lens, const std::array<double, 2>& pixel);

BsplineCameraCalibration scaleBspline(const BsplineCameraCalibration& lens, int width, int height, std::array<double, 2> scale, std::array<double, 2> offset);

}  // namespace utility
}  // namespace dai
