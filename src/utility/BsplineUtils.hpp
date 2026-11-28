#pragma once

#include <array>

#include "depthai/common/BsplineCalibration.hpp"
#include "depthai/utility/BsplineProjection.hpp"

namespace dai {
namespace utility {

/**
 * Throws std::invalid_argument if the resolution, grid size, field of view or parameters are invalid.
 */
void validateBspline(const BsplineCameraCalibration& lens);

/**
 * Project a ray in camera coordinates to a pixel, including the extrapolation outside the grid.
 * Call validateBspline once before projecting.
 */
std::array<double, 2> projectBspline(const BsplineCameraCalibration& lens, const std::array<double, 3>& ray);

/**
 * Unit ray in camera coordinates whose projection is the pixel: Newton iterations with the exact Jacobian of the
 * spline. NaN if it does not converge to 1e-6 px. Call validateBspline once before.
 */
std::array<double, 3> unprojectBspline(const BsplineCameraCalibration& lens, const std::array<double, 2>& pixel);

/**
 * The lens model of the same camera in an image of width x height whose pixels are scale * native pixel + offset
 * (a scale and a crop of the native image). The control points do not change.
 */
BsplineCameraCalibration scaleBspline(const BsplineCameraCalibration& lens, int width, int height, std::array<double, 2> scale, std::array<double, 2> offset);

}  // namespace utility
}  // namespace dai
