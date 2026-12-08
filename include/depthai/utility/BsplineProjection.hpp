#pragma once

#include <array>
#include <vector>

#include "depthai/common/BsplineCalibration.hpp"

namespace dai {
namespace utility {

/**
 * Apply a B-spline correction (see BsplineCameraCalibration) to pixels that the camera's OpenCV model projected.
 * Pixels outside gridBounds use the extrapolated spline.
 *
 * @param pixels (x, y) pixels the OpenCV model projected
 * @param intrinsics fx, fy, cx, cy of the image the pixels belong to
 * @param correction Correction of the camera
 * @return (x, y) raw pixel of each input pixel
 */
std::vector<std::array<double, 2>> correctPointsBspline(const std::vector<std::array<double, 2>>& pixels,
                                                        const std::array<double, 4>& intrinsics,
                                                        const BsplineCameraCalibration& correction);

}  // namespace utility
}  // namespace dai
