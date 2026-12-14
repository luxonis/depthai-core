#pragma once

#include <array>
#include <vector>

#include "depthai/common/BsplineCorrection.hpp"

namespace dai {
namespace utility {

/**
 * Apply a B-spline correction (see BsplineCorrection) to pixels that the camera's OpenCV model projected.
 *
 * @param pixels (x, y) pixels the OpenCV model projected
 * @param intrinsicMatrix 3x3 intrinsic matrix of the image the pixels belong to, as from ImgTransformation::getIntrinsicMatrix; skew,
 *        rotation and perspective terms are applied
 * @param correction Correction of the camera
 * @return (x, y) raw pixel of each input pixel; a nonfinite input pixel is returned unchanged
 */
std::vector<std::array<double, 2>> correctPointsBspline(const std::vector<std::array<double, 2>>& pixels,
                                                        const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                        const BsplineCorrection& correction);

}  // namespace utility
}  // namespace dai
