#pragma once

#include <array>
#include <vector>

#include "depthai/common/DistortionRefinement.hpp"

namespace dai {
namespace utility {

/**
 * Apply a distortion refinement (see DistortionRefinement) to pixels that the camera's OpenCV model projected.
 *
 * @param pixels (x, y) pixels the OpenCV model projected
 * @param intrinsicMatrix 3x3 intrinsic matrix of the image the pixels belong to, as from ImgTransformation::getIntrinsicMatrix; skew,
 *        rotation and perspective terms are applied
 * @param refinement Refinement of the camera
 * @return (x, y) raw pixel of each input pixel; a nonfinite input pixel is returned unchanged
 */
std::vector<std::array<double, 2>> applyDistortionRefinement(const std::vector<std::array<double, 2>>& pixels,
                                                             const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                             const DistortionRefinement& refinement);

}  // namespace utility
}  // namespace dai
