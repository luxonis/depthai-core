#pragma once

#include <array>
#include <vector>

#include "depthai/common/DistortionRefinement.hpp"

namespace dai {
namespace utility {

void validateDistortionRefinement(const DistortionRefinement& refinement);

/**
 * Evaluates a DistortionRefinement for many pixels sharing one 3x3 intrinsic matrix.
 * Validates the refinement and precomputes the adjugate of K once at construction.
 */
class DistortionRefinementEvaluator {
   public:
    DistortionRefinementEvaluator(const DistortionRefinement& refinement, const std::array<std::array<float, 3>, 3>& intrinsicMatrix);
    DistortionRefinementEvaluator(const DistortionRefinement&&, const std::array<std::array<float, 3>, 3>&) = delete;

    /// Map one OpenCV-projected pixel to its refined raw pixel; a nonfinite pixel or one on the vanishing line of K is returned unchanged.
    std::array<double, 2> refine(const std::array<double, 2>& pixel) const;

   private:
    const DistortionRefinement& refinement;
    std::array<std::array<double, 3>, 3> k{};
    std::array<std::array<double, 3>, 3> adjugate{};
    double spanX = 0.0;
    double spanY = 0.0;
};

/**
 * Apply a distortion refinement to a batch of OpenCV-projected pixels sharing one 3x3 intrinsic matrix.
 */
std::vector<std::array<double, 2>> refinePixels(const DistortionRefinement& refinement,
                                                const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                const std::vector<std::array<double, 2>>& pixels);

}  // namespace utility
}  // namespace dai
