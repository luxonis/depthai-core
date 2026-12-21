#pragma once

#include <array>
#include <vector>

#include "depthai/common/DistortionRefinement.hpp"

namespace dai {
namespace utility {

void validateDistortionRefinement(const DistortionRefinement& refinement);

class DistortionRefinementEvaluator {
   public:
    DistortionRefinementEvaluator(const DistortionRefinement& refinement, const std::array<std::array<float, 3>, 3>& intrinsicMatrix);
    DistortionRefinementEvaluator(const DistortionRefinement&&, const std::array<std::array<float, 3>, 3>&) = delete;

    std::array<double, 2> refine(const std::array<double, 2>& pixel) const;  // Nonfinite or vanishing-line pixels pass through unchanged

   private:
    const DistortionRefinement& refinement;
    std::array<std::array<double, 3>, 3> k{};
    std::array<std::array<double, 3>, 3> adjugate{};
    double spanX = 0.0;
    double spanY = 0.0;
};

std::vector<std::array<double, 2>> refinePixels(const DistortionRefinement& refinement,
                                                const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                const std::vector<std::array<double, 2>>& pixels);

}  // namespace utility
}  // namespace dai
