#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "depthai/common/DistortionRefinement.hpp"
#include "depthai/common/EepromData.hpp"

namespace dai {
namespace utility {

void validateDistortionRefinement(const DistortionRefinement& refinement);

std::optional<DistortionRefinement> findDistortionRefinement(const EepromData& eeprom, CameraBoardSocket socket);

bool hasCalibratedDistortion(const EepromData& eeprom, CameraBoardSocket socket, std::vector<float> imageDistortion);

class DistortionRefinementEvaluator {
   public:
    DistortionRefinementEvaluator(DistortionRefinement refinement, const std::array<std::array<float, 3>, 3>& intrinsicMatrix);

    std::array<double, 2> refine(const std::array<double, 2>& pixel) const;

   private:
    DistortionRefinement refinement;
    std::array<std::array<double, 3>, 3> k{};
    std::array<std::array<double, 3>, 3> adjugate{};
    double spanX = 0.0;
    double spanY = 0.0;
};

std::vector<std::array<double, 2>> refinePixels(const DistortionRefinement& refinement,
                                                const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                const std::vector<std::array<double, 2>>& pixels);

class ImageRefinementLookup {
   public:
    ImageRefinementLookup(std::function<std::optional<EepromData>()> readCalibration, std::function<uint32_t()> readEepromId);
    std::shared_ptr<const DistortionRefinement> find(CameraBoardSocket socket, const std::vector<float>& imageDistortion);

   private:
    std::function<std::optional<EepromData>()> readCalibration;
    std::function<uint32_t()> readEepromId;
    std::optional<uint32_t> lastEepromId;
    std::optional<CameraBoardSocket> lastSocket;
    std::vector<float> lastDistortion;
    std::shared_ptr<const DistortionRefinement> refinement;
};

}  // namespace utility
}  // namespace dai
