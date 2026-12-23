#include "depthai/pipeline/datatype/LensHealthConfig.hpp"

#include <cmath>

namespace dai {

LensHealthConfig::~LensHealthConfig() = default;

void LensHealthConfig::serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const {
    metadata = utility::serialize(*this);
    datatype = getDatatype();
}

bool LensHealthConfig::validate() const {
    const auto unitRange = [](float v) { return std::isfinite(v) && v >= 0.0f && v <= 1.0f; };
    const auto nonNegative = [](float v) { return std::isfinite(v) && v >= 0.0f; };
    return analysisWidth > 0 && processEveryNFrames > 0 && dirtPersistenceFrames > 0 && darkPixelThreshold <= glarePixelThreshold && nonNegative(blurThreshold)
           && nonNegative(occlusionVarianceThreshold) && nonNegative(minEgoMotionPx) && unitRange(glareFractionThreshold) && unitRange(darkFractionThreshold)
           && unitRange(minStereoValidFraction) && unitRange(minStereoMeanConfidence) && unitRange(dirtGradientRatio) && unitRange(dirtMotionRatio);
}

}  // namespace dai
