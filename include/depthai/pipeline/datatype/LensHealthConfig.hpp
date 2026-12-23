#pragma once

#include <cstdint>
#include <vector>

#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

/** Configuration for the LensHealth monitoring node. Runtime messages replace the full configuration. */
class LensHealthConfig : public Buffer {
   public:
    /** Maximum width used when decimating input images for health metrics. */
    std::uint32_t analysisWidth = 320;
    /** Analyze every Nth input frame. Values greater than 1 skip intermediate frames while still forwarding passthrough. */
    std::uint32_t processEveryNFrames = 1;
    /** Minimum Laplacian variance on decimated 8-bit luma before flagging blur. */
    float blurThreshold = 100.0f;
    /** Inclusive pixel intensity threshold considered saturated glare (0..255). */
    std::uint8_t glarePixelThreshold = 250;
    /** Fraction of pixels at or above glarePixelThreshold that triggers hasGlare (0..1). */
    float glareFractionThreshold = 0.25f;
    /** Inclusive pixel intensity threshold considered dark or blocked (0..255). */
    std::uint8_t darkPixelThreshold = 10;
    /** Fraction of pixels at or below darkPixelThreshold that triggers isDark (0..1). */
    float darkFractionThreshold = 0.90f;
    /** Maximum luma standard deviation before flagging a uniform/flat occlusion. */
    float occlusionVarianceThreshold = 5.0f;
    /** Minimum valid (non-zero) stereo depth pixel fraction before flagging stereoDegraded (0..1). */
    float minStereoValidFraction = 0.20f;
    /** Minimum normalized mean stereo confidence (0..1) before flagging stereoDegraded. Zero disables this check. */
    float minStereoMeanConfidence = 0.0f;
    /** Consecutive moving frames a low-contrast, static tile must persist before flagging hasDirt. */
    std::uint32_t dirtPersistenceFrames = 15;
    /** Minimum median feature displacement in pixels required to treat the camera as moving for dirt detection. */
    float minEgoMotionPx = 1.5f;
    /** Relative tile gradient energy threshold compared to the frame median tile during motion (0..1). */
    float dirtGradientRatio = 0.25f;
    /** Relative tile temporal difference threshold compared to the frame median tile during motion (0..1). */
    float dirtMotionRatio = 0.25f;

    LensHealthConfig() = default;
    ~LensHealthConfig() override;

    /** Serialize this config and its Buffer timestamps. */
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;
    /** Get the transport datatype. */
    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::LensHealthConfig;
    }

    /** Validate dimensions, finite nonnegative thresholds, and unit-range fractions. */
    bool validate() const;

    DEPTHAI_SERIALIZE_DECL(LensHealthConfig,
                           Buffer::sequenceNum,
                           Buffer::ts,
                           Buffer::tsDevice,
                           Buffer::tsSystem,
                           analysisWidth,
                           processEveryNFrames,
                           blurThreshold,
                           glarePixelThreshold,
                           glareFractionThreshold,
                           darkPixelThreshold,
                           darkFractionThreshold,
                           occlusionVarianceThreshold,
                           minStereoValidFraction,
                           minStereoMeanConfidence,
                           dirtPersistenceFrames,
                           minEgoMotionPx,
                           dirtGradientRatio,
                           dirtMotionRatio);
};

}  // namespace dai
