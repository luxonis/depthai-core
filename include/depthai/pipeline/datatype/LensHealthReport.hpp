#pragma once

#include <cstdint>
#include <vector>

#include "depthai/common/optional.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

/** Health assessment emitted by the LensHealth node for an analyzed frame. */
class LensHealthReport : public Buffer {
   public:
    /** Overall camera health status derived from the individual failure flags. */
    enum class Status : std::int32_t {
        /** All enabled checks passed. */
        OK = 0,
        /** Transient degradation detected (blur or glare). */
        WARNING = 1,
        /** Severe degradation detected (dark, occluded, dirt, or stereo degraded). */
        DEGRADED = 2
    };

    /** Variance of the 3x3 Laplacian on decimated 8-bit luma. Higher values mean sharper images. */
    float sharpnessScore = 0.0f;
    /** Fraction of sampled pixels at or above glarePixelThreshold (0..1). */
    float glareFraction = 0.0f;
    /** Fraction of sampled pixels at or below darkPixelThreshold (0..1). */
    float darkFraction = 0.0f;
    /** Standard deviation of sampled 8-bit luma intensities. */
    float intensityStdDev = 0.0f;
    /** Peak normalized tile persistence score for static low-contrast regions during motion (0..1). */
    float dirtScore = 0.0f;
    /** Column index (0..7) of the flagged dirt tile in the 8x8 analysis grid, when hasDirt is true. */
    std::optional<std::uint8_t> dirtTileX = std::nullopt;
    /** Row index (0..7) of the flagged dirt tile in the 8x8 analysis grid, when hasDirt is true. */
    std::optional<std::uint8_t> dirtTileY = std::nullopt;
    /** Time spent analyzing this frame in milliseconds (excluding queue waits). */
    float processingTimeMs = 0.0f;
    /** Fraction of sampled RAW16 depth pixels greater than zero, when inputDepth is connected. */
    std::optional<float> stereoValidFraction = std::nullopt;
    /** Mean sampled stereo confidence normalized to 0..1, when inputConfidence is connected. */
    std::optional<float> stereoMeanConfidence = std::nullopt;

    /** True when sharpnessScore is below blurThreshold. */
    bool isBlurry = false;
    /** True when glareFraction meets or exceeds glareFractionThreshold. */
    bool hasGlare = false;
    /** True when darkFraction meets or exceeds darkFractionThreshold. */
    bool isDark = false;
    /** True when intensityStdDev is at or below occlusionVarianceThreshold. */
    bool isOccluded = false;
    /** True when a static low-contrast tile persists during non-zero ego-motion. */
    bool hasDirt = false;
    /** True when stereo depth valid fraction or mean confidence falls below configured minimums. */
    bool stereoDegraded = false;
    /** Aggregate health status. */
    Status status = Status::OK;

    LensHealthReport() = default;
    ~LensHealthReport() override;

    /** Serialize this report and its Buffer timestamps. */
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;
    /** Get the transport datatype. */
    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::LensHealthReport;
    }

    DEPTHAI_SERIALIZE_DECL(LensHealthReport,
                           Buffer::sequenceNum,
                           Buffer::ts,
                           Buffer::tsDevice,
                           Buffer::tsSystem,
                           sharpnessScore,
                           glareFraction,
                           darkFraction,
                           intensityStdDev,
                           dirtScore,
                           dirtTileX,
                           dirtTileY,
                           processingTimeMs,
                           stereoValidFraction,
                           stereoMeanConfidence,
                           isBlurry,
                           hasGlare,
                           isDark,
                           isOccluded,
                           hasDirt,
                           stereoDegraded,
                           status);
};

}  // namespace dai
