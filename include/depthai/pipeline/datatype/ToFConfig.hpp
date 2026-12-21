#pragma once
#include "depthai/common/optional.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/ImageFiltersConfig.hpp"
#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * ToFConfig message. Carries config for feature tracking algorithm
 */
class ToFConfig : public Buffer {
   public:
    enum class Profile : uint32_t {
        LOW_RANGE,
        MID_RANGE,
        HIGH_RANGE,
    };

    Profile profile = Profile::MID_RANGE;
    /**
     * Set kernel size for depth median filtering, or disable
     */
    filters::params::MedianFilter median = filters::params::MedianFilter::MEDIAN_OFF;

    int phaseUnwrappingLevel = 4;

    uint16_t phaseUnwrapErrorThreshold = 100;

    /**
     * Minimum confidence of a depth pixel, on the scale of the confidence output (0..255).
     * The depth of a pixel with a lower confidence is set to 0 (invalid). 0 keeps all pixels.
     * Not set means the default of the platform: 100 on RVC4, 0 (no filtering) on RVC2.
     * On RVC2 the confidence output is the amplitude, so the threshold is an amplitude there.
     * The amplitude is 16-bit, so a threshold of at most 255 removes only the weakest pixels there.
     * On RVC2 the threshold acts on rawDepth; the image filters and the median filter run after it, so depth can have these pixels filled again.
     * Supports initialConfig and runtime inputConfig.
     */
    std::optional<uint8_t> confidenceThreshold;

    /// Confidence threshold of RVC4 when confidenceThreshold is not set
    static constexpr uint8_t DEFAULT_CONFIDENCE_THRESHOLD_RVC4 = 100;
    /// Confidence threshold of RVC2 when confidenceThreshold is not set: no filtering
    static constexpr uint8_t DEFAULT_CONFIDENCE_THRESHOLD_RVC2 = 0;

    bool enablePhaseShuffleTemporalFilter = true;

    bool enableBurstMode = false;  // Decodes 4 frames at a time: output fps is 4 times lower, less motion blur

    bool enableDistortionCorrection = true;  // Only when calibration is present

    std::optional<bool> enableFPPNCorrection;
    std::optional<bool> enableOpticalCorrection;
    std::optional<bool> enableTemperatureCorrection;
    std::optional<bool> enableWiggleCorrection;
    std::optional<bool> enablePhaseUnwrapping;

    /**
     * Publish intermediate S5K63D depth updates using previous-stack frequency history.
     * Enabled by default to preserve the existing output cadence. Set false to publish
     * only depth using both frequency pairs from the current stack.
     * Applies when phase unwrapping is enabled; burst mode always suppresses intermediate updates.
     * Other sensors are unaffected. Supports initialConfig and runtime inputConfig.
     */
    bool enableIntermediateDepth = true;

    /**
     * Construct ToFConfig message.
     */
    ToFConfig() = default;
    virtual ~ToFConfig();

    /**
     * @param median Set kernel size for median filtering, or disable
     */
    ToFConfig& setMedianFilter(filters::params::MedianFilter median);

    /**
     * @param threshold Minimum confidence (0..255) of a depth pixel; 0 keeps all pixels
     */
    ToFConfig& setConfidenceThreshold(uint8_t threshold);

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::ToFConfig;
    }

    /**
     * Set preset mode for ToFConfig.
     * @param presetMode Preset mode for ToFConfig.
     */
    void setProfilePreset(Profile profile);

    DEPTHAI_SERIALIZE_DECL(ToFConfig,
                           profile,
                           median,
                           enablePhaseShuffleTemporalFilter,
                           enableBurstMode,
                           enableDistortionCorrection,
                           enableFPPNCorrection,
                           enableOpticalCorrection,
                           enableTemperatureCorrection,
                           enableWiggleCorrection,
                           enablePhaseUnwrapping,
                           phaseUnwrappingLevel,
                           phaseUnwrapErrorThreshold,
                           enableIntermediateDepth,
                           confidenceThreshold);
};

}  // namespace dai
