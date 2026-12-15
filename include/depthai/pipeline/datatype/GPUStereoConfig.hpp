#pragma once

#include <cstdint>

#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

/**
 * @brief Configuration for the GPUStereo node.
 */
class GPUStereoConfig : public Buffer {
   public:
    /**
     * Where the stereo matching runs.
     *  - GPU_ONLY (default): everything on the GPU (lowest CPU load and latency). Any input size, validated up
     *    to 3840x2160 (4K); above 1920x1080 the internal cell=2 matching grid is capped to fit the GPU memory
     *    budget and guide-upsampled back to the native input resolution.
     *  - GPU_CPU: vertical SGM paths on the GPU, horizontal paths on one CPU core (lowest GPU load, highest
     *    throughput). 1280x800 and 640x400 inputs only.
     * At 1280x800 and 640x400 both produce the same output.
     */
    enum class ComputeMode : std::int32_t { GPU_CPU = 0, GPU_ONLY = 1 };

    /**
     * @brief Confidence threshold for disparity filtering.
     *
     * Value in range [0, 255]. 0 disables the filter. Pixels whose confidence (as in the confidenceMap
     * output, higher = more confident) is below the threshold are invalidated in disparity and depth.
     * Raising the threshold lowers the fill rate. The scale is specific to this node (not comparable value
     * for value with StereoDepth / NeuralDepth); typical fill on indoor scenes: 0 -> ~98 %, 10 (default) -> ~79 %,
     * 13 -> ~74 %, 25 -> ~55 %, 55 -> ~29 %.
     */
    std::uint8_t confidenceThreshold = 10;

    /**
     * Compute placement, see ComputeMode. Applied at startup (initialConfig).
     */
    ComputeMode computeMode = ComputeMode::GPU_ONLY;

    /**
     * Temporal filter (default on): each frame is blended with the node's previous output. Pixels that agree
     * with it are smoothed and gain confidence (steadier, fuller depth on static scenes); pixels that disagree
     * (motion) keep their single-frame confidence. Off: every frame is independent. Applied at startup.
     */
    bool temporalFilter = true;

    /**
     * @brief Maximum disparity search range in full-resolution input pixels (0 = automatic, ~20% of width).
     *
     * Applied at startup (initialConfig). When > 0, rounded up to the matching grid's disparity step
     * (16 grid disparities; 32 input pixels at <= 1920x1080) and clamped to the mode's supported range
     * ([32, 256] grid disparities in GPU_ONLY, [32, 128] in GPU_CPU). Lowering maxDisparity reduces GPU
     * memory usage and guarantees faster matching (e.g. 128 px at 1280x800 stays in the fast 8-lane wave
     * path); raising it enables closer minimum depth.
     */
    std::int32_t maxDisparity = 0;

    GPUStereoConfig() = default;
    virtual ~GPUStereoConfig();

    /**
     * @brief Set the confidence threshold for disparity filtering.
     *
     * Pixels with a confidence below this threshold are invalidated.
     * @param threshold Value in range [0, 255]. 0 disables the filter. Values outside the range are clamped.
     */
    GPUStereoConfig& setConfidenceThreshold(int threshold);

    /**
     * @brief Get the confidence threshold for disparity filtering.
     */
    int getConfidenceThreshold() const;

    /**
     * @brief Set where the stereo matching runs (GPU_ONLY default, or GPU_CPU).
     */
    GPUStereoConfig& setComputeMode(ComputeMode mode);

    /**
     * @brief Get the compute placement.
     */
    ComputeMode getComputeMode() const;

    /**
     * @brief Enable or disable the temporal filter (default enabled).
     */
    GPUStereoConfig& setTemporalFilter(bool enable);

    /**
     * @brief Whether the temporal filter is enabled.
     */
    bool getTemporalFilter() const;

    /**
     * @brief Set the maximum disparity search range in full-resolution input pixels (0 = automatic).
     */
    GPUStereoConfig& setMaxDisparity(int maxDisparity);

    /**
     * @brief Get the configured maximum disparity in input pixels (0 = automatic).
     */
    int getMaxDisparity() const;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DEPTHAI_SERIALIZE_DECL(GPUStereoConfig, confidenceThreshold, computeMode, temporalFilter, maxDisparity);
};

}  // namespace dai
