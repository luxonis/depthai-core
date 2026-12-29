#include "imgproc/Depth.hpp"

#include <dai_imgproc.h>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void spatialFilter(const ImageView& img, float alpha, std::uint8_t delta, int iterations, std::uint8_t holeFillingRadius) {
    check(dai_depth_spatial_filter(img.abi(), alpha, delta, iterations, holeFillingRadius), "spatialFilter");
}

void temporalFilter(const ImageView& frame,
                    const ImageView& accumulated,
                    const ImageView& history,
                    float alpha,
                    std::uint8_t delta,
                    std::uint8_t persistenceMode,
                    int frameIndex) {
    check(dai_depth_temporal_filter(frame.abi(), accumulated.abi(), history.abi(), alpha, delta, persistenceMode, frameIndex), "temporalFilter");
}

void decimate(const ConstImageView& src, const ImageView& dst, int factor, DecimationMode mode) {
    check(dai_depth_decimate(src.abi(), dst.abi(), factor, static_cast<std::int32_t>(mode)), "decimate");
}

void rangeMask(const ImageView& img, int min, int max) {
    check(dai_depth_range_mask(img.abi(), min, max), "rangeMask");
}

void brightnessMask(const ConstImageView& reference, const ImageView& disparity, int min, int max) {
    check(dai_depth_brightness_mask(reference.abi(), disparity.abi(), min, max), "brightnessMask");
}

void leftRightCheck(const ImageView& disparity, const ConstImageView& secondary, std::uint32_t threshold, bool rightToLeft) {
    check(dai_depth_left_right_check(disparity.abi(), secondary.abi(), threshold, rightToLeft ? 1 : 0), "leftRightCheck");
}

void scaleDisparity(const ImageView& img, int factor) {
    check(dai_depth_scale(img.abi(), factor), "scaleDisparity");
}

void combineLevels(const ImageView& img, const ConstImageView& low, int numDisparities) {
    check(dai_depth_combine_levels(img.abi(), low.abi(), numDisparities), "combineLevels");
}

void disparityTable(float fixedNumerator, int scaleFactor, std::uint16_t* table) {
    check(dai_depth_disparity_table(fixedNumerator, scaleFactor, table), "disparityTable");
}

void disparityToDepth(const ConstImageView& disparity, const ImageView& depth, const std::uint16_t* table) {
    check(dai_depth_disparity_to_depth_u16(disparity.abi(), depth.abi(), table), "disparityToDepth");
}

void disparityToDepth(const ConstImageView& disparity, const ImageView& depth, float multiplier) {
    check(dai_depth_disparity_to_depth_f32(disparity.abi(), depth.abi(), multiplier), "disparityToDepth");
}

void transposeHalfTable(const ConstImageView& src, const ImageView& dst, const std::uint8_t* table) {
    check(dai_depth_transpose_half_table(src.abi(), dst.abi(), table), "transposeHalfTable");
}

}  // namespace imgproc
}  // namespace dai
