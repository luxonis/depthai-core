#pragma once

#include <cstdint>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class DecimationMode : int { Skip = 0, NonZeroMedian = 1, NonZeroMean = 2 };
constexpr std::size_t depthTableSize = 65536;

void spatialFilter(const ImageView& img, float alpha, std::uint8_t delta, int iterations, std::uint8_t holeFillingRadius);

void temporalFilter(const ImageView& frame,
                    const ImageView& accumulated,
                    const ImageView& history,
                    float alpha,
                    std::uint8_t delta,
                    std::uint8_t persistenceMode,
                    int frameIndex);

void decimate(const ConstImageView& src, const ImageView& dst, int factor, DecimationMode mode);

void rangeMask(const ImageView& img, int min, int max);
void brightnessMask(const ConstImageView& reference, const ImageView& disparity, int min, int max);
void leftRightCheck(const ImageView& disparity, const ConstImageView& secondary, std::uint32_t threshold, bool rightToLeft);
void scaleDisparity(const ImageView& img, int factor);
void combineLevels(const ImageView& img, const ConstImageView& low, int numDisparities);

void disparityTable(float fixedNumerator, int scaleFactor, std::uint16_t* table);
void disparityToDepth(const ConstImageView& disparity, const ImageView& depth, const std::uint16_t* table);
void disparityToDepth(const ConstImageView& disparity, const ImageView& depth, float multiplier);

void transposeHalfTable(const ConstImageView& src, const ImageView& dst, const std::uint8_t* table);
}  // namespace imgproc
}  // namespace dai
