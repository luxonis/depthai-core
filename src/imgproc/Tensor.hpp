#pragma once

#include <cstddef>
#include <cstdint>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
struct TensorStrides {
    std::size_t channel;
    std::size_t row;
    std::size_t column;
};

void tensorArgmax(const std::uint8_t* tensor,
                  std::size_t tensorBytes,
                  Elem elem,
                  int channels,
                  const TensorStrides& strides,
                  double threshold,
                  bool backgroundClass,
                  const ImageView& dst);

void quantize(const std::uint8_t* src, std::size_t srcBytes, Elem srcElem, float scale, float zeroPoint, std::uint8_t* dst, std::size_t dstBytes, Elem dstElem);

void tensorToImage(const float* src, std::size_t srcCount, std::uint8_t* dst, std::size_t dstBytes, int channels, bool hwc, bool planar, bool swapRb);

void halfToFloat(const std::uint16_t* src, float* dst, std::size_t count);
}  // namespace imgproc
}  // namespace dai
