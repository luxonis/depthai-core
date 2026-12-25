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
}  // namespace imgproc
}  // namespace dai
