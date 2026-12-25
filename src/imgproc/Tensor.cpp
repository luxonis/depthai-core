#include "imgproc/Tensor.hpp"

#include <dai_imgproc.h>

#include <array>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void tensorArgmax(const std::uint8_t* tensor,
                  std::size_t tensorBytes,
                  Elem elem,
                  int channels,
                  const TensorStrides& strides,
                  double threshold,
                  bool backgroundClass,
                  const ImageView& dst) {
    const std::array<std::uint64_t, 3> s{strides.channel, strides.row, strides.column};
    check(dai_tensor_argmax(tensor, tensorBytes, static_cast<std::int32_t>(elem), channels, s.data(), threshold, backgroundClass ? 1 : 0, dst.abi()),
          "tensorArgmax");
}

}  // namespace imgproc
}  // namespace dai
