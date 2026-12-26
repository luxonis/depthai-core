#include "imgproc/Tensor.hpp"

#include <dai_imgproc.h>

#include <algorithm>
#include <array>
#include <limits>

#include "fp16/fp16.h"
#include "imgproc/Convert.hpp"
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

void quantize(
    const std::uint8_t* src, std::size_t srcBytes, Elem srcElem, float scale, float zeroPoint, std::uint8_t* dst, std::size_t dstBytes, Elem dstElem) {
    check(dai_tensor_quantize(src, srcBytes, static_cast<std::int32_t>(srcElem), scale, zeroPoint, dst, dstBytes, static_cast<std::int32_t>(dstElem)),
          "quantize");
}

void tensorToImage(const float* src, std::size_t srcCount, std::uint8_t* dst, std::size_t dstBytes, int channels, bool hwc, bool planar, bool swapRb) {
    check(dai_tensor_to_image(src, srcCount, dst, dstBytes, channels, hwc ? 1 : 0, planar ? 1 : 0, swapRb ? 1 : 0), "tensorToImage");
}

void halfToFloat(const std::uint16_t* src, float* dst, std::size_t count) {
    if(count < 32) {
        std::transform(src, src + count, dst, fp16_ieee_to_fp32_value);
        return;
    }
    for(std::size_t done = 0; done < count;) {
        const int n = static_cast<int>(std::min<std::size_t>(count - done, std::numeric_limits<int>::max()));
        const std::size_t bytes = static_cast<std::size_t>(n) * sizeof(float);
        convertScale(ConstImageView::wrap(src + done, bytes / 2, n, 1, bytes / 2, Elem::F16, 1), ImageView::wrap(dst + done, bytes, n, 1, bytes, Elem::F32, 1));
        done += n;
    }
}

}  // namespace imgproc
}  // namespace dai
