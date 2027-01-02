#include "imgproc/Convert.hpp"

#include <dai_imgproc.h>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void convertScale(const ConstImageView& src, const ImageView& dst, double alpha, double beta, ChannelSwap swap) {
    check(dai_convert_scale(src.abi(), dst.abi(), alpha, beta, static_cast<std::int32_t>(swap)), "convertScale");
}

}  // namespace imgproc
}  // namespace dai
