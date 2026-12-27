#include "imgproc/Filter.hpp"

#include <dai_imgproc.h>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void gaussianBlur(const ConstImageView& src, const ImageView& dst) {
    check(dai_filter_gaussian_u8(src.abi(), dst.abi()), "gaussianBlur");
}

void gaussianBlurRow(const ConstImageView& src, const ImageView& dst, double sigma) {
    check(dai_filter_gaussian_row_f64(src.abi(), dst.abi(), sigma), "gaussianBlurRow");
}

void smooth121(const ConstImageView& src, const ImageView& dst) {
    check(dai_filter_smooth121_f32(src.abi(), dst.abi()), "smooth121");
}

void medianBlur(const ConstImageView& src, const ImageView& dst, int ksize) {
    check(dai_filter_median(src.abi(), dst.abi(), ksize), "medianBlur");
}

void pyrDown(const ConstImageView& src, const ImageView& dst) {
    check(dai_filter_pyr_down(src.abi(), dst.abi()), "pyrDown");
}

void pyrUp(const ConstImageView& src, const ImageView& dst) {
    check(dai_filter_pyr_up(src.abi(), dst.abi()), "pyrUp");
}

void morphologyEx(const ConstImageView& src, const ImageView& dst, MorphOp op, MorphShape shape, int iterations) {
    check(dai_filter_morph(src.abi(), dst.abi(), static_cast<std::int32_t>(op), static_cast<std::int32_t>(shape), iterations), "morphologyEx");
}

void sobelMagnitude(const ConstImageView& src, const ImageView& dst, int ksize) {
    check(dai_filter_sobel_magnitude(src.abi(), dst.abi(), ksize), "sobelMagnitude");
}

void boxBlur(const ImageView& image, int ksize) {
    check(dai_filter_box_f32(image.abi(), ksize), "boxBlur");
}

}  // namespace imgproc
}  // namespace dai
