#include "imgproc/Arith.hpp"

#include <dai_imgproc.h>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

namespace {
const DaiImage* orNull(const ConstImageView& v) {
    return v.empty() ? nullptr : v.abi();
}
}  // namespace

void compare(const ConstImageView& src, const ImageView& dst, CmpOp op, double value) {
    check(dai_arith_compare(src.abi(), dst.abi(), static_cast<std::int32_t>(op), value), "compare");
}

void neuralMask(const ImageView& disparity, const ConstImageView& confidence, const ConstImageView& edge, float confidenceMin, float edgeMax) {
    check(dai_arith_neural_mask(disparity.abi(), confidence.abi(), edge.abi(), confidenceMin, edgeMax), "neuralMask");
}

void neuralOutputs(const ImageView& disparity,
                   const ConstImageView& confidence,
                   const ConstImageView& edge,
                   const ImageView& disparity16,
                   const ImageView& confidence8,
                   const ImageView& edge8,
                   bool mask,
                   float confidenceMin,
                   float edgeMax) {
    check(dai_arith_neural_outputs(
              disparity.abi(), confidence.abi(), edge.abi(), disparity16.abi(), confidence8.abi(), edge8.abi(), confidenceMin, edgeMax, mask ? 1 : 0),
          "neuralOutputs");
}

void copyMakeBorder(const ConstImageView& src, const ImageView& dst, int top, int left, Border border) {
    check(dai_arith_copy_make_border(src.abi(), dst.abi(), top, left, static_cast<std::int32_t>(border)), "copyMakeBorder");
}

void bitwise(const ConstImageView& a, const ConstImageView& b, const ImageView& dst, BitwiseOp op) {
    check(dai_arith_bitwise(a.abi(), b.abi(), dst.abi(), static_cast<std::int32_t>(op)), "bitwise");
}

void bitwiseNot(const ConstImageView& src, const ImageView& dst) {
    check(dai_arith_bitwise(src.abi(), nullptr, dst.abi(), 3), "bitwiseNot");
}

void setTo(const ImageView& dst, const std::array<double, 4>& value, const ConstImageView& mask) {
    check(dai_arith_set(dst.abi(), value.data(), orNull(mask)), "setTo");
}

void copyTo(const ConstImageView& src, const ImageView& dst, const ConstImageView& mask) {
    check(dai_arith_copy_masked(src.abi(), dst.abi(), mask.abi()), "copyTo");
}

std::uint64_t countNonZero(const ConstImageView& src) {
    std::uint64_t n = 0;
    check(dai_arith_count_nonzero(src.abi(), &n), "countNonZero");
    return n;
}

void reduceMaxRows(const ConstImageView& src, const ImageView& dst) {
    check(dai_arith_reduce_max_rows(src.abi(), dst.abi()), "reduceMaxRows");
}

void patchNaNs(const ImageView& img, double value) {
    check(dai_arith_patch_nans(img.abi(), value), "patchNaNs");
}

void floatOp(const ConstImageView& a, const ConstImageView& b, const ImageView& dst, FloatOp op) {
    check(dai_arith_f32(a.abi(), b.abi(), dst.abi(), static_cast<std::int32_t>(op)), "floatOp");
}

void floatOp(const ImageView& img, FloatOp op, double value) {
    check(dai_arith_f32_scalar(img.abi(), static_cast<std::int32_t>(op), value), "floatOp");
}

void gainU8(const ImageView& img, const std::array<double, 4>& gain) {
    check(dai_arith_gain_u8(img.abi(), gain.data()), "gainU8");
}

void accumulateProduct(const ConstImageView& a, const ConstImageView& b, const ImageView& dst) {
    check(dai_arith_accumulate_product(a.abi(), b.abi(), dst.abi()), "accumulateProduct");
}

}  // namespace imgproc
}  // namespace dai
