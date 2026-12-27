#pragma once

#include <array>
#include <cstdint>

#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class CmpOp : int { Eq = 0, Gt = 1, Ge = 2, Lt = 3, Le = 4, Ne = 5 };
enum class BitwiseOp : int { And = 0, Or = 1 };
enum class FloatOp : int { Add = 0, Mul = 1, Div = 2, Min = 3 };

void compare(const ConstImageView& src, const ImageView& dst, CmpOp op, double value);
void neuralMask(const ImageView& disparity, const ConstImageView& confidence, const ConstImageView& edge, float confidenceMin, float edgeMax);
void neuralOutputs(const ImageView& disparity,
                   const ConstImageView& confidence,
                   const ConstImageView& edge,
                   const ImageView& disparity16,
                   const ImageView& confidence8,
                   const ImageView& edge8,
                   bool mask,
                   float confidenceMin = 0,
                   float edgeMax = 0);

void copyMakeBorder(const ConstImageView& src, const ImageView& dst, int top, int left, Border border);

void bitwise(const ConstImageView& a, const ConstImageView& b, const ImageView& dst, BitwiseOp op);
void bitwiseNot(const ConstImageView& src, const ImageView& dst);
void setTo(const ImageView& dst, const std::array<double, 4>& value, const ConstImageView& mask = {});
void copyTo(const ConstImageView& src, const ImageView& dst, const ConstImageView& mask);
std::uint64_t countNonZero(const ConstImageView& src);
void reduceMaxRows(const ConstImageView& src, const ImageView& dst);
void patchNaNs(const ImageView& img, double value = 0);

void floatOp(const ConstImageView& a, const ConstImageView& b, const ImageView& dst, FloatOp op);
void floatOp(const ImageView& img, FloatOp op, double value);
void gainU8(const ImageView& img, const std::array<double, 4>& gain);
void accumulateProduct(const ConstImageView& a, const ConstImageView& b, const ImageView& dst);
}  // namespace imgproc
}  // namespace dai
