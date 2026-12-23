#pragma once

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
void gaussianBlur(const ConstImageView& src, const ImageView& dst);

void gaussianBlurRow(const ConstImageView& src, const ImageView& dst, double sigma);

void smooth121(const ConstImageView& src, const ImageView& dst);

void medianBlur(const ConstImageView& src, const ImageView& dst, int ksize);

void pyrDown(const ConstImageView& src, const ImageView& dst);

void pyrUp(const ConstImageView& src, const ImageView& dst);

void sobelMagnitude(const ConstImageView& src, const ImageView& dst, int ksize);

void boxBlur(const ImageView& image, int ksize);

enum class MorphOp : int { Dilate = 1, Open = 2, Close = 3 };
enum class MorphShape : int { Rect = 0, Ellipse = 2 };

void morphologyEx(const ConstImageView& src, const ImageView& dst, MorphOp op, MorphShape shape, int iterations = 1);
}  // namespace imgproc
}  // namespace dai
