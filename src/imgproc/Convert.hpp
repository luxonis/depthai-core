#pragma once

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class ChannelSwap : int { None = 0, Reverse = 1 };

void convertScale(const ConstImageView& src, const ImageView& dst, double alpha = 1.0, double beta = 0.0, ChannelSwap swap = ChannelSwap::None);
}  // namespace imgproc
}  // namespace dai
