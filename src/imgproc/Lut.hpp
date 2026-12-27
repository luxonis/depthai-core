#pragma once

#include <cstdint>
#include <vector>

#include "imgproc/Color.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
void lut(const ConstImageView& src, const ImageView& dst, const std::uint8_t* table, std::size_t tableBytes);

void applyColorMap(const ConstImageView& src, const ImageView& dst, int colormap, ChannelOrder order = ChannelOrder::BGR);

class DepthColorizer {
   public:
    void colorize(const ConstImageView& depth, const ImageView& dst, float minDepth, float maxDepth, int colormap, bool useLog);

   private:
    std::vector<std::uint64_t> state;
};
}  // namespace imgproc
}  // namespace dai
