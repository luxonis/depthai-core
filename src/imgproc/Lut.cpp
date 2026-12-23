#include "imgproc/Lut.hpp"

#include <dai_imgproc.h>

#include <array>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void lut(const ConstImageView& src, const ImageView& dst, const std::uint8_t* table, std::size_t tableBytes) {
    check(dai_lut_u8(src.abi(), dst.abi(), table, static_cast<std::uint32_t>(tableBytes)), "lut");
}

void applyColorMap(const ConstImageView& src, const ImageView& dst, int colormap, ChannelOrder order) {
    std::array<std::uint8_t, 768> table{};
    check(dai_lut_colormap(colormap, static_cast<std::int32_t>(order), table.data()), "applyColorMap");
    check(dai_lut_u8(src.abi(), dst.abi(), table.data(), static_cast<std::uint32_t>(table.size())), "applyColorMap");
}

void DepthColorizer::colorize(const ConstImageView& depth, const ImageView& dst, float minDepth, float maxDepth, int colormap, bool useLog) {
    if(state.empty()) state.assign(dai_lut_colorize_state_bytes() / sizeof(std::uint64_t) + 1, 0);
    check(dai_lut_colorize_depth(depth.abi(), dst.abi(), minDepth, maxDepth, colormap, useLog ? 1 : 0, state.data()), "DepthColorizer::colorize");
}

}  // namespace imgproc
}  // namespace dai
