#include "imgproc/Warp.hpp"

#include <dai_imgproc.h>

#include <cstring>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void warpAffine(const GatherPlane* planes, std::size_t count, const Affine& m) {
    if(count == 0 || count > 4) check(DAI_ERROR_ARG, "warpAffine");
    std::array<DaiImage, 4> srcs{}, dsts{};
    std::array<double, 16> values{};
    for(std::size_t i = 0; i < count; ++i) {
        srcs[i] = *planes[i].src.abi();
        dsts[i] = *planes[i].dst.abi();
        std::memcpy(&values[4 * i], planes[i].border.data(), sizeof(double) * 4);
    }
    check(dai_warp_affine(srcs.data(), dsts.data(), static_cast<std::int32_t>(count), m.data(), values.data()), "warpAffine");
}

FixedMap warpAffineMap(Size dst, const Affine& m) {
    FixedMap map(dst);
    check(dai_warp_affine_map(m.data(), map.xy().abi(), map.frac().abi()), "warpAffineMap");
    return map;
}

FixedMap warpPerspectiveMap(Size dst, const Mat3& m) {
    FixedMap map(dst);
    check(dai_warp_perspective_map(m.values().data(), map.xy().abi(), map.frac().abi()), "warpPerspectiveMap");
    return map;
}

}  // namespace imgproc
}  // namespace dai
