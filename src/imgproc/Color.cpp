#include "imgproc/Color.hpp"

#include <dai_imgproc.h>

#include <array>
#include <stdexcept>
#include <string>
#include <utility>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

namespace {

constexpr int maxPlanes = 4;
constexpr std::array<int, 4> identity{0, 1, 2, 3};

template <typename View>
std::array<DaiImage, maxPlanes> abiArray(const View* views, int count, const char* name) {
    if(count < 1 || count > maxPlanes) throw std::runtime_error(std::string(name) + ": 1 to 4 planes");
    std::array<DaiImage, maxPlanes> out{};
    for(int i = 0; i < count; ++i) out[static_cast<std::size_t>(i)] = *views[i].abi();
    return out;
}

void move(const DaiImage* src, int srcCount, const DaiImage* dst, int dstCount, const int* map, const char* name) {
    check(dai_color_move(src, srcCount, dst, dstCount, map), name);
}

void move(const ConstImageView& src, const ImageView& dst, std::initializer_list<int> map, const char* name) {
    move(src.abi(), 1, dst.abi(), 1, map.begin(), name);
}

void requireChannels(bool ok, const char* name) {
    if(!ok) throw std::runtime_error(std::string(name) + ": wrong channel count");
}

struct AbiViews {
    std::array<DaiImage, 3> view{};
    int count = 0;
    int flags = 0;
};

template <typename View>
AbiViews abiViews(std::initializer_list<View> views, ChannelOrder order, const char* name) {
    if(views.size() != 1 && views.size() != 3) throw std::runtime_error(std::string(name) + ": one or three planes");
    AbiViews out;
    out.count = static_cast<int>(views.size());
    for(std::size_t i = 0; i < views.size(); ++i) out.view[i] = *views.begin()[i].abi();
    if(order == ChannelOrder::RGB) {
        if(out.count == 3) std::swap(out.view[0], out.view[2]);
        out.flags = 2;
    }
    return out;
}

}  // namespace

void yuv420spToBgr(const ConstImageView& y, const ConstImageView& uv, std::initializer_list<ImageView> dst, ChromaOrder chroma, ChannelOrder order) {
    const auto o = abiViews(dst, order, "yuv420spToBgr");
    check(dai_color_yuv420_to_bgr(y.abi(), uv.abi(), nullptr, o.view.data(), o.count, o.flags | static_cast<int>(chroma)), "yuv420spToBgr");
}

void yuv420spFullRangeToBgr(const ConstImageView& y, const ConstImageView& uv, const ImageView& dst, ChannelOrder order) {
    check(dai_color_yuv420sp_full_to_bgr(y.abi(), uv.abi(), dst.abi(), order == ChannelOrder::RGB ? 2 : 0), "yuv420spFullRangeToBgr");
}

void yuv420pToBgr(const ConstImageView& y, const ConstImageView& u, const ConstImageView& v, std::initializer_list<ImageView> dst, ChannelOrder order) {
    const auto o = abiViews(dst, order, "yuv420pToBgr");
    check(dai_color_yuv420_to_bgr(y.abi(), u.abi(), v.abi(), o.view.data(), o.count, o.flags), "yuv420pToBgr");
}

void yuyvToBgr(const ConstImageView& src, std::initializer_list<ImageView> dst, ChannelOrder order) {
    const auto o = abiViews(dst, order, "yuyvToBgr");
    check(dai_color_yuyv_to_bgr(src.abi(), o.view.data(), o.count, o.flags), "yuyvToBgr");
}

void bgrToYuv420sp(std::initializer_list<ConstImageView> src, const ImageView& y, const ImageView& uv, ChromaOrder chroma, ChannelOrder order) {
    const auto s = abiViews(src, order, "bgrToYuv420sp");
    check(dai_color_bgr_to_yuv420(s.view.data(), s.count, y.abi(), uv.abi(), nullptr, s.flags | static_cast<int>(chroma)), "bgrToYuv420sp");
}

void bgrToYuv420p(std::initializer_list<ConstImageView> src, const ImageView& y, const ImageView& u, const ImageView& v, ChannelOrder order) {
    const auto s = abiViews(src, order, "bgrToYuv420p");
    check(dai_color_bgr_to_yuv420(s.view.data(), s.count, y.abi(), u.abi(), v.abi(), s.flags), "bgrToYuv420p");
}

void bgrToYuyv(const ConstImageView& src, const ImageView& dst) {
    check(dai_color_bgr_to_yuyv(src.abi(), dst.abi()), "bgrToYuyv");
}

void bgrToGray(const ConstImageView& src, const ImageView& dst, ChannelOrder order) {
    check(dai_color_bgr_to_gray(src.abi(), 1, dst.abi(), order == ChannelOrder::RGB ? 2 : 0), "bgrToGray");
}

void planarToGray(const ConstImageView& c0, const ConstImageView& c1, const ConstImageView& c2, const ImageView& dst, ChannelOrder order) {
    const std::array<DaiImage, 3> bgr =
        order == ChannelOrder::RGB ? std::array<DaiImage, 3>{*c2.abi(), *c1.abi(), *c0.abi()} : std::array<DaiImage, 3>{*c0.abi(), *c1.abi(), *c2.abi()};
    check(dai_color_bgr_to_gray(bgr.data(), 3, dst.abi(), 0), "planarToGray");
}

void moveChannels(const ConstImageView* src, int srcCount, const ImageView* dst, int dstCount, const int* map) {
    const auto s = abiArray(src, srcCount, "moveChannels");
    const auto d = abiArray(dst, dstCount, "moveChannels");
    move(s.data(), srcCount, d.data(), dstCount, map, "moveChannels");
}

void copy(const ConstImageView& src, const ImageView& dst) {
    requireChannels(src.channels() == dst.channels(), "copy");
    move(src.abi(), 1, dst.abi(), 1, identity.data(), "copy");
}

void flipVertical(const ConstImageView& src, const ImageView& dst) {
    requireChannels(src.channels() == dst.channels(), "flipVertical");
    DaiImage flipped = *dst.abi();
    flipped.data += static_cast<std::int64_t>(flipped.height - 1) * flipped.stride;
    flipped.stride = -flipped.stride;
    move(src.abi(), 1, &flipped, 1, identity.data(), "flipVertical");
}

void swapRb(const ConstImageView& src, const ImageView& dst) {
    requireChannels(src.channels() == 3 && dst.channels() == 3, "swapRb");
    move(src, dst, {2, 1, 0}, "swapRb");
}

void split(const ConstImageView& src, std::initializer_list<ImageView> dst) {
    requireChannels(static_cast<int>(dst.size()) == src.channels(), "split");
    for(const auto& d : dst) requireChannels(d.channels() == 1, "split");
    const auto d = abiArray(dst.begin(), static_cast<int>(dst.size()), "split");
    move(src.abi(), 1, d.data(), static_cast<int>(dst.size()), identity.data(), "split");
}

void merge(std::initializer_list<ConstImageView> src, const ImageView& dst) {
    requireChannels(static_cast<int>(src.size()) == dst.channels(), "merge");
    for(const auto& v : src) requireChannels(v.channels() == 1, "merge");
    const auto s = abiArray(src.begin(), static_cast<int>(src.size()), "merge");
    move(s.data(), static_cast<int>(src.size()), dst.abi(), 1, identity.data(), "merge");
}

void dropAlpha(const ConstImageView& src, const ImageView& dst) {
    requireChannels(src.channels() == 4 && dst.channels() == 3, "dropAlpha");
    move(src, dst, {0, 1, 2}, "dropAlpha");
}

void grayToBgr(const ConstImageView& src, const ImageView& dst) {
    requireChannels(src.channels() == 1 && dst.channels() == 3, "grayToBgr");
    move(src, dst, {0, 0, 0}, "grayToBgr");
}

}  // namespace imgproc
}  // namespace dai
