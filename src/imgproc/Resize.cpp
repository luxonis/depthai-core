#include "imgproc/Resize.hpp"

#include <dai_imgproc.h>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void ResizePlan::build(
    Size srcSize, Size dstSize, double scaleX, double scaleY, double startX, double startY, Elem elemType, int channelCount, Interp interpolation) {
    if(!words.empty() && src == srcSize && asked == dstSize && fx == scaleX && fy == scaleY && ox == startX && oy == startY && elem == elemType
       && channels == channelCount && interp == interpolation)
        return;
    words.clear();
    std::uint32_t n = 0;
    std::int32_t size[2] = {0, 0};
    const auto e = static_cast<std::int32_t>(elemType);
    const auto i = static_cast<std::int32_t>(interpolation);
    check(dai_resize_plan_words(srcSize.width, srcSize.height, dstSize.width, dstSize.height, scaleX, scaleY, startX, startY, e, channelCount, i, &n, size),
          "ResizePlan");
    std::vector<std::uint32_t> w(n);
    check(dai_resize_plan_init(w.data(), n, srcSize.width, srcSize.height, dstSize.width, dstSize.height, scaleX, scaleY, startX, startY, e, channelCount, i),
          "ResizePlan");
    words = std::move(w);
    src = srcSize;
    asked = dstSize;
    dst = {size[0], size[1]};
    fx = scaleX;
    fy = scaleY;
    ox = startX;
    oy = startY;
    elem = elemType;
    channels = channelCount;
    interp = interpolation;
}

void ResizePlan::prepare(Size srcSize, Size dstSize, Elem elemType, int channelCount, Interp interpolation) {
    build(srcSize, dstSize, 0, 0, 0, 0, elemType, channelCount, interpolation);
}

void ResizePlan::prepare(Size srcSize, double scaleX, double scaleY, Elem elemType, int channelCount, Interp interpolation) {
    build(srcSize, {}, scaleX, scaleY, 0, 0, elemType, channelCount, interpolation);
}

void ResizePlan::prepare(Size srcSize, Size dstSize, double scaleX, double scaleY, double startX, double startY, Elem elemType, int channelCount) {
    build(srcSize, dstSize, scaleX, scaleY, startX, startY, elemType, channelCount, Interp::Linear);
}

void resize(const ConstImageView& src, const ImageView& dst, Interp interp) {
    ResizePlan plan;
    plan.prepare(src.size(), dst.size(), src.elem(), src.channels(), interp);
    resize(plan, src, dst);
}

void resize(const ResizePlan& plan, const ConstImageView& src, const ImageView& dst) {
    check(dai_resize_run(plan.data(), plan.size(), src.abi(), dst.abi()), "resize");
}

void paintMask(const ResizePlan& plan, const ConstImageView& prob, const ImageView& mask, std::uint8_t unassigned, std::uint8_t value) {
    check(dai_resize_mask_paint(plan.data(), plan.size(), prob.abi(), mask.abi(), unassigned, value), "paintMask");
}

}  // namespace imgproc
}  // namespace dai
