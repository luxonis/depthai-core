#include "DecimationFilter.hpp"

#include <cstdint>

#include "imgproc/Depth.hpp"

namespace dai {

DecimationFilter::DecimationFilter() {}

int DecimationFilter::Init(int decimationFactor, DecimationMode mode) {
    params.decimationFactor = decimationFactor;
    params.decimationMode = mode;

    return 0;
}

DecimationFilter::~DecimationFilter() {}

void DecimationFilter::process(std::shared_ptr<dai::ImgFrame>& fb, std::shared_ptr<dai::ImgFrame>& destFb) {
    auto src = fb->data->getData();
    auto dst = destFb->data->getData();
    const int width = static_cast<int>(fb->getWidth()), height = static_cast<int>(fb->getHeight());
    const int destWidth = static_cast<int>(destFb->getWidth()), destHeight = static_cast<int>(destFb->getHeight());
    if(destWidth == 0 || destHeight == 0) return;
    const auto mode = params.decimationMode == PIXEL_SKIPPING    ? imgproc::DecimationMode::Skip
                      : params.decimationMode == NON_ZERO_MEDIAN ? imgproc::DecimationMode::NonZeroMedian
                                                                 : imgproc::DecimationMode::NonZeroMean;
    imgproc::decimate(imgproc::ConstImageView::wrap(src.data(), src.size(), width, height, std::int64_t{width} * 2, imgproc::Elem::U16, 1),
                      imgproc::ImageView::wrap(dst.data(), dst.size(), destWidth, destHeight, std::int64_t{destWidth} * 2, imgproc::Elem::U16, 1),
                      params.decimationFactor,
                      mode);
}

}  // namespace dai
