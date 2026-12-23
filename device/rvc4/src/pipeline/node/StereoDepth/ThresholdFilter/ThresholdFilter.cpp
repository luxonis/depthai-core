#include "ThresholdFilter.hpp"

#include <cstdint>

#include "imgproc/Depth.hpp"

namespace dai {

ThresholdFilter::ThresholdFilter() {}

int ThresholdFilter::Init() {
    return 0;
}

ThresholdFilter::~ThresholdFilter() {}

void ThresholdFilter::process(std::shared_ptr<dai::ImgFrame>& depthFrame, int minDepth, int maxDepth) {
    if(minDepth == 0 && maxDepth == UINT16_MAX) return;
    if(maxDepth < minDepth) return;
    auto data = depthFrame->data->getData();
    const int width = static_cast<int>(depthFrame->getWidth()), height = static_cast<int>(depthFrame->getHeight());
    if(width == 0 || height == 0) return;
    imgproc::rangeMask(imgproc::ImageView::wrap(data.data(), data.size(), width, height, std::int64_t{width} * 2, imgproc::Elem::U16, 1), minDepth, maxDepth);
}

}  // namespace dai
