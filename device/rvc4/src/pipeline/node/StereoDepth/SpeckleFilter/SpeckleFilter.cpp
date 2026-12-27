#include "SpeckleFilter.hpp"

namespace dai {

SpeckleFilter::SpeckleFilter() {}

int SpeckleFilter::Init() {
    return 0;
}

SpeckleFilter::~SpeckleFilter() {}

void SpeckleFilter::process(std::shared_ptr<dai::ImgFrame>& disparityFrame, int speckleRange, int maxDiff) {
    auto data = disparityFrame->data->getData();
    const int width = static_cast<int>(disparityFrame->getWidth()), height = static_cast<int>(disparityFrame->getHeight());
    if(width == 0 || height == 0) return;
    imgproc::filterSpeckles(
        imgproc::ImageView::wrap(data.data(), data.size(), width, height, std::int64_t{width} * 2, imgproc::Elem::S16, 1), speckleRange, maxDiff, work);
}

}  // namespace dai
