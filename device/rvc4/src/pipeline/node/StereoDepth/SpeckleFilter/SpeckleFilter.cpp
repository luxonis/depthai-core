#include "SpeckleFilter.hpp"

#include <cstdint>

namespace dai {

SpeckleFilter::SpeckleFilter() {}

int SpeckleFilter::Init() {
    return 0;
}

SpeckleFilter::~SpeckleFilter() {}

void SpeckleFilter::process(std::shared_ptr<dai::ImgFrame>& disparityFrame, int speckleRange, int maxDiff) {
    const int width = disparityFrame->getWidth();
    const int height = disparityFrame->getHeight();
    auto* disparity = reinterpret_cast<int16_t*>(disparityFrame->data->getData().data());
    speckle.run(disparity, width * sizeof(int16_t), width, height, speckleRange, maxDiff);
}

}  // namespace dai
