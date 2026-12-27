#include "MedianFilter.hpp"

#include <stdexcept>

#include "imgproc/Filter.hpp"

namespace dai2 {

namespace {

dai::imgproc::ImageView disparityView(const dai::ImgFrame& frame) {
    auto data = frame.data->getData();
    const int width = static_cast<int>(frame.getWidth()), height = static_cast<int>(frame.getHeight());
    return dai::imgproc::ImageView::wrap(data.data(), data.size(), width, height, std::int64_t{width} * 2, dai::imgproc::Elem::U16, 1);
}

}  // namespace

MedianFilter::MedianFilter() {}

int MedianFilter::Init() {
    return 0;
}

MedianFilter::~MedianFilter() {}

void MedianFilter::process(const dai::ImgFrame& disparityFrame, dai::ImgFrame& outFrame, int medianSize) {
    if(medianSize % 2 == 0) {
        throw std::runtime_error("Median filter size must be odd");
    }
    if(medianSize > 5) {
        throw std::runtime_error("Median filter size must be <= 5");
    }

    outFrame.setMetadata(disparityFrame);
    if(disparityFrame.getWidth() == 0 || disparityFrame.getHeight() == 0) return;
    dai::imgproc::medianBlur(disparityView(disparityFrame), disparityView(outFrame), medianSize);
}

}  // namespace dai2
