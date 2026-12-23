#include "BrightnessFilter.hpp"

#include <cstdint>

#include "imgproc/Depth.hpp"

namespace dai {

BrightnessFilter::BrightnessFilter() {}

int BrightnessFilter::Init() {
    return 0;
}

BrightnessFilter::~BrightnessFilter() {}

void BrightnessFilter::process(const std::shared_ptr<const dai::ImgFrame>& referenceFrame,
                               std::shared_ptr<dai::ImgFrame>& disparityFrame,
                               int minBrightness,
                               int maxBrightness) {
    auto dispData = disparityFrame->data->getData();
    auto refData = referenceFrame->data->getData();

    // TODO(Szabolcs) - handle striding
    auto maxSize = dispData.size() / sizeof(uint16_t);
    if(refData.size() >= maxSize && maxSize > 0) {
        const int n = static_cast<int>(maxSize);
        imgproc::brightnessMask(imgproc::ConstImageView::wrap(refData.data(), maxSize, n, 1, n, imgproc::Elem::U8, 1),
                                imgproc::ImageView::wrap(dispData.data(), maxSize * 2, n, 1, std::int64_t{n} * 2, imgproc::Elem::U16, 1),
                                minBrightness,
                                maxBrightness);
    }
}

}  // namespace dai
