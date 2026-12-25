#include "MedianFilter.hpp"

#include <cstdint>
#include <cstring>
#include <stdexcept>

#include "Median16.hpp"

namespace dai2 {

MedianFilter::MedianFilter() {}

int MedianFilter::Init() {
    return 0;
}

MedianFilter::~MedianFilter() {}

void MedianFilter::process(std::shared_ptr<dai::ImgFrame>& disparityFrame, int medianSize) {
    if(medianSize % 2 == 0) {
        throw std::runtime_error("Median filter size must be odd");
    }
    if(medianSize > 5) {
        throw std::runtime_error("Median filter size must be <= 5");
    }

    const int width = disparityFrame->getWidth(), height = disparityFrame->getHeight();
    auto* disparity = reinterpret_cast<uint16_t*>(disparityFrame->data->getData().data());
    const int64_t step = width * sizeof(uint16_t);
    filtered.resize(static_cast<size_t>(width) * height);

    const dai::gate::median16::Img16 source{disparity, step, width, height};
    const auto median = medianSize == 3 ? dai::gate::median16::median3x3 : dai::gate::median16::median5x5;
    median(source, filtered.data(), step, 0, height);

    std::memcpy(disparity, filtered.data(), filtered.size() * sizeof(uint16_t));
}

}  // namespace dai2
