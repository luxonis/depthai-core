#include "MedianFilter.hpp"

#include <algorithm>
#include <cstdint>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "pipeline/utilities/Image/Median5x5.hpp"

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

    cv::Mat disparity(disparityFrame->getHeight(), disparityFrame->getWidth(), CV_16UC1, disparityFrame->data->getData().data());
    if(medianSize == 5) {
        dai::detail::median5x5<uint16_t>(disparity, padded);
    } else {
        cv::medianBlur(disparity, disparity, medianSize);
    }
}

}  // namespace dai2
