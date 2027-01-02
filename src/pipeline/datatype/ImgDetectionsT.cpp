#include "depthai/pipeline/datatype/ImgDetectionsT.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "imgproc/Arith.hpp"
    #include "imgproc/Color.hpp"
    #include "imgproc/Lut.hpp"
    #include "utility/CvMatViews.hpp"
#endif

namespace dai {

template <class DetectionT>
size_t ImgDetectionsT<DetectionT>::getSegmentationMaskWidth() const {
    return segmentationMaskWidth;
}

template <class DetectionT>
size_t ImgDetectionsT<DetectionT>::getSegmentationMaskHeight() const {
    return segmentationMaskHeight;
}

template <class DetectionT>
void ImgDetectionsT<DetectionT>::setSegmentationMask(const std::vector<std::uint8_t>& mask, size_t width, size_t height) {
    if(mask.size() != width * height) {
        throw std::runtime_error("SegmentationMask: data size does not match width*height");
    }
    auto vecMask = mask;  // Avoid mutating shared storage by moving a copy of the input into a new buffer
    setData(std::move(vecMask));
    this->segmentationMaskWidth = width;
    this->segmentationMaskHeight = height;
}

template <class DetectionT>
void ImgDetectionsT<DetectionT>::setSegmentationMask(dai::ImgFrame& frame) {
    if(frame.getType() != dai::ImgFrame::Type::GRAY8) {
        throw std::runtime_error("SegmentationMask: ImgFrame type must be GRAY8");
    }
    const size_t width = frame.getWidth();
    const size_t height = frame.getHeight();
    const size_t stride = frame.getStride();
    auto dataSpan = frame.getData();
    std::vector<std::uint8_t> vecMask;
    if(dataSpan.size() <= width * height) {
        vecMask.assign(dataSpan.begin(), dataSpan.end());
    } else {
        const size_t minSourceSize = ((height - 1) * stride) + width;
        if(dataSpan.size() < minSourceSize) {
            throw std::runtime_error("SegmentationMask: ImgFrame data size does not match width/height/stride");
        }
        vecMask.resize(width * height);
        for(size_t y = 0; y < height; y++) {
            std::copy_n(dataSpan.data() + (y * stride), width, vecMask.data() + (y * width));
        }
    }
    setData(std::move(vecMask));
    this->segmentationMaskWidth = frame.getWidth();
    this->segmentationMaskHeight = frame.getHeight();
}

template <class DetectionT>
std::optional<std::vector<std::uint8_t>> ImgDetectionsT<DetectionT>::getMaskData() const {
    const auto& d = data->getData();
    std::vector<std::uint8_t> vecMask(d.begin(), d.end());
    if(vecMask.empty()) {
        return std::nullopt;
    }
    return vecMask;
}

template <class DetectionT>
std::optional<dai::ImgFrame> ImgDetectionsT<DetectionT>::getSegmentationMask() const {
    std::optional<std::vector<std::uint8_t>> maskData = getMaskData();
    if(!maskData) {
        return std::nullopt;
    }
    dai::ImgFrame img;
    img.setWidth(segmentationMaskWidth);
    img.setHeight(segmentationMaskHeight);
    img.setType(dai::ImgFrame::Type::GRAY8);
    img.setBufferMetadataFrom(this);
    img.setData(*maskData);

    return img;
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT

template <class DetectionT>
void ImgDetectionsT<DetectionT>::setCvSegmentationMask(cv::Mat mask) {
    if(mask.type() != CV_8UC1) {
        throw std::runtime_error("SetCvSegmentationMask: Mask must be of INT8 type, got opencv type " + cv::typeToString(mask.type()) + ".");
    }
    std::vector<std::uint8_t> dataVec;
    if(!mask.isContinuous()) {
        for(int i = 0; i < mask.rows; i++) {
            dataVec.insert(dataVec.end(), mask.ptr(i), mask.ptr(i) + mask.cols * mask.elemSize());
        }
    } else {
        dataVec.insert(dataVec.begin(), mask.datastart, mask.dataend);
    }
    setData(std::move(dataVec));
    this->segmentationMaskWidth = mask.cols;
    this->segmentationMaskHeight = mask.rows;
}

namespace {
imgproc::ConstImageView segmentationMaskView(const Memory& data, size_t width, size_t height) {
    if(data.getSize() == 0) {
        return {};
    }
    const int w = static_cast<int>(width);
    const int h = static_cast<int>(height);
    if(w <= 0 || h <= 0) {
        throw std::runtime_error("Segmentation mask metadata not valid (width or height <= 0).");
    }
    const size_t requiredSize = static_cast<size_t>(w) * static_cast<size_t>(h);
    const size_t actualSize = data.getSize();
    if(actualSize != requiredSize) {
        throw std::runtime_error("Segmentation mask data size does not match the expected size, required " + std::to_string(requiredSize) + ", actual "
                                 + std::to_string(actualSize) + ".");
    }
    return imgproc::ConstImageView::wrap(data.getData().data(), actualSize, w, h, w, imgproc::Elem::U8, 1);
}

imgproc::ImageView outputView(cv::Mat& output, cv::MatAllocator* allocator, const imgproc::ConstImageView& mask) {
    if(allocator != nullptr) {
        output.allocator = allocator;
    }
    output.create(mask.height(), mask.width(), CV_8UC1);
    return utility::mutableView(output);
}
}  // namespace

template <class DetectionT>
std::optional<cv::Mat> ImgDetectionsT<DetectionT>::getCvSegmentationMask(cv::MatAllocator* allocator) {
    const imgproc::ConstImageView mask = segmentationMaskView(*data, getSegmentationMaskWidth(), getSegmentationMaskHeight());
    if(mask.empty()) {
        return std::nullopt;
    }
    cv::Mat output;
    imgproc::copy(mask, outputView(output, allocator, mask));
    return output;
}

template <class DetectionT>
std::optional<cv::Mat> ImgDetectionsT<DetectionT>::getCvSegmentationMaskByIndex(uint8_t index, cv::MatAllocator* allocator) {
    const imgproc::ConstImageView mask = segmentationMaskView(*data, getSegmentationMaskWidth(), getSegmentationMaskHeight());
    if(mask.empty()) {
        return std::nullopt;
    }
    cv::Mat indexMask;
    imgproc::compare(mask, outputView(indexMask, allocator, mask), imgproc::CmpOp::Ne, index);

    return indexMask;
}

template <class DetectionT>
std::optional<cv::Mat> ImgDetectionsT<DetectionT>::getCvSegmentationMaskByClass(uint8_t semanticClass, cv::MatAllocator* allocator) {
    const imgproc::ConstImageView mask = segmentationMaskView(*data, getSegmentationMaskWidth(), getSegmentationMaskHeight());
    if(mask.empty()) {
        return std::nullopt;
    }
    std::array<std::uint8_t, 256> table;
    table.fill(255);
    const std::size_t indexCount = std::min<std::size_t>(detections.size(), 255);
    for(std::size_t idx = 0; idx < indexCount; idx++) {
        if(detections[idx].label == semanticClass) {
            table[idx] = 0;
        }
    }
    cv::Mat classMask;
    imgproc::lut(mask, outputView(classMask, allocator, mask), table.data(), table.size());

    return classMask;
}

#endif

template class ImgDetectionsT<dai::ImgDetection>;
template class ImgDetectionsT<dai::SpatialImgDetection>;

}  // namespace dai
