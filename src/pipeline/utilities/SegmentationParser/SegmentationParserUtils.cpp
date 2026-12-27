#include "SegmentationParserUtils.hpp"

#include <spdlog/async_logger.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "depthai/common/TensorInfo.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "imgproc/Tensor.hpp"
#include "pipeline/datatype/SegmentationParserConfig.hpp"

namespace dai {
namespace utilities {
namespace SegmentationParserUtils {

constexpr uint8_t BACKGROUND_INDEX = 255;

template <typename T>
double getQuantizedThreshold(const dai::SegmentationParserConfig& config, const dai::TensorInfo& tensorInfo) {
    if(config.confidenceThreshold < 0) {
        return tensorInfo.dataType == dai::TensorInfo::DataType::I8 ? static_cast<T>(-128) : static_cast<T>(0);
    }
    return static_cast<T>((config.confidenceThreshold / tensorInfo.qpScale) + tensorInfo.qpZp);
}

void computeSegmentationMask(dai::SegmentationMask& outputMask,
                             const dai::NNData& nnData,
                             const dai::TensorInfo& tensorInfo,
                             const dai::SegmentationParserConfig& config,
                             const bool backgroundClass,
                             std::shared_ptr<spdlog::async_logger>& logger) {
    const size_t dstWidth = static_cast<size_t>(tensorInfo.getWidth() / config.stepSize);
    const size_t dstHeight = static_cast<size_t>(tensorInfo.getHeight() / config.stepSize);
    span<std::uint8_t> dstData = outputMask.prepareMask(dstWidth, dstHeight);

    imgproc::Elem elem = imgproc::Elem::U8;
    double threshold = 0.0;
    switch(tensorInfo.dataType) {
        case dai::TensorInfo::DataType::I8:
            elem = imgproc::Elem::S8;
            threshold = getQuantizedThreshold<int8_t>(config, tensorInfo);
            break;
        case dai::TensorInfo::DataType::U8F:
            elem = imgproc::Elem::U8;
            threshold = getQuantizedThreshold<uint8_t>(config, tensorInfo);
            break;
        case dai::TensorInfo::DataType::U16F:
            elem = imgproc::Elem::U16;
            threshold = getQuantizedThreshold<uint16_t>(config, tensorInfo);
            break;
        case dai::TensorInfo::DataType::INT:
            elem = imgproc::Elem::S32;
            threshold = getQuantizedThreshold<int32_t>(config, tensorInfo);
            break;
        case dai::TensorInfo::DataType::FP32:
            elem = imgproc::Elem::F32;
            threshold = getQuantizedThreshold<float>(config, tensorInfo);
            break;
        case dai::TensorInfo::DataType::FP16:
            elem = imgproc::Elem::F16;
            threshold = (config.confidenceThreshold < 0.0f) ? -std::numeric_limits<float>::infinity() : config.confidenceThreshold;
            break;
        case dai::TensorInfo::DataType::FP64:
            elem = imgproc::Elem::F64;
            threshold = getQuantizedThreshold<double_t>(config, tensorInfo);
            break;
        default:
            logger->error("Unsupported data type for segmentation parsing: {}", static_cast<int>(tensorInfo.dataType));
            std::fill(dstData.begin(), dstData.end(), BACKGROUND_INDEX);
            return;
    }
    if(dstData.empty()) return;

    const span<const uint8_t> bytes = nnData.data->getData();
    if(tensorInfo.offset > bytes.size()) {
        throw std::runtime_error("SegmentationParser: tensor '" + tensorInfo.name + "' offset " + std::to_string(tensorInfo.offset)
                                 + " is outside the NNData buffer of " + std::to_string(bytes.size()) + " bytes");
    }
    const size_t step = config.stepSize;
    const size_t channels = tensorInfo.getChannels();
    const imgproc::TensorStrides strides{tensorInfo.getChannelStride(), tensorInfo.getHeightStride() * step, tensorInfo.getWidthStride() * step};
    const std::uint64_t available = bytes.size() - tensorInfo.offset;
    std::uint64_t needed = imgproc::elemSize(elem);
    bool fits = channels > 0 && needed <= available;
    const std::array<std::pair<std::uint64_t, std::uint64_t>, 3> extents{
        {{channels > 0 ? channels - 1 : 0, strides.channel}, {dstHeight - 1, strides.row}, {dstWidth - 1, strides.column}}};
    for(const auto& [count, stride] : extents) {
        if(count > 0 && stride > (std::numeric_limits<std::uint64_t>::max() - needed) / count) {
            fits = false;
            needed = 0;
            break;
        }
        needed += count * stride;
    }
    if(!fits || needed > available) {
        const std::string detail = needed > 0 ? std::to_string(needed) : "more than " + std::to_string(available);
        throw std::runtime_error("SegmentationParser: tensor '" + tensorInfo.name + "' does not fit in the NNData buffer (needs " + detail + " bytes at offset "
                                 + std::to_string(tensorInfo.offset) + ", buffer has " + std::to_string(bytes.size()) + ")");
    }
    const auto dst = imgproc::ImageView::wrap(
        dstData.data(), dstData.size(), static_cast<int>(dstWidth), static_cast<int>(dstHeight), static_cast<std::int64_t>(dstWidth), imgproc::Elem::U8, 1);
    imgproc::tensorArgmax(bytes.data() + tensorInfo.offset, bytes.size() - tensorInfo.offset, elem, channels, strides, threshold, backgroundClass, dst);
}

void copySingleLayerMaskData(dai::SegmentationMask& outputMask,
                             dai::NNData& nnData,
                             dai::TensorInfo& tensorInfo,
                             dai::SegmentationParserConfig& config,
                             std::shared_ptr<spdlog::async_logger>& logger) {
    logger->trace("Parsing single layer segmentation mask.");
    const size_t stepSize = static_cast<size_t>(config.stepSize);
    const size_t maskWidth = static_cast<size_t>(tensorInfo.getWidth());
    const size_t maskHeight = static_cast<size_t>(tensorInfo.getHeight());
    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    const int dstWidth = static_cast<int>(maskWidth / stepSize);
    const int dstHeight = static_cast<int>(maskHeight / stepSize);
    span<uint8_t> dst = outputMask.prepareMask(dstWidth, dstHeight);

    const auto srcBytes = nnData.data->getData();
    const std::uint64_t lastRow = std::uint64_t(std::max(dstHeight, 1) - 1) * stepSize * strideH;
    const std::uint64_t lastColumn = std::uint64_t(std::max(dstWidth, 1) - 1) * stepSize * strideW;
    const std::uint64_t available = tensorInfo.offset <= srcBytes.size() ? srcBytes.size() - tensorInfo.offset : 0;
    if(tensorInfo.offset > srcBytes.size() || lastRow > available || lastColumn > available || lastRow + lastColumn + sizeof(int32_t) > available) {
        const std::uint64_t needed = lastRow + lastColumn + sizeof(int32_t);
        throw std::runtime_error("SegmentationParser: tensor '" + tensorInfo.name + "' does not fit in the NNData buffer (needs " + std::to_string(needed)
                                 + " bytes at offset " + std::to_string(tensorInfo.offset) + ", buffer has " + std::to_string(srcBytes.size()) + ")");
    }
    const uint8_t* tensorBase = srcBytes.data() + tensorInfo.offset;

    int outY = 0;
    for(size_t h = 0; outY < dstHeight; h += stepSize, ++outY) {
        const size_t rowBase = strideH * h;
        int outX = 0;
        for(size_t w = 0; outX < dstWidth; w += stepSize, ++outX) {
            const size_t idx = rowBase + (strideW * w);
            int32_t v;
            std::memcpy(&v, tensorBase + idx, sizeof(v));
            v = std::max(v, 0);
            v = std::min(v, 255);
            dst[(outY * dstWidth) + outX] = static_cast<uint8_t>(v);
        }
    }
}

}  // namespace SegmentationParserUtils
}  // namespace utilities
}  // namespace dai
