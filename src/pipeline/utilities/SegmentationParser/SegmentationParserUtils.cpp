#include "SegmentationParserUtils.hpp"

#include <spdlog/async_logger.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include "depthai/common/TensorInfo.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "imgproc/Tensor.hpp"
#include "pipeline/datatype/SegmentationParserConfig.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {
namespace SegmentationParserUtils {

constexpr uint8_t BACKGROUND_INDEX = 255;

inline bool checkedMul(size_t a, size_t b, size_t& out) noexcept {
    if(a != 0 && b > std::numeric_limits<size_t>::max() / a) {
        return false;
    }
    out = a * b;
    return true;
}

inline bool checkedAdd(size_t a, size_t b, size_t& out) noexcept {
    if(b > std::numeric_limits<size_t>::max() - a) {
        return false;
    }
    out = a + b;
    return true;
}

inline span<const uint8_t> checkedTensorSpan(
    const dai::NNData& nnData, const dai::TensorInfo& tensorInfo, size_t dstWidth, size_t dstHeight, size_t step, size_t maxChannelIndex, size_t elemSize) {
    DAI_CHECK_V(nnData.data != nullptr, "SegmentationParser: NNData memory is null.");
    tensorInfo.validateStorageOrder();
    DAI_CHECK_V(tensorInfo.strides.size() >= tensorInfo.dims.size(),
                "SegmentationParser: Tensor strides size ({}) is smaller than dims size ({}).",
                tensorInfo.strides.size(),
                tensorInfo.dims.size());

    bool hasNonOneDim = false;
    for(const auto d : tensorInfo.dims) {
        if(d != 1) {
            hasNonOneDim = true;
            break;
        }
    }
    if(hasNonOneDim) {
        bool hasValidStride = false;
        for(size_t i = 0; i < tensorInfo.dims.size(); ++i) {
            if(tensorInfo.strides[i] > 0) {
                hasValidStride = true;
                break;
            }
        }
        DAI_CHECK_V(hasValidStride, "SegmentationParser: Tensor has no positive stride within dims bounds.");
    }

    const span<const uint8_t> nnBytes = nnData.data->getData();
    const size_t tensorOffset = static_cast<size_t>(tensorInfo.offset);
    const size_t tensorSize = tensorInfo.getTensorSize();
    DAI_CHECK_V(tensorOffset <= nnBytes.size() && tensorSize <= nnBytes.size() - tensorOffset,
                "SegmentationParser: tensor '{}' does not fit in the NNData buffer (needs {} bytes at offset {}, buffer has {})",
                tensorInfo.name,
                tensorSize,
                tensorOffset,
                nnBytes.size());

    const span<const uint8_t> tensorSpan = nnBytes.subspan(tensorOffset, tensorSize);
    if(dstWidth > 0 && dstHeight > 0 && elemSize > 0) {
        DAI_CHECK_V(tensorSpan.data() != nullptr, "SegmentationParser: NNData buffer pointer is null.");
        size_t maxH = 0;
        size_t maxW = 0;
        size_t offsetC = 0;
        size_t offsetH = 0;
        size_t offsetW = 0;
        size_t offsetCH = 0;
        size_t maxOffset = 0;
        size_t needed = 0;
        const bool ok = checkedMul(dstHeight - 1, step, maxH) && checkedMul(dstWidth - 1, step, maxW)
                        && checkedMul(tensorInfo.getChannelStride(), maxChannelIndex, offsetC) && checkedMul(tensorInfo.getHeightStride(), maxH, offsetH)
                        && checkedMul(tensorInfo.getWidthStride(), maxW, offsetW) && checkedAdd(offsetC, offsetH, offsetCH)
                        && checkedAdd(offsetCH, offsetW, maxOffset) && checkedAdd(maxOffset, elemSize, needed);
        DAI_CHECK_V(ok, "SegmentationParser: tensor '{}' strided offset overflows size_t.", tensorInfo.name);
        DAI_CHECK_V(needed <= tensorSpan.size(),
                    "SegmentationParser: tensor '{}' does not fit in the NNData buffer (needs {} bytes at offset {}, buffer has {})",
                    tensorInfo.name,
                    needed,
                    tensorOffset,
                    nnBytes.size());
    }
    return tensorSpan;
}

template <typename T>
double getQuantizedThreshold(const dai::SegmentationParserConfig& config, const dai::TensorInfo& tensorInfo) {
    if(config.confidenceThreshold < 0.0f) {
        if constexpr(std::is_floating_point_v<T>) {
            return -std::numeric_limits<double>::infinity();
        } else {
            return static_cast<double>(std::numeric_limits<T>::lowest());
        }
    }
    const double threshold = (tensorInfo.qpScale != 0.0f) ? (static_cast<double>(config.confidenceThreshold) / static_cast<double>(tensorInfo.qpScale))
                                                                + static_cast<double>(tensorInfo.qpZp)
                                                          : static_cast<double>(config.confidenceThreshold);
    if constexpr(std::is_floating_point_v<T>) {
        return threshold;
    } else {
        if(!std::isfinite(threshold)) {
            if(std::isnan(threshold) || threshold > 0.0) {
                return static_cast<double>(std::numeric_limits<T>::max());
            }
            return static_cast<double>(std::numeric_limits<T>::lowest());
        }
        const double minVal = static_cast<double>(std::numeric_limits<T>::lowest());
        const double maxVal = static_cast<double>(std::numeric_limits<T>::max());
        return static_cast<double>(static_cast<T>(std::clamp(threshold, minVal, maxVal)));
    }
}

void computeSegmentationMask(dai::SegmentationMask& outputMask,
                             const dai::NNData& nnData,
                             const dai::TensorInfo& tensorInfo,
                             const dai::SegmentationParserConfig& config,
                             const bool backgroundClass,
                             std::shared_ptr<spdlog::async_logger>& logger) {
    DAI_CHECK_V(config.stepSize > 0, "SegmentationParser: stepSize must be greater than 0.");
    const int width = tensorInfo.getWidth();
    const int height = tensorInfo.getHeight();
    const int channels = tensorInfo.getChannels();
    DAI_CHECK_V(width > 0 && height > 0 && channels > 0,
                "SegmentationParser: Invalid tensor dimensions (channels: {}, height: {}, width: {}).",
                channels,
                height,
                width);

    const size_t step = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = static_cast<size_t>(width) / step;
    const size_t dstHeight = static_cast<size_t>(height) / step;
    size_t totalPixels = 0;
    DAI_CHECK_V(checkedMul(dstWidth, dstHeight, totalPixels), "SegmentationParser: Output mask dimensions overflow.");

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
            threshold = (config.confidenceThreshold < 0.0f) ? -std::numeric_limits<double>::infinity() : static_cast<double>(config.confidenceThreshold);
            break;
        case dai::TensorInfo::DataType::FP64:
            elem = imgproc::Elem::F64;
            threshold = getQuantizedThreshold<double>(config, tensorInfo);
            break;
        default: {
            span<std::uint8_t> dstData = outputMask.prepareMask(dstWidth, dstHeight);
            if(logger) logger->error("Unsupported data type for segmentation parsing: {}", static_cast<int>(tensorInfo.dataType));
            std::fill(dstData.begin(), dstData.end(), BACKGROUND_INDEX);
            return;
        }
    }

    const span<const uint8_t> tensorSpan =
        checkedTensorSpan(nnData, tensorInfo, dstWidth, dstHeight, step, static_cast<size_t>(channels - 1), imgproc::elemSize(elem));
    span<std::uint8_t> dstData = outputMask.prepareMask(dstWidth, dstHeight);
    if(dstData.empty()) return;

    const imgproc::TensorStrides strides{
        tensorInfo.getChannelStride(), dstHeight > 1 ? tensorInfo.getHeightStride() * step : 0, dstWidth > 1 ? tensorInfo.getWidthStride() * step : 0};
    const auto dst = imgproc::ImageView::wrap(
        dstData.data(), dstData.size(), static_cast<int>(dstWidth), static_cast<int>(dstHeight), static_cast<std::int64_t>(dstWidth), imgproc::Elem::U8, 1);
    imgproc::tensorArgmax(tensorSpan.data(), tensorSpan.size(), elem, channels, strides, threshold, backgroundClass, dst);
}

void copySingleLayerMaskData(dai::SegmentationMask& outputMask,
                             const dai::NNData& nnData,
                             const dai::TensorInfo& tensorInfo,
                             const dai::SegmentationParserConfig& config,
                             std::shared_ptr<spdlog::async_logger>& logger) {
    if(logger) logger->trace("Parsing single layer segmentation mask.");
    DAI_CHECK_V(config.stepSize > 0, "SegmentationParser: stepSize must be greater than 0.");
    const int width = tensorInfo.getWidth();
    const int height = tensorInfo.getHeight();
    DAI_CHECK_V(width > 0 && height > 0, "SegmentationParser: Invalid single-layer tensor dimensions (height: {}, width: {}).", height, width);

    const size_t stepSize = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = static_cast<size_t>(width) / stepSize;
    const size_t dstHeight = static_cast<size_t>(height) / stepSize;
    size_t totalPixels = 0;
    DAI_CHECK_V(checkedMul(dstWidth, dstHeight, totalPixels), "SegmentationParser: Output mask dimensions overflow.");

    const span<const uint8_t> tensorSpan = checkedTensorSpan(nnData, tensorInfo, dstWidth, dstHeight, stepSize, 0, sizeof(int32_t));
    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    span<uint8_t> dst = outputMask.prepareMask(dstWidth, dstHeight);
    const uint8_t* tensorBase = tensorSpan.data();

    for(size_t outY = 0; outY < dstHeight; ++outY) {
        const size_t h = outY * stepSize;
        const size_t rowBase = strideH * h;
        for(size_t outX = 0; outX < dstWidth; ++outX) {
            const size_t w = outX * stepSize;
            const size_t idx = rowBase + (strideW * w);
            int32_t v;
            std::memcpy(&v, tensorBase + idx, sizeof(v));
            v = std::clamp(v, 0, 255);
            dst[(outY * dstWidth) + outX] = static_cast<uint8_t>(v);
        }
    }
}

}  // namespace SegmentationParserUtils
}  // namespace utilities
}  // namespace dai
