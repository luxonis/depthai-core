#include "SegmentationParserUtils.hpp"

#include <fp16/fp16.h>
#include <spdlog/async_logger.h>
#include <sys/types.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <type_traits>
#include <vector>

#include "depthai/common/TensorInfo.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "pipeline/datatype/SegmentationParserConfig.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {
namespace SegmentationParserUtils {

constexpr uint8_t BACKGROUND_INDEX = 255;

inline size_t calcOutputDim(size_t dim, size_t step) {
    return dim == 0 ? 0 : ((dim - 1) / step) + 1;
}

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
                "SegmentationParser: Tensor bounds (offset {} + size {}) exceed NNData buffer size ({}).",
                tensorOffset,
                tensorSize,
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
        const bool ok = checkedMul(dstHeight - 1, step, maxH) && checkedMul(dstWidth - 1, step, maxW)
                        && checkedMul(tensorInfo.getChannelStride(), maxChannelIndex, offsetC) && checkedMul(tensorInfo.getHeightStride(), maxH, offsetH)
                        && checkedMul(tensorInfo.getWidthStride(), maxW, offsetW) && checkedAdd(offsetC, offsetH, offsetCH)
                        && checkedAdd(offsetCH, offsetW, maxOffset);
        DAI_CHECK_V(ok, "SegmentationParser: Strided tensor offset overflows size_t.");
        DAI_CHECK_V(maxOffset <= tensorSpan.size() && elemSize <= tensorSpan.size() - maxOffset,
                    "SegmentationParser: Strided tensor access (offset {} + element size {}) exceeds tensor size ({}).",
                    maxOffset,
                    elemSize,
                    tensorSpan.size());
    }
    return tensorSpan;
}

template <typename T>
inline T loadT(const uint8_t* p) noexcept {
    static_assert(std::is_trivially_copyable_v<T>, "Segmentation type must be trivially copyable");
    T v;
    std::memcpy(&v, p, sizeof(T));
    return v;
}

template <typename T>
T getQuantizedThreshold(const dai::SegmentationParserConfig& config, const dai::TensorInfo& tensorInfo) {
    if(config.confidenceThreshold < 0.0f) {
        if constexpr(std::is_floating_point_v<T>) {
            return -std::numeric_limits<T>::infinity();
        } else {
            return std::numeric_limits<T>::lowest();
        }
    }
    const double threshold = (tensorInfo.qpScale != 0.0f) ? (static_cast<double>(config.confidenceThreshold) / static_cast<double>(tensorInfo.qpScale))
                                                                + static_cast<double>(tensorInfo.qpZp)
                                                          : static_cast<double>(config.confidenceThreshold);
    if constexpr(std::is_floating_point_v<T>) {
        return static_cast<T>(threshold);
    } else {
        if(!std::isfinite(threshold)) {
            if(std::isnan(threshold) || threshold > 0.0) {
                return std::numeric_limits<T>::max();
            }
            return std::numeric_limits<T>::lowest();
        }
        const double minVal = static_cast<double>(std::numeric_limits<T>::lowest());
        const double maxVal = static_cast<double>(std::numeric_limits<T>::max());
        return static_cast<T>(std::clamp(threshold, minVal, maxVal));
    }
}

template <typename T, bool backgroundClass>
void parseNHWCTensor(span<uint8_t> dst, const span<const uint8_t> tensorBase, const dai::TensorInfo& tensorInfo, const dai::SegmentationParserConfig& config) {
    const uint8_t* tensorPtr = tensorBase.data();
    const int channels = tensorInfo.getChannels();
    const size_t width = static_cast<size_t>(tensorInfo.getWidth());
    const size_t height = static_cast<size_t>(tensorInfo.getHeight());

    const size_t strideC = tensorInfo.getChannelStride();
    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    const size_t step = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = calcOutputDim(width, step);
    const size_t dstHeight = calcOutputDim(height, step);

    uint8_t bestClass = BACKGROUND_INDEX;
    const T quantizedThreshold = getQuantizedThreshold<T>(config, tensorInfo);
    T bestVal = quantizedThreshold;
    const int cStart = backgroundClass ? 1 : 0;

    for(size_t outY = 0; outY < dstHeight; ++outY) {
        const size_t h = outY * step;
        const size_t rowBase = strideH * h;
        const size_t rowOffset = outY * dstWidth;

        for(size_t outX = 0; outX < dstWidth; ++outX) {
            const size_t w = outX * step;
            const size_t pixelBase = rowBase + (strideW * w);
            bestClass = BACKGROUND_INDEX;
            if constexpr(backgroundClass) {
                bestVal = std::max(loadT<T>(tensorPtr + pixelBase), quantizedThreshold);
            } else {
                bestVal = quantizedThreshold;
            }

            for(int c = cStart; c < channels; ++c) {
                const size_t idx = pixelBase + (strideC * static_cast<size_t>(c));
                const T v = loadT<T>(tensorPtr + idx);
                if(v > bestVal) {
                    bestVal = v;
                    bestClass = static_cast<uint8_t>(c);
                }
            }
            dst[rowOffset + outX] = bestClass;
        }
    }
}

template <typename T, bool backgroundClass>
void fillBestVals(std::vector<T>& bestValues, const uint8_t* tensorPtr, const dai::TensorInfo& tensorInfo, const dai::SegmentationParserConfig& config) {
    const size_t width = static_cast<size_t>(tensorInfo.getWidth());
    const size_t height = static_cast<size_t>(tensorInfo.getHeight());

    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    const size_t step = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = calcOutputDim(width, step);
    const size_t dstHeight = calcOutputDim(height, step);

    const T quantizedThreshold = getQuantizedThreshold<T>(config, tensorInfo);

    if constexpr(backgroundClass) {
        for(size_t outY = 0; outY < dstHeight; ++outY) {
            const size_t h = outY * step;
            const size_t rowBase = strideH * h;
            for(size_t outX = 0; outX < dstWidth; ++outX) {
                const size_t w = outX * step;
                const size_t idx = rowBase + (strideW * w);
                const T v0 = loadT<T>(tensorPtr + idx);
                bestValues[(outY * dstWidth) + outX] = std::max(v0, quantizedThreshold);
            }
        }
    } else {
        std::fill(bestValues.begin(), bestValues.end(), quantizedThreshold);
    }
}

template <typename T, bool backgroundClass>
void parseNCHWTensor(span<uint8_t> dst, const span<const uint8_t> tensorBase, const dai::TensorInfo& tensorInfo, const dai::SegmentationParserConfig& config) {
    const int channels = tensorInfo.getChannels();
    const size_t width = static_cast<size_t>(tensorInfo.getWidth());
    const size_t height = static_cast<size_t>(tensorInfo.getHeight());

    const size_t strideC = tensorInfo.getChannelStride();
    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    const size_t step = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = calcOutputDim(width, step);
    const size_t dstHeight = calcOutputDim(height, step);

    static thread_local std::vector<T> bestValues;
    bestValues.resize(dst.size());
    const uint8_t* tensorPtr = tensorBase.data();
    fillBestVals<T, backgroundClass>(bestValues, tensorPtr, tensorInfo, config);

    const int cStart = backgroundClass ? 1 : 0;
    for(int c = cStart; c < channels; c++) {
        const size_t channelBase = strideC * static_cast<size_t>(c);
        for(size_t outY = 0; outY < dstHeight; ++outY) {
            const size_t h = outY * step;
            const size_t rowBase = channelBase + (strideH * h);
            for(size_t outX = 0; outX < dstWidth; ++outX) {
                const size_t w = outX * step;
                const size_t idx = rowBase + (strideW * w);
                const T v = loadT<T>(tensorPtr + idx);
                const size_t coordinateIndex = (outY * dstWidth) + outX;
                if(v > bestValues[coordinateIndex]) {
                    bestValues[coordinateIndex] = v;
                    dst[coordinateIndex] = static_cast<uint8_t>(c);
                }
            }
        }
    }
}

template <typename T, bool backgroundClass>
void tensorArgmax(span<std::uint8_t> dstData,
                  const span<const uint8_t> tensorSpan,
                  const dai::TensorInfo& tensorInfo,
                  const dai::SegmentationParserConfig& config,
                  std::shared_ptr<spdlog::async_logger>& logger) {
    const bool isNHWC = (tensorInfo.order == dai::TensorInfo::StorageOrder::NHWC || tensorInfo.order == dai::TensorInfo::StorageOrder::HWC);
    if(isNHWC) {
        if(logger) logger->trace("Using NHWC segmentation mask parsing.");
        parseNHWCTensor<T, backgroundClass>(dstData, tensorSpan, tensorInfo, config);
    } else {
        if(logger) logger->trace("Defaulting to NCHW/CHW segmentation mask parsing.");
        parseNCHWTensor<T, backgroundClass>(dstData, tensorSpan, tensorInfo, config);
    }
}

template <bool backgroundClass>
void fillFP16BestVals(std::vector<float>& bestValues,
                      const uint8_t* tensorPtr,
                      const dai::TensorInfo& tensorInfo,
                      const dai::SegmentationParserConfig& config) {
    const size_t width = static_cast<size_t>(tensorInfo.getWidth());
    const size_t height = static_cast<size_t>(tensorInfo.getHeight());

    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    const size_t step = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = calcOutputDim(width, step);
    const size_t dstHeight = calcOutputDim(height, step);

    const float thr = (config.confidenceThreshold < 0.0f) ? -std::numeric_limits<float>::infinity() : config.confidenceThreshold;

    if constexpr(backgroundClass) {
        for(size_t outY = 0; outY < dstHeight; ++outY) {
            const size_t h = outY * step;
            const size_t rowBase = strideH * h;
            for(size_t outX = 0; outX < dstWidth; ++outX) {
                const size_t w = outX * step;
                const size_t idx = rowBase + (strideW * w);
                const float v = fp16_ieee_to_fp32_value(loadT<uint16_t>(tensorPtr + idx));
                bestValues[(outY * dstWidth) + outX] = std::max(v, thr);
            }
        }
    } else {
        std::fill(bestValues.begin(), bestValues.end(), thr);
    }
}

template <bool backgroundClass>
void tensorArgmaxFP16(span<std::uint8_t> dst,
                      const span<const uint8_t> tensorSpan,
                      const dai::TensorInfo& tensorInfo,
                      const dai::SegmentationParserConfig& config,
                      std::shared_ptr<spdlog::async_logger>& logger) {
    if(logger) logger->trace("Using FP16 NCHW segmentation mask parsing.");
    const uint8_t* tensorBase = tensorSpan.data();
    const int channels = tensorInfo.getChannels();
    const size_t width = static_cast<size_t>(tensorInfo.getWidth());
    const size_t height = static_cast<size_t>(tensorInfo.getHeight());

    const size_t strideC = tensorInfo.getChannelStride();
    const size_t strideH = tensorInfo.getHeightStride();
    const size_t strideW = tensorInfo.getWidthStride();
    const size_t step = static_cast<size_t>(config.stepSize);
    const size_t dstWidth = calcOutputDim(width, step);
    const size_t dstHeight = calcOutputDim(height, step);

    static thread_local std::vector<float> bestVals;
    bestVals.resize(dst.size());
    fillFP16BestVals<backgroundClass>(bestVals, tensorBase, tensorInfo, config);

    const int cStart = backgroundClass ? 1 : 0;
    for(int c = cStart; c < channels; c++) {
        const size_t channelBase = strideC * static_cast<size_t>(c);

        for(size_t outY = 0; outY < dstHeight; ++outY) {
            const size_t h = outY * step;
            const size_t rowBase = channelBase + (strideH * h);
            for(size_t outX = 0; outX < dstWidth; ++outX) {
                const size_t w = outX * step;
                const size_t idx = rowBase + (strideW * w);
                const float v = fp16_ieee_to_fp32_value(loadT<uint16_t>(tensorBase + idx));
                const size_t coordinateIndex = (outY * dstWidth) + outX;
                if(v > bestVals[coordinateIndex]) {
                    bestVals[coordinateIndex] = v;
                    dst[coordinateIndex] = static_cast<uint8_t>(c);
                }
            }
        }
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
    const size_t dstWidth = calcOutputDim(static_cast<size_t>(width), step);
    const size_t dstHeight = calcOutputDim(static_cast<size_t>(height), step);
    size_t totalPixels = 0;
    DAI_CHECK_V(checkedMul(dstWidth, dstHeight, totalPixels), "SegmentationParser: Output mask dimensions overflow.");
    const size_t elemSize = static_cast<size_t>(tensorInfo.getDataTypeSize());
    const span<const uint8_t> tensorSpan = checkedTensorSpan(nnData, tensorInfo, dstWidth, dstHeight, step, static_cast<size_t>(channels - 1), elemSize);

    span<std::uint8_t> dstData = outputMask.prepareMask(dstWidth, dstHeight);
    std::fill(dstData.begin(), dstData.end(), BACKGROUND_INDEX);

    switch((tensorInfo).dataType) {
        case dai::TensorInfo::DataType::I8:
            if(backgroundClass) {
                tensorArgmax<int8_t, true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmax<int8_t, false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        case dai::TensorInfo::DataType::U8F:
            if(backgroundClass) {
                tensorArgmax<uint8_t, true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmax<uint8_t, false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        case dai::TensorInfo::DataType::U16F:
            if(backgroundClass) {
                tensorArgmax<uint16_t, true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmax<uint16_t, false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        case dai::TensorInfo::DataType::INT:
            if(backgroundClass) {
                tensorArgmax<int32_t, true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmax<int32_t, false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        case dai::TensorInfo::DataType::FP32:
            if(backgroundClass) {
                tensorArgmax<float, true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmax<float, false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        case dai::TensorInfo::DataType::FP16:
            if(backgroundClass) {
                tensorArgmaxFP16<true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmaxFP16<false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        case dai::TensorInfo::DataType::FP64:
            if(backgroundClass) {
                tensorArgmax<double_t, true>(dstData, tensorSpan, tensorInfo, config, logger);
            } else {
                tensorArgmax<double_t, false>(dstData, tensorSpan, tensorInfo, config, logger);
            }
            break;
        default:
            if(logger) logger->error("Unsupported data type for segmentation parsing: {}", static_cast<int>(tensorInfo.dataType));
            return;
    }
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
    const size_t maskWidth = static_cast<size_t>(width);
    const size_t maskHeight = static_cast<size_t>(height);
    const size_t dstWidth = calcOutputDim(maskWidth, stepSize);
    const size_t dstHeight = calcOutputDim(maskHeight, stepSize);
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
