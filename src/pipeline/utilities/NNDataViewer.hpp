#pragma once
#include <spdlog/async_logger.h>

#include <cstring>
#include <utility>

#include "depthai/common/TensorInfo.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "fp16/fp16.h"
namespace dai {
class NNDataViewer {
    std::shared_ptr<const dai::Memory> data;
    span<const uint8_t> bytes;

    size_t byteOffset(size_t c, size_t h, size_t w) const {
        return tensor.offset + factorsBefore.h * h + factorsBefore.w * w + factorsBefore.c * c;
    }

    template <typename T>
    T read(size_t offset) const {
        T value;
        std::memcpy(&value, bytes.data() + offset, sizeof(value));
        return value;
    }

   public:
    dai::TensorInfo tensor;
    std::shared_ptr<spdlog::async_logger> logger;

    // Strides in bytes for the selected tensor layout.
    struct FactorsBefore {
        size_t h;
        size_t w;
        size_t c;
    };

    FactorsBefore factorsBefore;

    NNDataViewer(const dai::TensorInfo& tensor, const std::shared_ptr<dai::Memory>& data, const std::shared_ptr<spdlog::async_logger>& logger)
        : data{data}, tensor{tensor}, logger{logger} {};
    bool build() {
        if(tensor.strides.size() < 2) {
            logger->error("Tensor doesn't have enough strides. Number of strides: {}, expected: {}", tensor.strides.size(), 2);
            return false;
        }
        if(tensor.strides[0] == 0 || tensor.strides[1] == 0) {
            logger->error("Tensor strides should not be set to zero. Strides are {} {}", tensor.strides[0], tensor.strides[1]);
            return false;
        }
        switch(tensor.order) {
            case TensorInfo::StorageOrder::NCHW:
                if(tensor.dims[0] != 1) {
                    logger->error("NCHW is only supported in Detection Parser if N is 1. It is {}", tensor.dims[0]);
                    return false;
                }
                if(tensor.strides.size() != 4) {
                    logger->error("Invalid number of strides: {}, expected: {}", tensor.strides.size(), 4);
                    return false;
                }
                factorsBefore.c = tensor.strides[1];
                factorsBefore.h = tensor.strides[2];
                factorsBefore.w = tensor.getDataTypeSize();
                break;
            case TensorInfo::StorageOrder::NHWC:
                if(tensor.dims[0] != 1) {
                    logger->error("NHWC is only supported in Detection Parser if N is 1. It is {}", tensor.dims[0]);
                    return false;
                }
                if(tensor.strides.size() != 4) {
                    logger->error("Invalid number of strides: {}, expected: {}", tensor.strides.size(), 4);
                    return false;
                }
                factorsBefore.h = tensor.strides[1];
                factorsBefore.w = tensor.strides[2];
                factorsBefore.c = tensor.getDataTypeSize();
                break;
            case TensorInfo::StorageOrder::HCW:
                factorsBefore.h = tensor.strides[0];
                factorsBefore.c = tensor.strides[1];
                factorsBefore.w = tensor.getDataTypeSize();
                break;

            case TensorInfo::StorageOrder::HWC:
                factorsBefore.h = tensor.strides[0];
                factorsBefore.w = tensor.strides[1];
                factorsBefore.c = tensor.getDataTypeSize();
                break;
            case TensorInfo::StorageOrder::CHW:
                factorsBefore.c = tensor.strides[0];
                factorsBefore.h = tensor.strides[1];
                factorsBefore.w = tensor.getDataTypeSize();
                break;

            case TensorInfo::StorageOrder::CWH:
                factorsBefore.c = tensor.strides[0];
                factorsBefore.w = tensor.strides[1];
                factorsBefore.h = tensor.getDataTypeSize();
                break;

            case TensorInfo::StorageOrder::WCH:
                factorsBefore.w = tensor.strides[0];
                factorsBefore.c = tensor.strides[1];
                factorsBefore.h = tensor.getDataTypeSize();
                break;

            case TensorInfo::StorageOrder::WHC:
                factorsBefore.w = tensor.strides[0];
                factorsBefore.h = tensor.strides[1];
                factorsBefore.c = tensor.getDataTypeSize();
                break;
            case TensorInfo::StorageOrder::NHCW:
            case TensorInfo::StorageOrder::NC:
            case TensorInfo::StorageOrder::CN:
            case TensorInfo::StorageOrder::H:
            case TensorInfo::StorageOrder::W:
            case TensorInfo::StorageOrder::C:
            default:
                logger->error("Storage order not supported in NNDataViewer");
                return false;
        }
        if(!sanity_check()) return false;
        // Device memory may need a lock for CPU access. Acquire the view once per tensor.
        bytes = data->getData();
        return true;
    }

    bool sanity_check() {
        if(data->getSize() < (tensor.offset + (tensor.dims[0] * tensor.strides[0]))) {
            logger->error(
                "Underlying data does not hold enough data for the tensor to be contained.\
                Tensor size: {}, Tensor offset: {}, Data type size: {}, Data size: {} ",
                tensor.dims[0] * tensor.strides[0],
                tensor.offset,
                tensor.getDataTypeSize(),
                data->getSize());
            return false;
        }
        if(tensor.dims.size() < 2) {
            logger->error("Number of dimensions for the input tensor is expected to be at least 2. It is {}", tensor.dims.size());
            return false;
        }
        return true;
    };

    // Return the class index and highest positive score. Ties keep the first class.
    std::pair<int, float> bestClass(size_t firstChannel, int numClasses, size_t h, size_t w) const {
        int label = 0;
#ifndef DEPTHAI_SAFE_NN_DATA_ACCESS
        if(tensor.dataType == TensorInfo::DataType::FP16 && tensor.qpZp == 0 && tensor.qpScale == 1) {
            // Nonnegative IEEE half values sort by their bits. Negative values and NaNs
            // are above positive infinity (0x7c00). Convert just the winning score.
            uint16_t best = 0;
            const auto start = byteOffset(firstChannel, h, w);
            for(int c = 0; c < numClasses; ++c) {
                const auto bits = read<uint16_t>(start + c * factorsBefore.c);
                if(bits > best && bits <= 0x7c00) {
                    best = bits;
                    label = c;
                }
            }
            return {label, fp16_ieee_to_fp32_value(best)};
        }
#endif
        float best = 0;
        for(int c = 0; c < numClasses; ++c) {
            const float score = get(firstChannel + c, h, w);
            if(score > best) {
                best = score;
                label = c;
            }
        }
        return {label, best};
    }

    float get(size_t c, size_t h, size_t w) const {
        const auto index = byteOffset(c, h, w);
#ifdef DEPTHAI_SAFE_NN_DATA_ACCESS
        logger->trace("Offset {}, fbH {}, fbW {}, fbC {}, h {}, w {}, c{}", tensor.offset, factorsBefore.h, factorsBefore.w, factorsBefore.c, h, w, c);
        if(index >= bytes.size() || static_cast<size_t>(tensor.getDataTypeSize()) > bytes.size() - index) {
            logger->error("Out of bound access. Size is {}, index is {}", data->getSize(), index);
            return 0.0;
        }
#endif

        switch(tensor.dataType) {
            case TensorInfo::DataType::U8F: {
                uint8_t dataOut = bytes[index];
                return (static_cast<float>(dataOut) - tensor.qpZp) * tensor.qpScale;
            }
            case TensorInfo::DataType::I8: {
                const auto dataOut = static_cast<int8_t>(bytes[index]);
                return (static_cast<float>(dataOut) - tensor.qpZp) * tensor.qpScale;
            }
            case TensorInfo::DataType::U16F: {
                const auto dataOut = read<uint16_t>(index);
                return (static_cast<float>(dataOut) - tensor.qpZp) * tensor.qpScale;
            }
            case TensorInfo::DataType::INT: {
                const auto dataOut = read<int32_t>(index);
                return (static_cast<float>(dataOut) - tensor.qpZp) * tensor.qpScale;
            }
            case TensorInfo::DataType::FP16: {
                const auto dataOut = read<uint16_t>(index);
                return (fp16_ieee_to_fp32_value(dataOut) - tensor.qpZp) * tensor.qpScale;
            }
            case TensorInfo::DataType::FP32: {
                const auto dataOut = read<float>(index);
                return (static_cast<float>(dataOut) - tensor.qpZp) * tensor.qpScale;
            }
            case TensorInfo::DataType::FP64:
            default: {
                return 0.0f;
            }
        }
    }
};
}  // namespace dai
