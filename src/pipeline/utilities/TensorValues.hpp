#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "depthai/common/TensorInfo.hpp"
#include "fp16/fp16.h"

namespace dai {
namespace utilities {

template <typename T>
T loadTensorElement(const std::uint8_t* data, std::size_t index) {
    T value;
    std::memcpy(&value, data + index * sizeof(T), sizeof(T));
    return value;
}

template <TensorInfo::DataType Type>
struct TypedTensorValues {
    const std::uint8_t* data;
    bool quantized;
    float scale;
    float zeroPoint;

    float operator[](std::size_t index) const {
        const float value = raw(index);
        return quantized ? (value - zeroPoint) * scale : value;
    }

    float raw(std::size_t index) const {
        if constexpr(Type == TensorInfo::DataType::U8F) {
            return static_cast<float>(data[index]);
        } else if constexpr(Type == TensorInfo::DataType::I8) {
            return static_cast<float>(loadTensorElement<std::int8_t>(data, index));
        } else if constexpr(Type == TensorInfo::DataType::U16F) {
            return static_cast<float>(loadTensorElement<std::uint16_t>(data, index));
        } else if constexpr(Type == TensorInfo::DataType::INT) {
            return static_cast<float>(loadTensorElement<std::int32_t>(data, index));
        } else if constexpr(Type == TensorInfo::DataType::FP16) {
            return fp16_ieee_to_fp32_value(loadTensorElement<std::uint16_t>(data, index));
        } else if constexpr(Type == TensorInfo::DataType::FP32) {
            return loadTensorElement<float>(data, index);
        } else {
            return static_cast<float>(loadTensorElement<double>(data, index));
        }
    }
};

struct TensorValues {
    const std::uint8_t* data = nullptr;
    TensorInfo::DataType dataType = TensorInfo::DataType::FP32;
    bool quantized = false;
    float scale = 1.0f;
    float zeroPoint = 0.0f;

    template <typename Visitor>
    decltype(auto) visit(Visitor&& visitor) const {
        switch(dataType) {
            case TensorInfo::DataType::FP16:
                return visitor(typed<TensorInfo::DataType::FP16>());
            case TensorInfo::DataType::U8F:
                return visitor(typed<TensorInfo::DataType::U8F>());
            case TensorInfo::DataType::INT:
                return visitor(typed<TensorInfo::DataType::INT>());
            case TensorInfo::DataType::I8:
                return visitor(typed<TensorInfo::DataType::I8>());
            case TensorInfo::DataType::FP64:
                return visitor(typed<TensorInfo::DataType::FP64>());
            case TensorInfo::DataType::U16F:
                return visitor(typed<TensorInfo::DataType::U16F>());
            case TensorInfo::DataType::FP32:
                break;
        }
        return visitor(typed<TensorInfo::DataType::FP32>());
    }

    float operator[](std::size_t index) const {
        return visit([index](const auto& values) { return values[index]; });
    }

    template <TensorInfo::DataType Type>
    TypedTensorValues<Type> typed() const {
        return {data, quantized, scale, zeroPoint};
    }
};

}  // namespace utilities
}  // namespace dai
