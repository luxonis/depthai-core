#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "depthai/common/TensorInfo.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "pipeline/utilities/TensorValues.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {

class TensorReader {
   public:
    TensorReader(const NNData& nnData, const std::string& tensorName) : TensorReader(nnData, findTensor(nnData, tensorName)) {}

    TensorReader(const NNData& nnData, const TensorInfo& info) {
        count = info.dims.empty() ? 0 : 1;
        for(const auto dim : info.dims) {
            count *= dim;
        }
        const auto data = nnData.getData();
        const std::size_t requiredBytes = static_cast<std::size_t>(info.offset) + count * static_cast<std::size_t>(info.getDataTypeSize());
        DAI_CHECK_V(requiredBytes <= data.size(),
                    "Tensor '{}' data is out of bounds: requires {} bytes, NNData payload holds {} bytes.",
                    info.name,
                    requiredBytes,
                    data.size());
        values = {data.data() + info.offset, info.dataType, info.quantization, info.qpScale, info.qpZp};
    }

    std::size_t size() const {
        return count;
    }

    const TensorValues& elements() const {
        return values;
    }

    float operator[](std::size_t index) const {
        return values[index];
    }

   private:
    static const TensorInfo& findTensor(const NNData& nnData, const std::string& tensorName) {
        for(const auto& info : nnData.tensors) {
            if(info.name == tensorName) {
                return info;
            }
        }
        throw std::runtime_error(fmt::format("Tensor '{}' does not exist in NNData.", tensorName));
    }

    TensorValues values;
    std::size_t count = 0;
};

}  // namespace utilities
}  // namespace dai
