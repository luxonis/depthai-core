#pragma once

#include <algorithm>
#include <chrono>
#include <ctime>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include "Buffer.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/common/TensorInfo.hpp"
#include "depthai/common/optional.hpp"
#include "depthai/config/config.hpp"
#include "depthai/utility/ProtoSerializable.hpp"
#include "depthai/utility/VectorMemory.hpp"
#include "depthai/utility/span.hpp"

#if defined(__clang__)
    #if __has_warning("-Wswitch-enum")
        #pragma clang diagnostic push
        #pragma clang diagnostic ignored "-Wswitch-enum"
    #endif
#elif defined(__GNUC__)
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wswitch-enum"
#elif defined(_MSC_VER)
    #pragma warning(push)
    #pragma warning(disable : 4061)
#endif
#if defined(ON)
    #define _ON_DEF ON
    #undef ON
#endif
#ifdef DEPTHAI_XTENSOR_SUPPORT
    #include "xtensor/containers/xadapt.hpp"
    #include "xtensor/containers/xarray.hpp"
    #include "xtensor/misc/xmanipulation.hpp"
    #include "xtensor/views/xstrided_view.hpp"
#endif
#if defined(_ON_DEF)
    #define ON _ON_DEF
#endif
#if defined(__clang__)
    #if __has_warning("-Wswitch-enum")
        #ifdef __clang__
            #pragma clang diagnostic pop
        #endif
    #endif
#elif defined(__GNUC__)
    #pragma GCC diagnostic pop
#elif defined(_MSC_VER)
    #pragma warning(pop)
#endif

namespace dai {

/**
 * NNData message. Carries tensors and their metadata
 */
class NNData : public Buffer, public ProtoSerializable {
    static constexpr int DATA_ALIGNMENT = 64;
    static uint16_t fp32_to_fp16(float);
    static float fp16_to_fp32(uint16_t);
    static void fp16_to_fp32(const uint16_t* src, float* dst, size_t count);
    template <typename T, typename D>
    static void copyTensor(const uint8_t* base, size_t offset, D* dst, size_t count) {
        const T* src = reinterpret_cast<const T*>(base) + offset / sizeof(T);
        std::copy(src, src + count, dst);
    }

   public:
    std::vector<TensorInfo> tensors;
    unsigned int batchSize;
    std::optional<ImgTransformation> transformation;
    /**
     * Construct NNData message.
     */
    NNData() = default;
    NNData(size_t size);
    virtual ~NNData();

    /**
     * @returns Names of all layers added
     */
    std::vector<std::string> getAllLayerNames() const;

    /**
     * @returns All layers and their information
     */
    std::vector<TensorInfo> getAllLayers() const;

    /**
     * Retrieve tensor information
     * @param name Name of the tensor
     * @returns Tensor information
     */
    std::optional<TensorInfo> getTensorInfo(const std::string& name) const;

    // TODO(Morato) - deprecate this
    /**
     * Retrieve layers tensor information
     * @param name Name of the layer
     * @param[out] tensor Outputs tensor information of that layer
     * @returns True if layer exists, false otherwise
     */
    bool getLayer(const std::string& name, TensorInfo& tensor) const;

    /**
     * Checks if given layer exists
     * @param name Name of the layer
     * @returns True if layer exists, false otherwise
     */
    bool hasLayer(const std::string& name) const;

    /**
     * Retrieve datatype of a layers tensor
     * @param name Name of the layer
     * @param[out] datatype Datatype of layers tensor
     * @returns True if layer exists, false otherwise
     */
    bool getLayerDatatype(const std::string& name, TensorInfo::DataType& datatype) const;

    /**
     * Get the datatype of a given tensor
     * @returns TensorInfo::DataType tensor datatype
     */
    TensorInfo::DataType getTensorDatatype(const std::string& name);

    /**
     * Get the datatype of the first tensor
     * @returns TensorInfo::DataType tensor datatype
     */
    TensorInfo::DataType getFirstTensorDatatype();

    /**
     * Emplace a tensor
     * This function allocates memory for the tensor and return over the said memory.
     * It is up to the caller to fill the memory out with meaningful data.
     * @return Span over the allocated memory
     */
    span<std::uint8_t> emplaceTensor(TensorInfo& tensor);

#ifdef DEPTHAI_XTENSOR_SUPPORT
    /**
     * @brief Add a tensor to this NNData object.
     * The provided array is stored as a 1xN tensor where N is the length of the array.
     *
     * @param name: Name of the tensor
     * @param data: array
     * @return NNData&: reference to this object
     */
    template <typename T = double>
    NNData& addTensor(const std::string& name, const std::vector<T>& data, dai::TensorInfo::DataType dataType) {
        return addTensor<T>(name, xt::adapt(data, std::vector<size_t>{1, data.size()}), dataType);
    };
    template <typename T = double>
    NNData& addTensor(const std::string& name, const std::vector<T>& tensor) {
        if constexpr(std::is_same<T, int>::value) {
            return addTensor<int>(name, tensor, dai::TensorInfo::DataType::INT);
        } else if constexpr(std::is_same<T, uint16_t>::value) {
            return addTensor<uint16_t>(name, tensor, dai::TensorInfo::DataType::FP16);
        } else if constexpr(std::is_same<T, float>::value) {
            return addTensor<float>(name, tensor, dai::TensorInfo::DataType::FP32);
        } else if constexpr(std::is_same<T, double>::value) {
            return addTensor<double>(name, tensor, dai::TensorInfo::DataType::FP64);
        } else if constexpr(std::is_same<T, std::int8_t>::value) {
            return addTensor<std::int8_t>(name, tensor, dai::TensorInfo::DataType::I8);
        } else if constexpr(std::is_same<T, std::uint8_t>::value) {
            return addTensor<std::uint8_t>(name, tensor, dai::TensorInfo::DataType::U8F);
        } else {
            throw std::runtime_error("Unsupported datatype");
        }
    }

    NNData& addTensor(const std::string& name, const std::vector<int>& tensor);
    NNData& addTensor(const std::string& name, const std::vector<uint16_t>& tensor);
    NNData& addTensor(const std::string& name, const std::vector<float>& tensor);
    NNData& addTensor(const std::string& name, const std::vector<double>& tensor);
    NNData& addTensor(const std::string& name, const std::vector<std::int8_t>& tensor);
    NNData& addTensor(const std::string& name, const std::vector<std::uint8_t>& tensor);

    template <typename T = double>
    NNData& addTensor(const std::string& name, const xt::xarray<T>& tensor) {
        if constexpr(std::is_same<T, int>::value) {
            return addTensor<int>(name, tensor, dai::TensorInfo::DataType::INT);
        } else if(std::is_same<T, uint16_t>::value) {
            return addTensor<uint16_t>(name, tensor, dai::TensorInfo::DataType::FP16);
        } else if constexpr(std::is_same<T, float>::value) {
            return addTensor<float>(name, tensor, dai::TensorInfo::DataType::FP32);
        } else if constexpr(std::is_same<T, double>::value) {
            return addTensor<double>(name, tensor, dai::TensorInfo::DataType::FP64);
        } else if constexpr(std::is_same<T, std::int8_t>::value) {
            return addTensor<std::int8_t>(name, tensor, dai::TensorInfo::DataType::I8);
        } else if constexpr(std::is_same<T, std::uint8_t>::value) {
            return addTensor<std::uint8_t>(name, tensor, dai::TensorInfo::DataType::U8F);
        } else {
            throw std::runtime_error("Unsupported datatype");
        }
    }

    NNData& addTensor(const std::string& name, const xt::xarray<int>& tensor) {
        return addTensor<int>(name, tensor, dai::TensorInfo::DataType::INT);
    };
    NNData& addTensor(const std::string& name, const xt::xarray<uint16_t>& tensor) {
        return addTensor<uint16_t>(name, tensor, dai::TensorInfo::DataType::FP16);
    };
    NNData& addTensor(const std::string& name, const xt::xarray<float>& tensor) {
        return addTensor<float>(name, tensor, dai::TensorInfo::DataType::FP32);
    };
    NNData& addTensor(const std::string& name, const xt::xarray<double>& tensor) {
        return addTensor<double>(name, tensor, dai::TensorInfo::DataType::FP64);
    };
    NNData& addTensor(const std::string& name, const xt::xarray<std::int8_t>& tensor) {
        return addTensor<std::int8_t>(name, tensor, dai::TensorInfo::DataType::I8);
    };
    NNData& addTensor(const std::string& name, const xt::xarray<std::uint8_t>& tensor) {
        return addTensor<std::uint8_t>(name, tensor, dai::TensorInfo::DataType::U8F);
    };

    /**
     * @brief Add a tensor to this NNData object.
     * The provided array is stored as a 1xN tensor where N is the length of the array.
     *
     * @param name: Name of the tensor
     * @param data: array
     * @param order: Storage order of the tensor
     * @return NNData&: reference to this object
     */
    template <typename T = double>
    NNData& addTensor(const std::string& name, const std::vector<T>& data, TensorInfo::StorageOrder order) {
        return addTensor<T>(name, xt::adapt(data, std::vector<size_t>{1, data.size()}), order);
    };

    /**
     * @brief Add a tensor to this NNData object.
     * Implicitly adds a TensorInfo::DataType
     *
     * @param name: Name of the tensor
     * @param data: array
     * @param order: Storage order of the tensor
     * @return NNData&: reference to this object
     */

    template <typename T = double>
    NNData& addTensor(const std::string& name, const xt::xarray<T>& data, TensorInfo::StorageOrder order) {
        auto dataType = std::is_integral<T>::value ? dai::TensorInfo::DataType::U8F : dai::TensorInfo::DataType::FP16;
        return addTensor<T>(name, data, dataType, order);
    };

    /**
     * @brief Add a tensor to this NNData object. The storage order is picked based on the number of dimensions of the tensor.
     * Float values are converted to FP16 and integers are cast to bytes.
     *
     * @param name: Name of the tensor
     * @param tensor: tensor
     * @return NNData&: reference to this object
     */
    template <typename T = double>
    NNData& addTensor(const std::string& name, const xt::xarray<T>& tensor, dai::TensorInfo::DataType dataType) {
        TensorInfo::StorageOrder order;
        switch(tensor.shape().size()) {
            case 1:
                order = TensorInfo::StorageOrder::C;
                break;
            case 2:
                order = TensorInfo::StorageOrder::NC;
                break;
            case 3:
                order = TensorInfo::StorageOrder::CHW;
                break;
            case 4:
                order = TensorInfo::StorageOrder::NCHW;
                break;
            default:
                throw std::runtime_error("Unsupported tensor shape. Only 1D, 2D, 3D and 4D tensors are supported");
        }
        return addTensor(name, tensor, dataType, order);
    }

    /**
     * @brief Add a tensor to this NNData object. The storage order is picked based on the number of dimensions of the tensor.
     * Float values are converted to FP16 and integers are cast to bytes.
     *
     * @param name: Name of the tensor
     * @param tensor: tensor
     * @param order: Storage order of the tensor
     * @return NNData&: reference to this object
     */
    template <typename T = double>
    NNData& addTensor(const std::string& name, const xt::xarray<T>& tensor, dai::TensorInfo::DataType dataType, const TensorInfo::StorageOrder order) {
        static_assert(std::is_integral<T>::value || std::is_floating_point<T>::value, "Tensor type needs to be integral or floating point");
        TensorInfo info;
        info.name = name;
        info.dataType = dataType;
        info.numDimensions = tensor.dimension();
        info.order = order;
        for(const auto dimension : tensor.shape()) {
            if(dimension > std::numeric_limits<unsigned int>::max()) {
                throw std::overflow_error("Tensor dimension exceeds TensorInfo capacity");
            }
            info.dims.push_back(static_cast<unsigned int>(dimension));
        }

        const auto dataTypeSize = static_cast<size_t>(info.getDataTypeSize());
        if(dataTypeSize == 0) throw std::invalid_argument("Unsupported tensor datatype");
        size_t sConvertedData = dataTypeSize;
        info.strides.resize(info.dims.size());
        for(size_t i = info.dims.size(); i > 0; --i) {
            if(sConvertedData > std::numeric_limits<unsigned int>::max()) {
                throw std::overflow_error("Tensor byte stride exceeds TensorInfo capacity");
            }
            info.strides[i - 1] = static_cast<unsigned int>(sConvertedData);
            const auto dimension = info.dims[i - 1];
            if(dimension != 0 && sConvertedData > std::numeric_limits<size_t>::max() / dimension) {
                throw std::overflow_error("Tensor byte size exceeds addressable capacity");
            }
            sConvertedData *= dimension;
        }
        info.validateStorageOrder();
        const auto tensorSize = sConvertedData / dataTypeSize;

        if(std::dynamic_pointer_cast<VectorMemory>(data) == nullptr) {
            auto prev = std::vector<uint8_t>(data->getData().begin(), data->getData().end());
            data = std::make_shared<VectorMemory>(std::move(prev));
        }
        auto vecData = std::dynamic_pointer_cast<VectorMemory>(data);

        const auto padding = (DATA_ALIGNMENT - vecData->size() % DATA_ALIGNMENT) % DATA_ALIGNMENT;
        const auto available = vecData->max_size() - vecData->size();
        if(padding > available || sConvertedData > available - padding) {
            throw std::length_error("Tensor data exceeds buffer capacity");
        }
        const auto offset = vecData->size() + padding;
        if(offset > std::numeric_limits<unsigned int>::max()) {
            throw std::overflow_error("Tensor offset exceeds TensorInfo capacity");
        }
        info.offset = static_cast<unsigned int>(offset);
        vecData->resize(offset + sConvertedData);

        const auto copyValues = [&](auto value) {
            if(dataType == dai::TensorInfo::DataType::I8) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    vecData->data()[i + offset] = (int8_t)*value;
                }
            } else if(dataType == dai::TensorInfo::DataType::U16F) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    *(uint16_t*)(&vecData->data()[2 * i + offset]) = (uint16_t)*value;  // NOLINT(bugprone-signed-char-misuse): numeric int8
                }
            } else if(dataType == dai::TensorInfo::DataType::FP16) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    *(uint16_t*)(&vecData->data()[2 * i + offset]) = fp32_to_fp16(*value);
                }
            } else if(dataType == dai::TensorInfo::DataType::FP32) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    *(float*)(&vecData->data()[4 * i + offset]) = (float)*value;
                }
            } else if(dataType == dai::TensorInfo::DataType::INT) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    *(int32_t*)(&vecData->data()[4 * i + offset]) = (int32_t)*value;  // NOLINT(bugprone-signed-char-misuse): numeric int8
                }
            } else if(dataType == dai::TensorInfo::DataType::U8F) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    vecData->data()[i + offset] = (uint8_t)*value;
                }
            } else if(dataType == dai::TensorInfo::DataType::FP64) {
                for(size_t i = 0; i < tensorSize; ++i, ++value) {
                    *(double*)(&vecData->data()[8 * i + offset]) = (double)*value;
                }
            }
        };
        if(xt::do_strides_match(tensor.shape(), tensor.strides(), xt::layout_type::row_major, true)) {  // A row-major layout tag can still carry custom strides
            copyValues(tensor.data());
        } else {
            const auto source = xt::strided_view(tensor, tensor.shape(), typename xt::xarray<T>::strides_type(tensor.strides()));
            copyValues(source.template cbegin<xt::layout_type::row_major>());
        }

        tensors.push_back(info);
        return *this;
    }

    /**
     * Convenience function to retrieve values from a tensor
     * @returns xt::xarray<T> tensor
     */
    template <typename T>
    xt::xarray<T> getTensor(const std::string& name, bool dequantize = false) {
        const auto it = std::find_if(tensors.begin(), tensors.end(), [&name](const TensorInfo& ti) { return ti.name == name; });

        if(it == tensors.end()) throw std::runtime_error("Tensor does not exist");

        std::vector<size_t> dims;
        for(const auto v : it->dims) {
            dims.push_back(v);
        }

        std::vector<size_t> strides;
        for(const auto v : it->strides) {
            strides.push_back(v);
        }

        xt::xarray<T, xt::layout_type::row_major> tensor(dims);
        if(tensor.size() == 0) return tensor;
        const auto bytes = data->getData();
        const size_t elemBytes = it->getDataTypeSize();
        const bool fits = it->offset <= bytes.size() && (elemBytes == 0 || tensor.size() <= (bytes.size() - it->offset) / elemBytes);
        if(!fits) {
            const bool overflow = elemBytes > 0 && tensor.size() > std::numeric_limits<size_t>::max() / elemBytes;
            const std::string needed = overflow ? "more than " + std::to_string(bytes.size()) : std::to_string(tensor.size() * elemBytes);
            throw std::runtime_error("Tensor " + name + " does not fit in the NNData buffer (needs " + needed + " bytes at offset " + std::to_string(it->offset)
                                     + ", buffer has " + std::to_string(bytes.size()) + ")");
        }
        const uint8_t* base = bytes.data();

        switch(it->dataType) {
            case TensorInfo::DataType::U8F:
                copyTensor<uint8_t>(base, it->offset, tensor.data(), tensor.size());
                break;
            case TensorInfo::DataType::I8:
                copyTensor<int8_t>(base, it->offset, tensor.data(), tensor.size());
                break;
            case TensorInfo::DataType::U16F:
                copyTensor<uint16_t>(base, it->offset, tensor.data(), tensor.size());
                break;
            case TensorInfo::DataType::INT:
                copyTensor<int32_t>(base, it->offset, tensor.data(), tensor.size());
                break;
            case TensorInfo::DataType::FP16: {
                const uint16_t* src = reinterpret_cast<const uint16_t*>(base) + it->offset / sizeof(uint16_t);
                if constexpr(std::is_same_v<T, float>) {
                    fp16_to_fp32(src, tensor.data(), tensor.size());
                } else {
                    float chunk[4096];
                    for(size_t i = 0; i < tensor.size(); i += 4096) {
                        const size_t n = std::min<size_t>(4096, tensor.size() - i);
                        fp16_to_fp32(src + i, chunk, n);
                        std::copy(chunk, chunk + n, tensor.data() + i);
                    }
                }
                break;
            }
            case TensorInfo::DataType::FP32:
                copyTensor<float_t>(base, it->offset, tensor.data(), tensor.size());
                break;
            case TensorInfo::DataType::FP64:
                copyTensor<double_t>(base, it->offset, tensor.data(), tensor.size());
                break;
        }
        if(dequantize) {
            if(it->quantization) {
                tensor = (tensor - it->qpZp) * it->qpScale;
            }
        }
        return tensor;
    }

    /**
     * Convenience function to retrieve values from a tensor
     * @returns xt::xarray<T> tensor
     */
    template <typename T>
    xt::xarray<T> getTensor(const std::string& name, TensorInfo::StorageOrder order, bool dequantize = false) {
        xt::xarray<T> tensor = getTensor<T>(name, dequantize);

        const auto storageit = std::find_if(tensors.begin(), tensors.end(), [&name](const TensorInfo& ti) { return ti.name == name; });
        TensorInfo::StorageOrder from = storageit->order;
        TensorInfo::StorageOrder to = order;
        changeStorageOrder(tensor, from, to);
        return tensor;
    }

    template <typename T>
    void changeStorageOrder(xt::xarray<T>& array, TensorInfo::StorageOrder from, TensorInfo::StorageOrder to) {
        auto order2vec = [](TensorInfo::StorageOrder order) {
            size_t ord = static_cast<size_t>(order);
            std::vector<size_t> vec;
            while(ord > 0) {
                vec.push_back(ord % 16 - 1);  // 16 because order values are base 16
                ord /= 16;
            }
            std::reverse(vec.begin(), vec.end());
            return vec;
        };
        std::vector<size_t> fromOrder = order2vec(from);
        std::vector<size_t> toOrder = order2vec(to);

        if(fromOrder.size() == toOrder.size()) {
            std::vector<size_t> permute;
            for(size_t i = 0; i < toOrder.size(); ++i) {
                auto it = std::find(fromOrder.begin(), fromOrder.end(), toOrder[i]);
                if(it == fromOrder.end()) {
                    throw std::runtime_error("Cannot change storage order. Dimension not found [Permute]");
                }
                size_t dim = std::distance(fromOrder.begin(), it);
                permute.push_back(dim);
            }
            array = xt::transpose(array, permute);
        }

        if(fromOrder.size() < toOrder.size()) {
            std::vector<size_t> expand;
            std::vector<size_t> fromOrderExpanded = fromOrder;
            for(size_t i = 0; i < toOrder.size(); ++i) {
                auto it = std::find(fromOrder.begin(), fromOrder.end(), toOrder[i]);
                if(it == fromOrder.end()) {
                    expand.push_back(fromOrderExpanded.size());
                    fromOrderExpanded.push_back(toOrder[i]);
                }
            }
            for(size_t i = 0; i < expand.size(); ++i) {
                array = xt::expand_dims(array, expand[i]);
            }

            std::vector<size_t> permute;
            for(size_t i = 0; i < toOrder.size(); ++i) {
                auto it = std::find(fromOrderExpanded.begin(), fromOrderExpanded.end(), toOrder[i]);
                if(it == fromOrderExpanded.end()) {
                    throw std::runtime_error("Cannot change storage order. Dimension not found [Expand and Permute]");
                }
                size_t dim = std::distance(fromOrderExpanded.begin(), it);
                permute.push_back(dim);
            }
            array = xt::transpose(array, permute);
        }

        if(fromOrder.size() > toOrder.size()) {
            std::vector<size_t> squeeze;
            std::vector<size_t> fromOrderSqueezed;
            for(size_t i = 0; i < fromOrder.size(); ++i) {
                auto it = std::find(toOrder.begin(), toOrder.end(), fromOrder[i]);
                if(it == toOrder.end()) {
                    if(array.shape()[i] != 1) {
                        throw std::runtime_error("Cannot change storage order. Squeeze dimension is not 1");
                    } else {
                        squeeze.push_back(i);
                    }
                } else {
                    fromOrderSqueezed.push_back(fromOrder[i]);
                }
            }
            for(size_t i = 0; i < squeeze.size(); ++i) {
                array = xt::squeeze(array, squeeze[i]);
            }

            std::vector<size_t> permute;
            for(size_t i = 0; i < toOrder.size(); ++i) {
                auto it = std::find(fromOrderSqueezed.begin(), fromOrderSqueezed.end(), toOrder[i]);
                if(it == fromOrderSqueezed.end()) {
                    throw std::runtime_error("Cannot change storage order. Dimension not found [Squeeze and Permute]");
                }
                size_t dim = std::distance(fromOrderSqueezed.begin(), it);
                permute.push_back(dim);
            }
            array = xt::transpose(array, permute);
        }
    }

    /**
     * Convenience function to retrieve values from the first tensor
     * @returns xt::xarray<T> tensor
     */
    template <typename T>
    xt::xarray<T> getFirstTensor(bool dequantize = false) {
        if(!tensors.empty()) {
            return getTensor<T>(tensors[0].name, dequantize);
        }

        return {};
    }

    /**
     * Convenience function to retrieve values from the first tensor
     * @returns xt::xarray<T> tensor
     */
    template <typename T>
    xt::xarray<T> getFirstTensor(TensorInfo::StorageOrder order, bool dequantize = false) {
        if(!tensors.empty()) {
            return getTensor<T>(tensors[0].name, order, dequantize);
        }

        return {};
    }

#endif
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::NNData;
    }

#ifdef DEPTHAI_ENABLE_PROTOBUF
    /**
     * Serialize message to proto buffer
     *
     * @returns serialized message
     */
    std::vector<std::uint8_t> serializeProto(bool metadataOnly = false) const override;

    /**
     * @brief Set from a deserialized protobuf message of this object
     */
    void deserializeProto(const std::vector<std::uint8_t>& bytes) override;

    /**
     * Serialize schema to proto buffer
     *
     * @returns serialized schema
     */
    ProtoSerializable::SchemaPair serializeSchema() const override;
#endif

    DEPTHAI_SERIALIZE_DECL(NNData, Buffer::sequenceNum, Buffer::ts, Buffer::tsDevice, Buffer::tsSystem, tensors, batchSize, transformation);
};

}  // namespace dai
