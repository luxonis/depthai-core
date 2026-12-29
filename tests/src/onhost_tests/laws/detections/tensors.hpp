#pragma once
#include <fp16/fp16.h>

#include <cstring>
#include <functional>

#include "../../../helpers/law_test.hpp"
using Order = dai::TensorInfo::StorageOrder;
using Type = dai::TensorInfo::DataType;

struct Layout {
    Order order;
    std::string letters;
};
inline const std::vector<Layout> commonLayouts{{Order::NCHW, "NCHW"}, {Order::NHWC, "NHWC"}, {Order::CHW, "CHW"}, {Order::HWC, "HWC"}};

inline int sizeOf(Type t) {
    return t == Type::FP64 ? 8 : t == Type::FP32 || t == Type::INT ? 4 : t == Type::FP16 || t == Type::U16F ? 2 : 1;
}
inline void store(uint8_t* p, Type t, double v) {
    const auto put = [p](auto x) { std::memcpy(p, &x, sizeof x); };
    if(t == Type::FP64) put(v);
    if(t == Type::FP32) put(static_cast<float>(v));
    if(t == Type::FP16) put(fp16_ieee_from_fp32_value(static_cast<float>(v)));
    if(t == Type::INT) put(static_cast<int32_t>(v));
    if(t == Type::U16F) put(static_cast<uint16_t>(v));
    if(t == Type::I8) put(static_cast<int8_t>(v));
    if(t == Type::U8F) put(static_cast<uint8_t>(v));
}
struct Tensor {  // One layer of an NNData. Each level of the layout can have padding, all bytes start as "poison"
    dai::TensorInfo info;
    std::string letters;
    dai::NNData& nn;

    Tensor(dai::NNData& nn, const std::string& name, const Layout& l, Type type, int h, int w, int c, const std::function<int()>& padding, double poison)
        : letters(l.letters), nn(nn) {
        info.name = name;
        info.order = l.order;
        info.dataType = type;
        for(char x : letters) info.dims.push_back(x == 'N' ? 1 : x == 'H' ? h : x == 'W' ? w : c);
        info.numDimensions = info.dims.size();
        info.strides.resize(info.dims.size());
        for(size_t i = info.dims.size(), s = sizeOf(type); i-- > 0; s = s * info.dims[i] + padding() * sizeOf(type)) info.strides[i] = s;
        auto bytes = nn.emplaceTensor(info);
        for(size_t i = 0; i < bytes.size(); i += sizeOf(type)) store(&bytes[i], type, poison);
    }
    void set(int h, int w, int c, double v) {
        size_t o = info.offset;
        for(size_t i = 0; i < letters.size(); ++i) o += info.strides[i] * (letters[i] == 'N' ? 0 : letters[i] == 'H' ? h : letters[i] == 'W' ? w : c);
        store(&nn.data->getData()[o], info.dataType, v);
    }
};
