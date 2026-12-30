#pragma once
#include <cstring>
#include <depthai/beta/datatypes.hpp>
#include <depthai/beta/nodes.hpp>
#include <nlohmann/json.hpp>
#include <numeric>

#include "../../../helpers/law_test.hpp"
#include "fp16/fp16.h"
namespace node = dai::beta::node;
using Json = nlohmann::json;
using Order = dai::TensorInfo::StorageOrder;
using Type = dai::TensorInfo::DataType;
using Floats = std::vector<float>;
using Dims = std::vector<unsigned>;

template <class T>
void shuffle(Rand& r, std::vector<T>& v) {  // The same order on each compiler: std::shuffle is not portable
    for(size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[r.g() % i]);
}
inline size_t count(const Dims& dims) {
    return std::accumulate(dims.begin(), dims.end(), static_cast<size_t>(1), std::multiplies<size_t>());
}
template <class T, class F>
void write(dai::span<uint8_t> to, const Floats& values, F convert) {
    for(size_t i = 0; i < values.size(); ++i) {
        const T v = static_cast<T>(convert(values[i]));
        std::memcpy(to.data() + i * sizeof(T), &v, sizeof(T));
    }
}
inline void addTensor(
    dai::NNData& nn, const std::string& name, const Dims& dims, const Floats& values, Type type = Type::FP32, std::optional<Order> order = {}) {
    REQUIRE(count(dims) == values.size());
    dai::TensorInfo t;
    t.name = name;
    t.dataType = type;
    t.dims = dims;
    t.numDimensions = static_cast<unsigned>(dims.size());
    t.order = order.value_or(std::array<Order, 4>{Order::C, Order::NC, Order::CHW, Order::NCHW}[dims.size() - 1]);
    t.strides.assign(dims.size(), t.getDataTypeSize());
    for(size_t i = dims.size() - 1; i > 0; --i) t.strides[i - 1] = t.strides[i] * dims[i];
    const auto to = nn.emplaceTensor(t);
    const auto same = [](float v) { return v; };
    if(type == Type::FP32) write<float>(to, values, same);
    if(type == Type::FP64) write<double>(to, values, same);
    if(type == Type::FP16) write<uint16_t>(to, values, fp16_ieee_from_fp32_value);
    if(type == Type::INT) write<int32_t>(to, values, same);
    if(type == Type::U16F) write<uint16_t>(to, values, same);
    if(type == Type::I8) write<int8_t>(to, values, same);
    if(type == Type::U8F) write<uint8_t>(to, values, same);
}
struct Tensor {
    std::string name;
    Dims dims;
    Floats values;
};
inline std::shared_ptr<dai::NNData> nnData(const std::vector<Tensor>& tensors, int64_t sequence = 7) {
    auto nn = std::make_shared<dai::NNData>();
    for(const auto& t : tensors) addTensor(*nn, t.name, t.dims, t.values);
    nn->setSequenceNum(sequence);
    nn->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::microseconds(1000 + sequence)));
    nn->transformation = dai::ImgTransformation(640, 352);
    return nn;
}
inline dai::nn_archive::v1::Head headOf(const std::string& parser, const std::vector<std::string>& outputs, Json metadata) {
    return Json{{"parser", parser}, {"outputs", outputs}, {"metadata", std::move(metadata)}}.get<dai::nn_archive::v1::Head>();
}
// One parser on the host. The pipeline stops when run() throws, then out->get() throws too.
template <class Out, class Parser>
struct Host {
    HostPipeline pipeline;
    std::shared_ptr<Parser> parser = pipeline.create<Parser>();
    std::shared_ptr<dai::InputQueue> in, second;
    std::shared_ptr<dai::MessageQueue> out = parser->out.createOutputQueue();
    Host() {
        if constexpr(std::is_same_v<Parser, node::XFeatStereoParser>) {
            in = parser->referenceInput.createInputQueue();
            second = parser->targetInput.createInputQueue();
        } else {
            in = parser->input.createInputQueue();
        }
    }
    explicit Host(const Json& metadata, const std::vector<std::string>& outputs) : Host() {
        parser->setNNArchiveHead(headOf(Parser::NAME, outputs, metadata));
    }
    std::shared_ptr<Out> get() {
        bool timedOut = false;
        auto message = out->get<Out>(std::chrono::seconds(20), timedOut);
        REQUIRE(message != nullptr);
        return message;
    }
    std::shared_ptr<Out> operator()(const std::shared_ptr<dai::NNData>& nn) {
        if(!pipeline.isRunning()) pipeline.start();
        in->send(nn);
        if(second) second->send(nn);
        auto message = get();
        CHECK(message->getSequenceNum() == nn->getSequenceNum());
        CHECK(message->getTimestamp() == nn->getTimestamp());
        if constexpr(!std::is_same_v<Out, dai::TrackedFeatures>) {
            const std::optional<dai::ImgTransformation> t = message->transformation;
            CHECK((t && t->getSize() == nn->transformation->getSize()));
        }
        return message;
    }
};
inline Floats randomFloats(Rand& r, size_t n, double lo, double hi) {
    Floats v(n);
    for(auto& x : v) x = static_cast<float>(r.real(lo, hi));
    return v;
}
