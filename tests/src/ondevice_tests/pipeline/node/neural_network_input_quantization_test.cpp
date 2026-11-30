#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <random>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

std::vector<uint8_t> outputBytes(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto output = queue->get<dai::NNData>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(output != nullptr);
    auto data = output->getData();
    return {data.begin(), data.end()};
}

std::shared_ptr<dai::NNData> tensorMessage(const xt::xarray<uint8_t>& tensor) {
    auto message = std::make_shared<dai::NNData>();
    message->addTensor("images", tensor, dai::TensorInfo::DataType::U8F);
    return message;
}

std::shared_ptr<dai::NNData> tensorMessage(const xt::xarray<float>& tensor, dai::TensorInfo::DataType dataType) {
    auto message = std::make_shared<dai::NNData>();
    message->addTensor("images", tensor, dataType);
    return message;
}

}  // namespace

TEST_CASE("RVC4 NeuralNetwork quantizes a float NNData input for a quantized model input", "[rvc4]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("RVC4-only test");
    }
    // The yolov6-nano input is TF8 with scale 1 and zero point 0 (it takes the frame bytes as they are),
    // so the quantized value of x is x rounded and clamped to 0..255.
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());
    const std::vector<size_t> shape{1, static_cast<size_t>(inputSize->second), static_cast<size_t>(inputSize->first), 3};

    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    auto inputQueue = nn->input.createInputQueue();
    auto outputQueue = nn->out.createOutputQueue();
    pipeline.start();

    std::mt19937 rng(1);
    std::uniform_int_distribution<int> byteDistribution(0, 255);
    std::uniform_real_distribution<float> offsetDistribution(-0.4f, 0.4f);
    xt::xarray<uint8_t> bytes(shape);
    for(auto& value : bytes) {
        value = static_cast<uint8_t>(byteDistribution(rng));
    }
    xt::xarray<float> exactFloats = xt::cast<float>(bytes);
    xt::xarray<float> roundedFloats = exactFloats;
    for(auto& value : roundedFloats) {
        value += offsetDistribution(rng);
    }
    // Out of range values are clamped: below 0 gives 0, above 255 gives 255.
    roundedFloats.flat(0) = -20.0f;
    bytes.flat(0) = 0;
    roundedFloats.flat(1) = 300.0f;
    bytes.flat(1) = 255;
    exactFloats.flat(0) = 0.0f;
    exactFloats.flat(1) = 255.0f;

    inputQueue->send(tensorMessage(bytes));
    const auto quantizedOnHost = outputBytes(outputQueue);
    inputQueue->send(tensorMessage(bytes));
    REQUIRE(outputBytes(outputQueue) == quantizedOnHost);

    inputQueue->send(tensorMessage(exactFloats, dai::TensorInfo::DataType::FP16));
    CHECK(outputBytes(outputQueue) == quantizedOnHost);

    inputQueue->send(tensorMessage(exactFloats, dai::TensorInfo::DataType::FP32));
    CHECK(outputBytes(outputQueue) == quantizedOnHost);

    inputQueue->send(tensorMessage(roundedFloats, dai::TensorInfo::DataType::FP32));
    CHECK(outputBytes(outputQueue) == quantizedOnHost);
}
