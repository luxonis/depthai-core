#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

bool isRvc4(dai::Pipeline& pipeline) {
    return pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4;
}

std::string outputDigest(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto output = queue->get<dai::NNData>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(output != nullptr);
    const auto data = output->getData();
    uint64_t hash = 14695981039346656037ULL;
    for(const auto byte : data) {
        hash = (hash ^ byte) * 1099511628211ULL;
    }
    return std::to_string(data.size()) + " bytes, FNV-1a " + std::to_string(hash);
}

template <typename T>
std::shared_ptr<dai::NNData> tensorMessage(const std::string& name, const xt::xarray<T>& tensor, dai::TensorInfo::DataType dataType) {
    auto message = std::make_shared<dai::NNData>();
    message->addTensor(name, tensor, dataType);
    return message;
}

std::shared_ptr<dai::Buffer> rawBuffer(const xt::xarray<uint8_t>& tensor) {
    auto buffer = std::make_shared<dai::Buffer>();
    buffer->setData(std::vector<uint8_t>(tensor.begin(), tensor.end()));
    return buffer;
}

std::shared_ptr<dai::ImgFrame> bgrFrame(const xt::xarray<uint8_t>& nhwc, dai::ImgFrame::Type type = dai::ImgFrame::Type::BGR888i) {
    const auto height = static_cast<unsigned int>(nhwc.shape()[1]);
    const auto width = static_cast<unsigned int>(nhwc.shape()[2]);
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(width, height);
    frame->setStride(type == dai::ImgFrame::Type::BGR888p ? width : width * 3);
    frame->setData(std::vector<uint8_t>(nhwc.begin(), nhwc.end()));
    return frame;
}

std::shared_ptr<dai::ImgFrame> grayFrame(const xt::xarray<uint8_t>& nhwc, dai::ImgFrame::Type type = dai::ImgFrame::Type::GRAY8) {
    const auto height = static_cast<unsigned int>(nhwc.shape()[1]);
    const auto width = static_cast<unsigned int>(nhwc.shape()[2]);
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(width, height);
    frame->setStride(width);
    frame->setData(std::vector<uint8_t>(nhwc.begin(), nhwc.end()));
    return frame;
}

xt::xarray<uint8_t> randomBytes(const std::vector<size_t>& shape, std::mt19937& rng) {
    std::uniform_int_distribution<int> byteDistribution(0, 255);
    xt::xarray<uint8_t> bytes(shape);
    for(auto& value : bytes) {
        value = static_cast<uint8_t>(byteDistribution(rng));
    }
    return bytes;
}

struct SingleInputNetwork {
    std::shared_ptr<dai::InputQueue> input;
    std::shared_ptr<dai::MessageQueue> output;
    std::vector<size_t> shape;
};

SingleInputNetwork startDncnn3(dai::Pipeline& pipeline, int inferenceThreads, bool useInputsMap) {
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"luxonis/dncnn3:320x240", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());
    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    nn->setNumInferenceThreads(inferenceThreads);
    auto input = useInputsMap ? nn->inputs["image"].createInputQueue() : nn->input.createInputQueue();
    SingleInputNetwork network{input, nn->out.createOutputQueue(), {1, static_cast<size_t>(inputSize->second), static_cast<size_t>(inputSize->first), 1}};
    pipeline.start();
    return network;
}

SingleInputNetwork startYolov6Nano(dai::Pipeline& pipeline) {
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());
    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    SingleInputNetwork network{
        nn->input.createInputQueue(), nn->out.createOutputQueue(), {1, static_cast<size_t>(inputSize->second), static_cast<size_t>(inputSize->first), 3}};
    pipeline.start();
    return network;
}

}  // namespace

TEST_CASE("RVC4 NeuralNetwork model loading paths", "[rvc4]") {
    std::vector<dai::DeviceModelZoo> supportedDeviceModels;
    {
        dai::Pipeline discoveryPipeline;
        const auto device = discoveryPipeline.getDefaultDevice();
        if(device->getPlatform() != dai::Platform::RVC4) {
            SKIP("RVC4-only test");
        }
        supportedDeviceModels = device->getSupportedDeviceModels();
    }
    REQUIRE_FALSE(supportedDeviceModels.empty());

    const dai::NNModelDescription description{"yolov6-nano", "RVC4"};
    const auto archivePath = dai::getModelFromZoo(description);
    const dai::NNArchive archive{archivePath};
    const auto modelData = archive.getOtherModelFormat();
    REQUIRE(modelData.has_value());

    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());
    auto inputType = dai::ImgFrame::Type::BGR888i;
    const auto modelInputType = archive.getConfig<dai::nn_archive::v1::Config>().model.inputs[0].preprocessing.daiType;
    if(modelInputType.has_value()) {
        const auto convertedInputType = magic_enum::enum_cast<dai::ImgFrame::Type>(*modelInputType);
        REQUIRE(convertedInputType.has_value());
        inputType = *convertedInputType;
    }

    auto inputFrame = std::make_shared<dai::ImgFrame>();
    cv::Mat frame(inputSize->second, inputSize->first, CV_8UC3, cv::Scalar(0, 255, 0));
    inputFrame->setCvFrame(frame, inputType);

    const std::filesystem::path directModelPath =
        std::filesystem::temp_directory_path()
        / ("depthai-rvc4-model-loading-test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".dlc");
    {
        std::ofstream modelFile(directModelPath, std::ios::binary | std::ios::trunc);
        REQUIRE(modelFile.is_open());
        modelFile.write(reinterpret_cast<const char*>(modelData->data()), static_cast<std::streamsize>(modelData->size()));
        REQUIRE(modelFile.good());
    }

    const auto startPipeline = [&inputFrame](const std::string& path, const auto& configure, bool runInference = false) {
        INFO(path);
        dai::Pipeline pipeline;
        auto neuralNetwork = pipeline.create<dai::node::NeuralNetwork>();
        configure(neuralNetwork);

        auto inputQueue = neuralNetwork->input.createInputQueue();
        auto outputQueue = neuralNetwork->out.createOutputQueue();
        pipeline.start();
        REQUIRE(pipeline.isRunning());
        if(runInference) {
            inputQueue->send(inputFrame);
            REQUIRE(outputQueue->get<dai::NNData>() != nullptr);
        }
        pipeline.stop();
        pipeline.wait();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    };

    startPipeline("setModelPath(.dlc)", [&directModelPath](const auto& neuralNetwork) { neuralNetwork->setModelPath(directModelPath); }, true);
    startPipeline("setOtherModelFormat(.dlc)", [&directModelPath](const auto& neuralNetwork) { neuralNetwork->setOtherModelFormat(directModelPath); }, true);
    startPipeline("setOtherModelFormat(vector)", [&modelData](const auto& neuralNetwork) { neuralNetwork->setOtherModelFormat(*modelData); }, true);
    startPipeline("setModelPath(NNArchive)", [&archivePath](const auto& neuralNetwork) { neuralNetwork->setModelPath(archivePath); }, true);
    startPipeline("setNNArchive(NNArchive)", [&archive](const auto& neuralNetwork) { neuralNetwork->setNNArchive(archive); }, true);
    startPipeline("setFromModelZoo", [&description](const auto& neuralNetwork) { neuralNetwork->setFromModelZoo(description, true); }, true);

    for(const auto model : supportedDeviceModels) {
        INFO(magic_enum::enum_name(model));
        startPipeline("setModelFromDeviceZoo", [model](const auto& neuralNetwork) { neuralNetwork->setModelFromDeviceZoo(model); });
    }

    std::error_code ec;
    std::filesystem::remove(directModelPath, ec);
}

TEST_CASE("RVC4 NeuralNetwork reports a model that the selected runtime cannot build", "[rvc4]") {
    const bool validContainer = GENERATE(true, false);
    CAPTURE(validContainer);
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC4) {
        SKIP("RVC4-only test: the SNPE runtime is selected with the backend property 'runtime'");
    }
    {
        dai::Pipeline p(device);
        auto nn = p.create<dai::node::NeuralNetwork>();
        if(validContainer) {
            nn->setModelPath(dai::getModelFromZoo(dai::NNModelDescription{"depthai-test-models/simple-concatenate-model", device->getPlatformAsString()}));
            nn->setBackendProperties({{"runtime", "cpu"}});
        } else {
            nn->setOtherModelFormat(std::vector<uint8_t>{1});
        }
        auto inputQueue = nn->input.createInputQueue();
        auto outputQueue = nn->out.createOutputQueue();

        std::string message;
        try {
            p.start();
        } catch(const std::runtime_error& e) {
            message = e.what();
        }
        const std::string prefix = validContainer ? "Couldn't build the model for the cpu" : "Could not load the container";
        REQUIRE_THAT(message, Catch::Matchers::ContainsSubstring(prefix));
        if(validContainer) {
            const auto reasonStart = message.find("runtime: ", message.find(prefix));
            REQUIRE(reasonStart != std::string::npos);
            INFO(message);
            REQUIRE(message.size() > reasonStart + std::string("runtime: ").size());
        }
    }
    REQUIRE_FALSE(device->isClosed());
    REQUIRE_NOTHROW(device->getConnectedCameras());
}

TEST_CASE("RVC4 NeuralNetwork main input gives the same output for an ImgFrame, a U8F, FP16 or FP32 NNData and a raw Buffer with the same values", "[rvc4]") {
    dai::Pipeline pipeline;
    if(!isRvc4(pipeline)) {
        SKIP("RVC4-only test");
    }
    auto network = startYolov6Nano(pipeline);
    std::mt19937 rng(1);
    const auto bytes = randomBytes(network.shape, rng);
    const xt::xarray<float> floats = xt::cast<float>(bytes);

    network.input->send(tensorMessage("images", bytes, dai::TensorInfo::DataType::U8F));
    const auto reference = outputDigest(network.output);
    network.input->send(tensorMessage("images", bytes, dai::TensorInfo::DataType::U8F));
    REQUIRE(outputDigest(network.output) == reference);

    network.input->send(bgrFrame(bytes));
    CHECK(outputDigest(network.output) == reference);
    network.input->send(tensorMessage("images", floats, dai::TensorInfo::DataType::FP16));
    CHECK(outputDigest(network.output) == reference);
    network.input->send(tensorMessage("images", floats, dai::TensorInfo::DataType::FP32));
    CHECK(outputDigest(network.output) == reference);
    network.input->send(rawBuffer(bytes));
    CHECK(outputDigest(network.output) == reference);

    const auto sendImage = [&](std::vector<uint8_t> data, size_t stride, size_t offset) {
        auto frame = bgrFrame(bytes);
        frame->setData(std::move(data));
        frame->setStride(static_cast<unsigned int>(stride));
        frame->fb.p1Offset = static_cast<unsigned int>(offset);
        network.input->send(frame);
    };
    const size_t rowBytes = network.shape[2] * 3;
    for(const auto& [stride, offset] : std::vector<std::pair<size_t, size_t>>{{rowBytes + 64, 0}, {rowBytes + 64, 128}, {rowBytes, 128}}) {
        CAPTURE(stride, offset);
        std::vector<uint8_t> padded(offset + stride * network.shape[1], 0xFF);
        for(size_t row = 0; row < network.shape[1]; ++row) {
            std::copy_n(bytes.begin() + row * rowBytes, rowBytes, padded.begin() + offset + row * stride);
        }
        sendImage(std::move(padded), stride, offset);
        CHECK(outputDigest(network.output) == reference);
    }

    // Packed data with a stride field that cannot describe it is read as packed (programs that worked before the stride was read)
    REQUIRE(network.shape[2] == 512);
    for(const auto& [stride, extraBytes] : std::vector<std::pair<size_t, size_t>>{{512, 0}, {1920 * 3, 0}, {512 * 3 + 1, 0}, {512, 4096}}) {
        CAPTURE(stride, extraBytes);
        std::vector<uint8_t> packed(bytes.begin(), bytes.end());
        packed.resize(packed.size() + extraBytes, 0xFF);
        sendImage(std::move(packed), stride, 0);
        CHECK(outputDigest(network.output) == reference);
    }
}

TEST_CASE("RVC4 NeuralNetwork accepts GRAY8 and RAW8 frames for a single-channel model", "[rvc4]") {
    dai::Pipeline pipeline;
    if(!isRvc4(pipeline)) {
        SKIP("RVC4-only test");
    }
    const bool useInputsMap = GENERATE(false, true);
    auto network = startDncnn3(pipeline, 1, useInputsMap);
    std::mt19937 rng(1);
    const auto bytes = randomBytes(network.shape, rng);

    network.input->send(tensorMessage("image", bytes, dai::TensorInfo::DataType::U8F));
    const auto reference = outputDigest(network.output);

    network.input->send(grayFrame(bytes));
    CHECK(outputDigest(network.output) == reference);
    network.input->send(grayFrame(bytes, dai::ImgFrame::Type::RAW8));
    CHECK(outputDigest(network.output) == reference);
}

TEST_CASE("RVC4 NeuralNetwork reports the frame type and channel count for a rejected color frame", "[rvc4]") {
    dai::Pipeline pipeline;
    if(!isRvc4(pipeline)) {
        SKIP("RVC4-only test");
    }
    struct Rejection {
        std::mutex mutex;
        std::optional<std::string> message;
        std::condition_variable logged;
    };
    auto rejection = std::make_shared<Rejection>();
    pipeline.getDefaultDevice()->addLogCallback([rejection](const dai::LogMessage& message) {
        if(message.payload.find("Node threw exception") == std::string::npos) return;
        std::lock_guard<std::mutex> lock(rejection->mutex);
        if(!rejection->message) rejection->message = message.payload;
        rejection->logged.notify_all();
    });
    const bool useInputsMap = GENERATE(false, true);
    const auto frameType = GENERATE(dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::BGR888p);
    auto network = startDncnn3(pipeline, 2, useInputsMap);
    std::mt19937 rng(1);
    const auto colorBytes = randomBytes({network.shape[0], network.shape[1], network.shape[2], 3}, rng);

    network.input->send(bgrFrame(colorBytes, frameType));

    std::string rejectionMessage;
    {
        std::unique_lock<std::mutex> lock(rejection->mutex);
        REQUIRE(rejection->logged.wait_for(lock, std::chrono::seconds(10), [&] { return rejection->message.has_value(); }));
        rejectionMessage = *rejection->message;
    }
    const std::string typeName{magic_enum::enum_name(frameType)};
    CHECK_THAT(rejectionMessage, Catch::Matchers::ContainsSubstring("Cannot use " + typeName + " for a 1-channel model input"));

    pipeline.stop();
}

TEST_CASE("RVC4 NeuralNetwork rounds a float input half away from zero, clamps it to the input range and maps NaN to 0", "[rvc4]") {
    dai::Pipeline pipeline;
    if(!isRvc4(pipeline)) {
        SKIP("RVC4-only test");
    }
    auto network = startYolov6Nano(pipeline);
    const float infinity = std::numeric_limits<float>::infinity();
    std::mt19937 rng(2);
    std::uniform_int_distribution<int> levelDistribution(0, 254);
    std::uniform_real_distribution<float> offsetDistribution(-0.4f, 0.4f);
    xt::xarray<uint8_t> expected(network.shape);
    xt::xarray<float> values(network.shape);
    for(size_t i = 0; i < values.size(); ++i) {
        const int level = levelDistribution(rng);
        switch(i % 5) {
            case 0:
                values.flat(i) = static_cast<float>(level) + offsetDistribution(rng);
                expected.flat(i) = static_cast<uint8_t>(level);
                break;
            case 1:
                values.flat(i) = static_cast<float>(level) + 0.5f;
                expected.flat(i) = static_cast<uint8_t>(level + 1);
                break;
            case 2:
                values.flat(i) = i % 10 == 2 ? -infinity : -0.6f - static_cast<float>(level);
                expected.flat(i) = 0;
                break;
            case 3:
                values.flat(i) = i % 10 == 3 ? infinity : 255.6f + static_cast<float>(level);
                expected.flat(i) = 255;
                break;
            default:
                values.flat(i) = std::numeric_limits<float>::quiet_NaN();
                expected.flat(i) = 0;
                break;
        }
    }

    network.input->send(tensorMessage("images", expected, dai::TensorInfo::DataType::U8F));
    const auto reference = outputDigest(network.output);
    network.input->send(tensorMessage("images", values, dai::TensorInfo::DataType::FP32));
    CHECK(outputDigest(network.output) == reference);
}

TEST_CASE("RVC4 NeuralNetwork quantizes a float input with the scale and zero point of the model input", "[rvc4]") {
    const bool useInputsMap = GENERATE(true, false);
    dai::Pipeline pipeline;
    if(!isRvc4(pipeline)) {
        SKIP("RVC4-only test");
    }
    constexpr float textsScale = 0.0039256965f;
    constexpr int textsZeroPoint = 90;
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"luxonis/yolo-world-l:640x640-host-decoding:a6752b0", "RVC4"})};

    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    std::shared_ptr<dai::InputQueue> mainQueue;
    std::shared_ptr<dai::InputQueue> imagesQueue;
    std::shared_ptr<dai::InputQueue> textsQueue;
    if(useInputsMap) {
        imagesQueue = nn->inputs["images"].createInputQueue();
        textsQueue = nn->inputs["texts"].createInputQueue();
    } else {
        mainQueue = nn->input.createInputQueue();
    }
    auto outputQueue = nn->out.createOutputQueue();
    pipeline.start();

    std::mt19937 rng(7);
    std::uniform_int_distribution<int> byteDistribution(0, 255);
    std::uniform_real_distribution<float> offsetDistribution(-0.3f, 0.3f);
    const auto image = randomBytes({1, 640, 640, 3}, rng);
    const std::vector<size_t> textsShape{1, 512, 80};
    xt::xarray<uint8_t> textsQuantized(textsShape);
    xt::xarray<uint8_t> textsQuantizedWithoutZeroPoint(textsShape);
    xt::xarray<float> texts(textsShape);
    for(size_t i = 0; i < texts.size(); ++i) {
        const int quantized = byteDistribution(rng);
        textsQuantized.flat(i) = static_cast<uint8_t>(quantized);
        textsQuantizedWithoutZeroPoint.flat(i) = static_cast<uint8_t>(std::max(quantized - textsZeroPoint, 0));
        texts.flat(i) = (static_cast<float>(quantized - textsZeroPoint) + offsetDistribution(rng)) * textsScale;
    }
    texts.flat(0) = -1.0f;
    textsQuantized.flat(0) = 0;
    texts.flat(1) = 2.0f;
    textsQuantized.flat(1) = 255;

    auto run = [&](const auto& textsTensor, dai::TensorInfo::DataType textsDataType) {
        auto textsMessage = tensorMessage("texts", textsTensor, textsDataType);
        if(useInputsMap) {
            imagesQueue->send(tensorMessage("images", image, dai::TensorInfo::DataType::U8F));
            textsQueue->send(textsMessage);
        } else {
            textsMessage->addTensor("images", image, dai::TensorInfo::DataType::U8F);
            mainQueue->send(textsMessage);
        }
        return outputDigest(outputQueue);
    };

    const auto quantizedOnHost = run(textsQuantized, dai::TensorInfo::DataType::U8F);
    REQUIRE(run(textsQuantizedWithoutZeroPoint, dai::TensorInfo::DataType::U8F) != quantizedOnHost);
    CHECK(run(texts, dai::TensorInfo::DataType::FP16) == quantizedOnHost);
    CHECK(run(texts, dai::TensorInfo::DataType::FP32) == quantizedOnHost);

    if(useInputsMap) {
        imagesQueue->send(bgrFrame(image));
        textsQueue->send(tensorMessage("texts", textsQuantized, dai::TensorInfo::DataType::U8F));
        CHECK(outputDigest(outputQueue) == quantizedOnHost);
        imagesQueue->send(rawBuffer(image));
        textsQueue->send(rawBuffer(textsQuantized));
        CHECK(outputDigest(outputQueue) == quantizedOnHost);
    }
}

TEST_CASE("RVC4 NeuralNetwork runs multiple networks and inference threads after releasing model buffers", "[rvc4]") {
    dai::Pipeline pipeline;
    if(!isRvc4(pipeline)) {
        SKIP("RVC4-only test");
    }
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());

    auto nnSingle = pipeline.create<dai::node::NeuralNetwork>();
    nnSingle->setNNArchive(archive);
    nnSingle->setNumInferenceThreads(1);

    auto nnMulti = pipeline.create<dai::node::NeuralNetwork>();
    nnMulti->setNNArchive(archive);
    nnMulti->setNumInferenceThreads(2);

    auto singleIn = nnSingle->input.createInputQueue();
    auto singleOut = nnSingle->out.createOutputQueue();
    auto multiIn = nnMulti->input.createInputQueue();
    auto multiOut = nnMulti->out.createOutputQueue();

    pipeline.start();

    std::mt19937 rng(11);
    const std::vector<size_t> shape{1, static_cast<size_t>(inputSize->second), static_cast<size_t>(inputSize->first), 3};
    const auto bytes = randomBytes(shape, rng);
    const auto frame = bgrFrame(bytes);

    singleIn->send(frame);
    const auto reference = outputDigest(singleOut);

    for(int i = 0; i < 4; ++i) {
        singleIn->send(frame);
        multiIn->send(frame);
        CHECK(outputDigest(singleOut) == reference);
        CHECK(outputDigest(multiOut) == reference);
    }
}

TEST_CASE("RVC4 multi-threaded NeuralNetwork stops cleanly without deadlocking", "[rvc4]") {
    std::optional<dai::NNArchive> archive;
    std::shared_ptr<dai::ImgFrame> frame;

    for(const bool burstBeforeStop : {false, true}) {
        CAPTURE(burstBeforeStop);
        dai::Pipeline pipeline;
        if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
            SKIP("RVC4-only test");
        }
        if(!archive) {
            archive.emplace(dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"}));
            const auto inputSize = archive->getInputSize();
            REQUIRE(inputSize.has_value());
            std::mt19937 rng(19);
            const std::vector<size_t> shape{1, static_cast<size_t>(inputSize->second), static_cast<size_t>(inputSize->first), 3};
            frame = bgrFrame(randomBytes(shape, rng));
        }

        auto nn = pipeline.create<dai::node::NeuralNetwork>();
        nn->setNNArchive(*archive);
        nn->setNumInferenceThreads(2);
        auto inQ = nn->input.createInputQueue();
        auto outQ = nn->out.createOutputQueue(2, false);

        pipeline.start();
        inQ->send(frame);
        REQUIRE_FALSE(outputDigest(outQ).empty());

        if(burstBeforeStop) {
            for(int i = 0; i < 4; ++i) {
                inQ->send(frame);
            }
        }

        const auto stopStart = std::chrono::steady_clock::now();
        pipeline.stop();
        pipeline.wait();
        const auto stopElapsed = std::chrono::steady_clock::now() - stopStart;
        CHECK(stopElapsed < std::chrono::seconds(20));
        REQUIRE_FALSE(pipeline.isRunning());
    }
}

TEST_CASE("RVC4 multi-threaded NeuralNetwork unwinds cleanly on invalid input without deadlocking", "[rvc4]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("RVC4-only test");
    }
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());

    std::mt19937 rng(23);
    const std::vector<size_t> shape{1, static_cast<size_t>(inputSize->second), static_cast<size_t>(inputSize->first), 3};
    const auto validFrame = bgrFrame(randomBytes(shape, rng));
    auto undersizedBuffer = std::make_shared<dai::Buffer>();
    undersizedBuffer->setData(std::vector<uint8_t>(16, 0x5A));

    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    nn->setNumInferenceThreads(2);
    auto inQ = nn->input.createInputQueue();
    auto outQ = nn->out.createOutputQueue(4, false);

    pipeline.start();
    inQ->send(validFrame);
    REQUIRE_FALSE(outputDigest(outQ).empty());

    // Trigger an exception in one worker (undersized buffer) while a sibling worker queues behind it.
    // Shutdown initiated by stopPipeline() may close the input/output queues before the follow-up sends complete.
    bool timedOut = false;
    try {
        inQ->send(undersizedBuffer);
        inQ->send(validFrame);
        inQ->send(validFrame);
        (void)outQ->get<dai::NNData>(std::chrono::seconds(3), timedOut);
    } catch(const dai::MessageQueue::QueueException&) {
    }

    const auto stopStart = std::chrono::steady_clock::now();
    pipeline.stop();
    pipeline.wait();
    const auto stopElapsed = std::chrono::steady_clock::now() - stopStart;
    CHECK(stopElapsed < std::chrono::seconds(20));
    REQUIRE_FALSE(pipeline.isRunning());
}
