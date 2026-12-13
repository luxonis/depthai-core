#include <fp16/fp16.h>

#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstring>
#include <limits>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"

namespace {
#ifdef DETECTION_PARSER_TEST_DEVICE
constexpr bool TEST_ON_DEVICE = true;
#else
constexpr bool TEST_ON_DEVICE = false;
#endif

std::shared_ptr<dai::NNData> makeDetections(bool yolo) {
    auto data = std::make_shared<dai::NNData>();
    dai::TensorInfo info;
    info.name = yolo ? "output_yolo" : "detections";
    info.order = dai::TensorInfo::StorageOrder::NCHW;
    info.dataType = dai::TensorInfo::DataType::FP16;
    info.numDimensions = 4;
    info.dims = yolo ? std::vector<unsigned>{1, 6, 1, 2} : std::vector<unsigned>{1, 1, 2, 7};
    info.strides = yolo ? std::vector<unsigned>{24, 4, 4, 2} : std::vector<unsigned>{28, 28, 14, 2};
    const std::vector<float> values = yolo ? std::vector<float>{0.5f, 1, 0.5f, 0.5f, 1, 0.5f, 0.5f, 0.5f, 1, 1, 0.75f, 0.5f}
                                           : std::vector<float>{0, 0, 0.75f, 0, 0, 0.75f, 1, 0, 0, 0.5f, 0.25f, 0, 1, 1};
    auto bytes = data->emplaceTensor(info);
    for(size_t i = 0; i < values.size(); ++i) {
        const auto value = fp16_ieee_from_fp32_value(values[i]);
        std::memcpy(bytes.data() + i * sizeof(value), &value, sizeof(value));
    }
    data->transformation = dai::ImgTransformation(16, 8);
    return data;
}

// A native tensor can lock its backing allocation on every getData().
struct CountedMemory : dai::VectorMemory {
    mutable size_t accesses = 0;
    size_t getSize() const override {
        return size();
    }
    dai::span<uint8_t> getData() override {
        ++accesses;
        return VectorMemory::getData();
    }
    dai::span<const uint8_t> getData() const override {
        ++accesses;
        return VectorMemory::getData();
    }
};

std::shared_ptr<dai::NNData> makeOverlappingBoxes(bool planar, float scale, const std::shared_ptr<CountedMemory>& memory) {
    auto data = std::make_shared<dai::NNData>();
    memory->resize(64);  // Exercise a nonzero layer offset.
    data->data = memory;
    dai::TensorInfo info;
    info.name = "output_yolo";
    info.order = planar ? dai::TensorInfo::StorageOrder::NCHW : dai::TensorInfo::StorageOrder::NHWC;
    info.dataType = dai::TensorInfo::DataType::FP16;
    info.numDimensions = 4;
    info.dims = planar ? std::vector<unsigned>{1, 7, 1, 4} : std::vector<unsigned>{1, 1, 4, 7};
    info.strides = planar ? std::vector<unsigned>{56, 8, 8, 2} : std::vector<unsigned>{56, 56, 14, 2};
    info.qpScale = scale;
    auto bytes = data->emplaceTensor(info);
    // Left, top, right, bottom, objectness and two class probabilities.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::array<std::array<float, 7>, 4> cells = {{{0.5f, 0.5f, 1, 0.5f, 1, nan, 0.875f},
                                                        {1, 0.5f, 0.5f, 0.5f, 1, 0.75f, 0},
                                                        {1.5f, 0.5f, 0, 0.5f, 1, 0.625f, 0.625f},
                                                        {0.5f, 0.5f, 0.5f, 0.5f, 1, -1, 0.25f}}};
    for(size_t col = 0; col < cells.size(); ++col) {
        for(size_t c = 0; c < cells[col].size(); ++c) {
            const auto bits = fp16_ieee_from_fp32_value(cells[col][c] / scale);
            const auto index = planar ? c * 4 + col : col * 7 + c;
            std::memcpy(bytes.data() + index * sizeof(bits), &bits, sizeof(bits));
        }
    }
    data->transformation = dai::ImgTransformation(32, 8);
    memory->accesses = 0;
    return data;
}
}  // namespace

TEST_CASE("DetectionParser updates runtime thresholds", "[detection-parser-runtime]") {
    const bool yolo = GENERATE(false, true);
    const bool syncConfig = GENERATE(false, true);
    dai::Pipeline pipeline(TEST_ON_DEVICE);
    auto parser = pipeline.create<dai::node::DetectionParser>();
    parser->setRunOnHost(!TEST_ON_DEVICE);
    parser->setNNFamily(yolo ? DetectionNetworkType::YOLO : DetectionNetworkType::MOBILENET);
    parser->setInputImageSize(16, 8);
    parser->setNumClasses(1);
    parser->setCoordinateSize(4);
    parser->setSubtype("yolov6r2");
    parser->setStrides({8});
    parser->setConfidenceThreshold(0.25f);
    parser->setIouThreshold(0.3f);
    parser->inputConfig.setWaitForMessage(syncConfig);
    auto input = parser->input.createInputQueue();
    auto configInput = TEST_ON_DEVICE ? parser->inputConfig.createInputQueue() : nullptr;
    auto output = parser->out.createOutputQueue();
    auto config = std::make_shared<dai::DetectionParserConfig>(*parser->initialConfig);
    auto data = makeDetections(yolo);
    pipeline.start();

    auto sendConfig = [&]() {
        auto snapshot = std::make_shared<dai::DetectionParserConfig>(*config);
        if(TEST_ON_DEVICE) {
            configInput->send(snapshot);
        } else {
            // Deliver before the next frame without an InputQueue forwarding thread.
            parser->inputConfig.send(snapshot);
        }
    };
    auto getOutput = [&]() {
        bool timedOut = false;
        auto result = output->get<dai::ImgDetections>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(result != nullptr);
        return result;
    };

    // In synchronous mode, a tensor alone must not produce a result.
    if(syncConfig) {
        input->send(data);
        bool timedOut = false;
        REQUIRE(output->get<dai::ImgDetections>(std::chrono::milliseconds(100), timedOut) == nullptr);
        REQUIRE(timedOut);
        sendConfig();
        auto first = getOutput();
        REQUIRE(first->detections.size() == (yolo ? 1 : 2));
    }

    auto checkCount = [&](size_t expected, bool updateConfig) {
        if(updateConfig && !syncConfig) {
            sendConfig();
            if(!TEST_ON_DEVICE) {
                // Wake a parser that may have checked for config before blocking on its input.
                input->send(data);
                getOutput();
            }
        }
        // Only device transport still needs retries for asynchronous config delivery.
        const int attempts = TEST_ON_DEVICE && !syncConfig ? 3 : 1;
        for(int attempt = 0; attempt < attempts; ++attempt) {
            if(syncConfig) sendConfig();
            input->send(data);
            auto result = getOutput();
            if(result->detections.size() == expected || attempt == attempts - 1) {
                REQUIRE(result->detections.size() == expected);
                break;
            }
        }
    };
    checkCount(yolo ? 1 : 2, false);
    config->setConfidenceThreshold(0.9f);
    checkCount(0, true);
    checkCount(0, false);  // Updated thresholds persist without another config.
    config->setConfidenceThreshold(0.25f);
    config->setIouThreshold(0.8f);
    checkCount(2, true);
    // Runtime messages do not overwrite startup configuration.
    REQUIRE(parser->getConfidenceThreshold() == Catch::Approx(0.25f));
    REQUIRE(parser->getIouThreshold() == Catch::Approx(0.3f));
}

TEST_CASE("YOLO keeps the highest scoring independent boxes across layouts", "[detection-parser-runtime]") {
    dai::Pipeline pipeline(TEST_ON_DEVICE);
    if(TEST_ON_DEVICE && pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        SKIP("RVC2 firmware uses its own YOLO parser without NHWC and scaled FP16 support");
    }

    // At IoU 0.5 the first box suppresses the second, even across labels. The
    // suppressed box must not suppress the third. The fourth is disjoint.
    auto parser = pipeline.create<dai::node::DetectionParser>();
    parser->setRunOnHost(!TEST_ON_DEVICE);
    parser->setNNFamily(DetectionNetworkType::YOLO);
    parser->setInputImageSize(32, 8);
    parser->setNumClasses(2);
    parser->setCoordinateSize(4);
    parser->setSubtype("yolov6r2");
    parser->setStrides({8});
    parser->setConfidenceThreshold(0.25f);
    parser->setIouThreshold(0.5f);
    auto input = parser->input.createInputQueue();
    auto output = parser->out.createOutputQueue();
    pipeline.start();

    for(bool planar : {true, false}) {
        for(float scale : {1.0f, 0.5f}) {
            CAPTURE(planar, scale);
            auto memory = std::make_shared<CountedMemory>();
            auto data = makeOverlappingBoxes(planar, scale, memory);
            input->send(data);
            bool timedOut = false;
            auto result = output->get<dai::ImgDetections>(std::chrono::seconds(5), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(result);
            const auto& boxes = result->detections;
            REQUIRE(boxes.size() == 3);
            REQUIRE(boxes[0].label == 1);
            REQUIRE(boxes[0].confidence == 0.875f);
            REQUIRE(boxes[1].label == 0);
            REQUIRE(boxes[1].confidence == 0.625f);
            REQUIRE(boxes[1].xmin == 0.25f);
            REQUIRE(boxes[2].label == 1);
            REQUIRE(boxes[2].confidence == 0.25f);
            if(!TEST_ON_DEVICE) REQUIRE(memory->accesses == 1);
        }
    }
}

TEST_CASE("DetectionParserConfig serialization roundtrip", "[detection-parser-runtime]") {
    auto config = std::make_shared<dai::DetectionParserConfig>();
    config->setConfidenceThreshold(0.65f);
    config->setIouThreshold(0.4f);
    config->setSequenceNum(42);
    config->setTimestamp(std::chrono::steady_clock::now());
    std::shared_ptr<dai::DetectionParserConfig> result;
    if(TEST_ON_DEVICE) {
        dai::Pipeline pipeline;
        auto gate = pipeline.create<dai::node::Gate>();
        auto input = gate->input.createInputQueue();
        auto output = gate->output.createOutputQueue();
        pipeline.start();
        input->send(config);
        bool timedOut = false;
        result = output->get<dai::DetectionParserConfig>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
    } else {
        auto serialized = dai::StreamMessageParser::serializeMetadata(config);
        streamPacketDesc_t packet{};
        packet.data = serialized.data();
        packet.length = serialized.size();
        result = std::dynamic_pointer_cast<dai::DetectionParserConfig>(dai::StreamMessageParser::parseMessage(&packet));
    }
    REQUIRE(result != nullptr);
    REQUIRE(result->getConfidenceThreshold() == Catch::Approx(0.65f));
    REQUIRE(result->getIouThreshold() == Catch::Approx(0.4f));
    REQUIRE(result->getSequenceNum() == 42);
    REQUIRE(result->getTimestamp() == config->getTimestamp());
}

TEST_CASE("DetectionParser initialConfig is serialized in startup properties", "[detection-parser-runtime]") {
    dai::Pipeline pipeline(false);
    auto parser = pipeline.create<dai::node::DetectionParser>();
    parser->setNNFamily(DetectionNetworkType::YOLO);
    parser->setNumClasses(5);
    parser->setConfidenceThreshold(0.25f);
    parser->setIouThreshold(0.3f);
    REQUIRE(parser->initialConfig->getConfidenceThreshold() == Catch::Approx(0.25f));
    REQUIRE(parser->initialConfig->getIouThreshold() == Catch::Approx(0.3f));
    parser->initialConfig->setConfidenceThreshold(0.65f);
    parser->initialConfig->setIouThreshold(0.8f);
    dai::DetectionParserProperties restored;
    dai::utility::deserialize(dai::utility::serialize(parser->getProperties()), restored);
    REQUIRE(restored.parser.confidenceThreshold == Catch::Approx(0.65f));
    REQUIRE(restored.parser.iouThreshold == Catch::Approx(0.8f));
    REQUIRE(restored.parser.nnFamily == DetectionNetworkType::YOLO);
    REQUIRE(restored.parser.classes == 5);
}

TEST_CASE("Detection networks preserve their default parser confidence", "[detection-parser-runtime]") {
    auto network = dai::node::DetectionNetwork::create(nullptr);
    auto spatialNetwork = dai::node::SpatialDetectionNetwork::create(nullptr);
    REQUIRE(network->getConfidenceThreshold() == Catch::Approx(0.5f));
    REQUIRE(spatialNetwork->getConfidenceThreshold() == Catch::Approx(0.5f));
}
