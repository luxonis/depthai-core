#include <fp16/fp16.h>
#include <spdlog/async.h>
#include <spdlog/sinks/null_sink.h>

#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <opencv2/core.hpp>
#include <random>

#include "depthai/depthai.hpp"
#include "pipeline/utilities/DetectionParser/DetectionParserUtils.hpp"
#include "pipeline/utilities/SegmentationParser/SegmentationParserUtils.hpp"

using dai::utilities::DetectionParserUtils::DetectionCandidate;

namespace {
cv::Mat decode(const xt::xarray<float>& protoValues, int inputWidth, int inputHeight, std::vector<DetectionCandidate> candidates) {
    dai::NNData nnData;
    nnData.addTensor("proto", protoValues);
    nnData.addTensor("mask_0", xt::xarray<float>(xt::ones<float>({1, 1, 1, 1})));
    nnData.transformation = dai::ImgTransformation(inputWidth, inputHeight);

    dai::DetectionParserProperties properties;
    properties.parser.strides = {8};
    auto pool = std::make_shared<spdlog::details::thread_pool>(8, 1);
    auto logger = std::make_shared<spdlog::async_logger>("test", std::make_shared<spdlog::sinks::null_sink_mt>(), pool);

    dai::ImgDetections out;
    dai::utilities::DetectionParserUtils::segmentationDecode(nnData, candidates, out, properties, logger);
    auto mask = out.getCvSegmentationMask();
    REQUIRE(mask.has_value());
    REQUIRE(mask->rows == inputHeight);
    REQUIRE(mask->cols == inputWidth);
    return *mask;
}

DetectionCandidate box(float x0, float y0, float x1, float y1) {
    return DetectionCandidate{x0, y0, x1, y1, 0.9f, 0, 0, 0, 0};  // label, headIndex, rowIndex, columnIndex
}

xt::xarray<float> positiveProto(int width, int height) {
    return xt::ones<float>({1, 1, height, width});
}
}  // namespace

TEST_CASE("Segmentation mask keeps instance values unique past 255 detections", "[detection-parser-segmentation]") {
    constexpr int width = 20, height = 16, numDetections = width * height;  // 320 one-pixel detections

    std::vector<DetectionCandidate> candidates;
    for(int i = 0; i < numDetections; ++i) {
        const int row = i / width;
        const float x = float(i % width), y = float(row);
        candidates.push_back(box(x, y, x + 1, y + 1));
    }

    const cv::Mat mask = decode(positiveProto(width, height), width, height, candidates);
    for(int i = 0; i < numDetections; ++i) {
        const int expected = i < 255 ? i : 255;  // 255 = unassigned; later detections get no pixels
        REQUIRE(int(mask.at<uint8_t>(i / width, i % width)) == expected);
    }
}

TEST_CASE("Segmentation mask covers a box smaller than one proto cell", "[detection-parser-segmentation]") {
    const cv::Mat mask = decode(positiveProto(16, 16), 64, 64, {box(5, 5, 6, 6), box(40.2f, 40.2f, 42.5f, 42.5f)});
    CHECK(cv::countNonZero(mask == 0) == 1);
    CHECK(mask.at<uint8_t>(5, 5) == 0);
    CHECK(cv::countNonZero(mask == 1) == 9);
}

TEST_CASE("Segmentation mask covers the full input when its size is not a multiple of the proto size", "[detection-parser-segmentation]") {
    const cv::Mat mask = decode(positiveProto(16, 16), 70, 70, {box(0, 0, 70, 70)});
    CHECK(cv::countNonZero(mask == 0) == 70 * 70);
}

TEST_CASE("Segmentation mask works with a proto larger than the input", "[detection-parser-segmentation]") {
    const cv::Mat mask = decode(positiveProto(16, 16), 8, 8, {box(0, 0, 8, 8)});
    CHECK(cv::countNonZero(mask == 0) == 8 * 8);
}

TEST_CASE("Segmentation mask reads the proto cells under each box", "[detection-parser-segmentation]") {
    const int inputSize = GENERATE(64, 70, 8);
    INFO("input " << inputSize << "x" << inputSize << ", proto 16x16");
    xt::xarray<float> protoValues = xt::zeros<float>({1, 1, 16, 16});
    for(int y = 0; y < 16; ++y) {
        for(int x = 0; x < 16; ++x) protoValues(0, 0, y, x) = x < 8 ? 1.f : -1.f;  // positive in the left half only
    }
    const float left = inputSize * 0.05f, right = inputSize * 0.65f, width = inputSize * 0.3f;
    const cv::Mat mask =
        decode(protoValues, inputSize, inputSize, {box(left, left, left + width, left + width), box(right, right, right + width, right + width)});
    const int leftPixels = int(std::ceil(left + width) - std::floor(left));
    CHECK(cv::countNonZero(mask == 0) == leftPixels * leftPixels);
    CHECK(cv::countNonZero(mask == 1) == 0);
}

TEST_CASE("Segmentation mask matches a per-pixel reference for random boxes and proto sizes", "[detection-parser-segmentation]") {
    constexpr int width = 24, height = 18;
    const auto seed = GENERATE(take(40, random(0u, 1000000u)));
    INFO("seed " << seed);
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> coord(-6.f, width + 6.f), proto(-1.f, 1.f);
    const size_t numDetections = GENERATE(0, 1, 254, 255, 256, 400);
    // smaller, smaller non-multiple and larger protos are filled with one sign, so every pixel of a box has that sign
    const auto protoSize = GENERATE(std::pair{24, 18}, std::pair{6, 6}, std::pair{7, 5}, std::pair{1, 1}, std::pair{48, 36}, std::pair{31, 19});
    const int protoWidth = protoSize.first, protoHeight = protoSize.second;
    const bool sameSize = protoWidth == width && protoHeight == height;
    INFO("proto " << protoWidth << "x" << protoHeight);

    xt::xarray<float> protoValues = xt::zeros<float>({1, 1, protoHeight, protoWidth});
    const float sign = sameSize ? 0.f : (proto(rng) > 0 ? 1.f : -1.f);  // drawn only here, so same-size seeds reproduce as before
    for(auto& v : protoValues) v = sameSize ? proto(rng) : sign;

    std::vector<DetectionCandidate> candidates;
    for(size_t i = 0; i < numDetections; ++i) {
        candidates.push_back(box(coord(rng), coord(rng), coord(rng), coord(rng)));  // may be inverted or off-image
    }

    const cv::Mat mask = decode(protoValues, width, height, candidates);

    const auto covers = [&](const DetectionCandidate& c, int x, int y) {
        return x >= std::floor(c.xmin) && x < std::ceil(c.xmax) && y >= std::floor(c.ymin) && y < std::ceil(c.ymax);
    };
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            int expected = 255;
            for(size_t i = 0; i < std::min<size_t>(numDetections, 255) && expected == 255; ++i) {
                const float value = sameSize ? protoValues(0, 0, y, x) : sign;
                if(value > 0 && covers(candidates[i], x, y)) expected = int(i);
            }
            INFO("pixel " << x << "," << y << " detections " << numDetections);
            REQUIRE(int(mask.at<uint8_t>(y, x)) == expected);
        }
    }
}

namespace {

dai::TensorInfo makeSegTensorInfo(
    dai::TensorInfo::StorageOrder order, dai::TensorInfo::DataType dataType, int channels, int height, int width, size_t elemSize) {
    dai::TensorInfo info;
    info.name = "seg";
    info.order = order;
    info.dataType = dataType;
    info.numDimensions = 4;
    if(order == dai::TensorInfo::StorageOrder::NHWC) {
        info.dims = {1u, static_cast<unsigned>(height), static_cast<unsigned>(width), static_cast<unsigned>(channels)};
        const unsigned strideC = static_cast<unsigned>(elemSize);
        const unsigned strideW = strideC * static_cast<unsigned>(channels);
        const unsigned strideH = strideW * static_cast<unsigned>(width);
        const unsigned strideN = strideH * static_cast<unsigned>(height);
        info.strides = {strideN, strideH, strideW, strideC};
    } else {
        info.dims = {1u, static_cast<unsigned>(channels), static_cast<unsigned>(height), static_cast<unsigned>(width)};
        const unsigned strideW = static_cast<unsigned>(elemSize);
        const unsigned strideH = strideW * static_cast<unsigned>(width);
        const unsigned strideC = strideH * static_cast<unsigned>(height);
        const unsigned strideN = strideC * static_cast<unsigned>(channels);
        info.strides = {strideN, strideC, strideH, strideW};
    }
    return info;
}

template <typename T, typename ValueFn>
std::shared_ptr<dai::NNData> makeSegNNData(const dai::TensorInfo& templateInfo, ValueFn valueFn) {
    auto nnData = std::make_shared<dai::NNData>();
    dai::TensorInfo info = templateInfo;
    auto bytes = nnData->emplaceTensor(info);
    std::fill(bytes.begin(), bytes.end(), 0);

    const int channels = info.getChannels();
    const int height = info.getHeight();
    const int width = info.getWidth();
    for(int c = 0; c < channels; ++c) {
        for(int h = 0; h < height; ++h) {
            for(int w = 0; w < width; ++w) {
                const T v = valueFn(c, h, w);
                const size_t offset = static_cast<size_t>(c) * info.getChannelStride() + static_cast<size_t>(h) * info.getHeightStride()
                                      + static_cast<size_t>(w) * info.getWidthStride();
                REQUIRE(offset + sizeof(T) <= bytes.size());
                std::memcpy(bytes.data() + offset, &v, sizeof(T));
            }
        }
    }
    return nnData;
}

std::shared_ptr<spdlog::async_logger> makeSegNullLogger() {
    auto pool = std::make_shared<spdlog::details::thread_pool>(8, 1);
    return std::make_shared<spdlog::async_logger>("seg_test", std::make_shared<spdlog::sinks::null_sink_mt>(), pool);
}

}  // namespace

TEST_CASE("SegmentationParserUtils rejects stepSize == 0 and out-of-bounds tensors", "[segmentation-parser]") {
    auto logger = makeSegNullLogger();
    const auto info = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::FP32, 2, 2, 3, sizeof(float));
    auto nnData = makeSegNNData<float>(info, [](int c, int, int) { return static_cast<float>(c); });
    dai::SegmentationMask mask;

    SECTION("stepSize == 0 throws in multi-layer and single-layer parsers") {
        dai::SegmentationParserConfig cfg;
        cfg.stepSize = 0;
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, info, cfg, false, logger));

        const auto intInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::INT, 1, 2, 3, sizeof(int32_t));
        auto intData = makeSegNNData<int32_t>(intInfo, [](int, int, int) { return 1; });
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::copySingleLayerMaskData(mask, *intData, intInfo, cfg, logger));
    }

    SECTION("out-of-bounds offset or truncated NNData buffer throws") {
        dai::SegmentationParserConfig cfg;
        cfg.stepSize = 1;

        dai::TensorInfo badOffsetInfo = info;
        badOffsetInfo.offset = static_cast<unsigned int>(nnData->data->getSize());
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, badOffsetInfo, cfg, false, logger));

        nnData->data->setSize(info.getTensorSize() - 4);
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, info, cfg, false, logger));

        const auto intInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::INT, 1, 2, 3, sizeof(int32_t));
        auto intData = makeSegNNData<int32_t>(intInfo, [](int, int, int) { return 1; });
        intData->data->setSize(intInfo.getTensorSize() - 4);
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::copySingleLayerMaskData(mask, *intData, intInfo, cfg, logger));
    }

    SECTION("malformed or overflowing strides throw without out-of-bounds access or integer wraparound") {
        dai::SegmentationParserConfig cfg;
        cfg.stepSize = 1;

        dai::TensorInfo emptyStrides = info;
        emptyStrides.strides.clear();
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, emptyStrides, cfg, false, logger));

        dai::TensorInfo shortStrides = info;
        shortStrides.strides = {12u, 4u};
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, shortStrides, cfg, false, logger));

        dai::TensorInfo zeroStrides = info;
        zeroStrides.strides = {0u, 0u, 0u, 0u};
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, zeroStrides, cfg, false, logger));

        dai::TensorInfo hugeStrides = info;
        constexpr unsigned int kMaxU32 = std::numeric_limits<unsigned int>::max();
        hugeStrides.strides = {kMaxU32, kMaxU32, kMaxU32, kMaxU32};
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, hugeStrides, cfg, false, logger));

        const auto intInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::INT, 1, 2, 3, sizeof(int32_t));
        auto intData = makeSegNNData<int32_t>(intInfo, [](int, int, int) { return 1; });
        dai::TensorInfo singleEmptyStrides = intInfo;
        singleEmptyStrides.strides.clear();
        REQUIRE_THROWS(dai::utilities::SegmentationParserUtils::copySingleLayerMaskData(mask, *intData, singleEmptyStrides, cfg, logger));

        // Large stepSize must not overflow and produces an empty mask.
        dai::SegmentationParserConfig hugeStepCfg;
        hugeStepCfg.stepSize = kMaxU32;
        REQUIRE_NOTHROW(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, info, hugeStepCfg, false, logger));
        REQUIRE(mask.getWidth() == 0);
        REQUIRE(mask.getHeight() == 0);

        // NCHW tensor whose unused batch stride (dims[0] == 1) is smaller than channel*height*width still fits in its 128-byte buffer.
        dai::TensorInfo smallBatchStrideInfo;
        smallBatchStrideInfo.name = "seg";
        smallBatchStrideInfo.order = dai::TensorInfo::StorageOrder::NCHW;
        smallBatchStrideInfo.dataType = dai::TensorInfo::DataType::FP32;
        smallBatchStrideInfo.numDimensions = 4;
        smallBatchStrideInfo.dims = {1u, 2u, 4u, 4u};
        smallBatchStrideInfo.strides = {32u, 64u, 16u, 4u};
        dai::NNData smallBatchData(128);
        smallBatchData.tensors.push_back(smallBatchStrideInfo);
        auto bytes = smallBatchData.data->getData();
        std::fill(bytes.begin(), bytes.end(), 0);
        const float highScore = 1.0f;
        for(size_t i = 0; i < 16; ++i) {
            std::memcpy(bytes.data() + 64 + i * sizeof(float), &highScore, sizeof(float));
        }
        REQUIRE_NOTHROW(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, smallBatchData, smallBatchStrideInfo, cfg, false, logger));
        REQUIRE(mask.getWidth() == 4);
        REQUIRE(mask.getHeight() == 4);
        REQUIRE(mask.getMaskData() == std::vector<uint8_t>(16, 1));
    }

    SECTION("non-finite thresholds on integral tensors do not invoke float-to-int UB") {
        const auto intInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::INT, 2, 1, 2, sizeof(int32_t));
        auto intData = makeSegNNData<int32_t>(intInfo, [](int c, int, int w) { return c == 1 ? 10 + w : 5; });

        dai::SegmentationParserConfig nanCfg;
        nanCfg.stepSize = 1;
        nanCfg.confidenceThreshold = std::numeric_limits<float>::quiet_NaN();
        REQUIRE_NOTHROW(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *intData, intInfo, nanCfg, false, logger));
        REQUIRE(mask.getMaskData() == std::vector<uint8_t>{255, 255});

        dai::TensorInfo posInfZpInfo = intInfo;
        posInfZpInfo.qpZp = std::numeric_limits<float>::infinity();
        dai::SegmentationParserConfig finiteCfg;
        finiteCfg.stepSize = 1;
        finiteCfg.confidenceThreshold = 0.5f;
        REQUIRE_NOTHROW(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *intData, posInfZpInfo, finiteCfg, false, logger));
        REQUIRE(mask.getMaskData() == std::vector<uint8_t>{255, 255});

        dai::TensorInfo negInfZpInfo = intInfo;
        negInfZpInfo.qpZp = -std::numeric_limits<float>::infinity();
        REQUIRE_NOTHROW(dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *intData, negInfZpInfo, finiteCfg, false, logger));
        REQUIRE(mask.getMaskData() == std::vector<uint8_t>{1, 1});
    }
}

TEST_CASE("SegmentationParserUtils handles non-divisible stepSize without overflow", "[segmentation-parser]") {
    auto logger = makeSegNullLogger();
    constexpr int kWidth = 5;
    constexpr int kHeight = 3;
    static constexpr int kChannels = 3;

    // Class winner at (h, w) is (h + w) % kChannels.
    auto winnerAt = [](int h, int w) { return (h + w) % kChannels; };
    auto scoreAt = [&](int c, int h, int w) { return c == winnerAt(h, w) ? 1.0f : 0.1f; };

    for(const unsigned int step : {2u, 3u, 5u}) {
        const size_t expectedW = kWidth / step;
        const size_t expectedH = kHeight / step;
        std::vector<uint8_t> expected;
        for(size_t outY = 0; outY < expectedH; ++outY) {
            for(size_t outX = 0; outX < expectedW; ++outX) {
                expected.push_back(static_cast<uint8_t>(winnerAt(static_cast<int>(outY * step), static_cast<int>(outX * step))));
            }
        }

        dai::SegmentationParserConfig cfg;
        cfg.setStepSize(step);
        cfg.setConfidenceThreshold(0.5f);

        for(const auto order : {dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::StorageOrder::NHWC}) {
            const auto info = makeSegTensorInfo(order, dai::TensorInfo::DataType::FP32, kChannels, kHeight, kWidth, sizeof(float));
            auto nnData = makeSegNNData<float>(info, scoreAt);
            dai::SegmentationMask mask;
            dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *nnData, info, cfg, false, logger);
            REQUIRE(mask.getWidth() == expectedW);
            REQUIRE(mask.getHeight() == expectedH);
            REQUIRE(mask.getMaskData() == expected);
        }

        {
            const auto fp16Info =
                makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::FP16, kChannels, kHeight, kWidth, sizeof(uint16_t));
            auto fp16Data = makeSegNNData<uint16_t>(fp16Info, [&](int c, int h, int w) { return fp16_ieee_from_fp32_value(scoreAt(c, h, w)); });
            dai::SegmentationMask mask;
            dai::utilities::SegmentationParserUtils::computeSegmentationMask(mask, *fp16Data, fp16Info, cfg, false, logger);
            REQUIRE(mask.getWidth() == expectedW);
            REQUIRE(mask.getHeight() == expectedH);
            REQUIRE(mask.getMaskData() == expected);
        }

        {
            const auto singleInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::INT, 1, kHeight, kWidth, sizeof(int32_t));
            auto singleData = makeSegNNData<int32_t>(singleInfo, [&](int, int h, int w) { return winnerAt(h, w); });
            dai::SegmentationMask mask;
            dai::utilities::SegmentationParserUtils::copySingleLayerMaskData(mask, *singleData, singleInfo, cfg, logger);
            REQUIRE(mask.getWidth() == expectedW);
            REQUIRE(mask.getHeight() == expectedH);
            REQUIRE(mask.getMaskData() == expected);
        }
    }
}

TEST_CASE("SegmentationParserUtils preserves negative logits when confidenceThreshold < 0", "[segmentation-parser]") {
    auto logger = makeSegNullLogger();
    dai::SegmentationParserConfig cfg;
    cfg.setConfidenceThreshold(-1.0f);
    cfg.setStepSize(1);

    // Pixel (0, 0): {-2.0, -0.5, -3.0} -> class 1 wins.
    // Pixel (0, 1): {-0.1, -0.5, -3.0} -> class 0 wins (or 255 when backgroundClass=true).
    auto valAt = [](int c, int, int w) -> double {
        if(w == 0) {
            return c == 0 ? -2.0 : (c == 1 ? -0.5 : -3.0);
        }
        return c == 0 ? -0.1 : (c == 1 ? -0.5 : -3.0);
    };

    for(const auto order : {dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::StorageOrder::NHWC}) {
        const auto fp32Info = makeSegTensorInfo(order, dai::TensorInfo::DataType::FP32, 3, 1, 2, sizeof(float));
        auto fp32Data = makeSegNNData<float>(fp32Info, [&](int c, int h, int w) { return static_cast<float>(valAt(c, h, w)); });

        dai::SegmentationMask maskNoBg;
        dai::utilities::SegmentationParserUtils::computeSegmentationMask(maskNoBg, *fp32Data, fp32Info, cfg, false, logger);
        REQUIRE(maskNoBg.getMaskData() == std::vector<uint8_t>{1, 0});

        dai::SegmentationMask maskBg;
        dai::utilities::SegmentationParserUtils::computeSegmentationMask(maskBg, *fp32Data, fp32Info, cfg, true, logger);
        REQUIRE(maskBg.getMaskData() == std::vector<uint8_t>{1, 255});
    }

    const auto fp64Info = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::FP64, 3, 1, 2, sizeof(double));
    auto fp64Data = makeSegNNData<double>(fp64Info, valAt);
    dai::SegmentationMask maskFp64;
    dai::utilities::SegmentationParserUtils::computeSegmentationMask(maskFp64, *fp64Data, fp64Info, cfg, false, logger);
    REQUIRE(maskFp64.getMaskData() == std::vector<uint8_t>{1, 0});

    const auto intInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::INT, 3, 1, 2, sizeof(int32_t));
    auto intData = makeSegNNData<int32_t>(intInfo, [&](int c, int h, int w) { return static_cast<int32_t>(valAt(c, h, w) * 10.0); });
    dai::SegmentationMask maskInt;
    dai::utilities::SegmentationParserUtils::computeSegmentationMask(maskInt, *intData, intInfo, cfg, false, logger);
    REQUIRE(maskInt.getMaskData() == std::vector<uint8_t>{1, 0});
}

TEST_CASE("SegmentationParser host node handles optional head outputs, missing transformation, and preserves state", "[segmentation-parser]") {
    SECTION("head.outputs == std::nullopt does not crash setNNArchiveHead") {
        dai::nn_archive::v1::Head head;
        head.parser = "SegmentationParser";
        head.outputs = std::nullopt;
        dai::node::SegmentationParser parser;
        REQUIRE_NOTHROW(parser.setNNArchiveHead(head));
        REQUIRE(parser.properties.networkOutputName.empty());
    }

    SECTION("run() handles missing transformation and does not mutate properties or initialConfig") {
        dai::Pipeline pipeline(false);
        auto parser = pipeline.create<dai::node::SegmentationParser>();
        parser->setRunOnHost(true);
        parser->setBackgroundClass(true);
        parser->initialConfig->setConfidenceThreshold(-1.0f);
        parser->initialConfig->setStepSize(2);

        auto inQ = parser->input.createInputQueue();
        auto outQ = parser->out.createOutputQueue();
        pipeline.start();

        // Single-channel input with no transformation attached.
        const auto singleChInfo = makeSegTensorInfo(dai::TensorInfo::StorageOrder::NCHW, dai::TensorInfo::DataType::FP32, 1, 3, 5, sizeof(float));
        auto singleChData = makeSegNNData<float>(singleChInfo, [](int, int h, int w) { return (h == 0 && w == 0) ? 0.5f : -0.5f; });
        singleChData->transformation = std::nullopt;
        inQ->send(singleChData);

        bool timedOut = false;
        auto outMask = outQ->get<dai::SegmentationMask>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(outMask != nullptr);
        REQUIRE_FALSE(outMask->transformation.has_value());
        REQUIRE(outMask->getWidth() == 2);
        REQUIRE(outMask->getHeight() == 1);
        REQUIRE(outMask->getMaskData() == std::vector<uint8_t>{0, 255});

        pipeline.stop();
        pipeline.wait();

        // State must not have been mutated in-place during run().
        REQUIRE(parser->getBackgroundClass() == true);
        REQUIRE(parser->initialConfig->getConfidenceThreshold() == Catch::Approx(-1.0f));
    }
}
