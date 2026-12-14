#include <spdlog/async.h>
#include <spdlog/sinks/null_sink.h>

#include <catch2/catch_all.hpp>
#include <cmath>
#include <opencv2/core.hpp>
#include <random>

#include "depthai/depthai.hpp"
#include "pipeline/utilities/DetectionParser/DetectionParserUtils.hpp"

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
        const float x = float(i % width), y = float(i / width);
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
