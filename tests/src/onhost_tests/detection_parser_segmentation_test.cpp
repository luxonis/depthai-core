#include <spdlog/async.h>
#include <spdlog/sinks/null_sink.h>

#include <catch2/catch_all.hpp>
#include <cmath>
#include <opencv2/core.hpp>
#include <random>

#include "depthai/depthai.hpp"
#include "pipeline/utilities/DetectionParser/DetectionParserUtils.hpp"

using dai::utilities::DetectionParserUtils::DetectionCandidate;

TEST_CASE("Segmentation mask keeps instance values unique past 255 detections", "[detection-parser-segmentation]") {
    constexpr int width = 20, height = 16, numDetections = width * height;  // 320 one-pixel detections

    dai::NNData nnData;
    nnData.addTensor("proto", xt::xarray<float>(xt::ones<float>({1, 1, height, width})));
    nnData.addTensor("mask_0", xt::xarray<float>(xt::ones<float>({1, 1, 1, 1})));
    nnData.transformation = dai::ImgTransformation(width, height);

    std::vector<DetectionCandidate> candidates;
    for(int i = 0; i < numDetections; ++i) {
        const float x = float(i % width), y = float(i / width);
        candidates.push_back(DetectionCandidate{x, y, x + 1, y + 1, 0.9f, 0, 0, 0, 0});  // label, headIndex, rowIndex, columnIndex
    }

    dai::DetectionParserProperties properties;
    properties.parser.strides = {8};
    auto pool = std::make_shared<spdlog::details::thread_pool>(8, 1);
    auto logger = std::make_shared<spdlog::async_logger>("test", std::make_shared<spdlog::sinks::null_sink_mt>(), pool);

    dai::ImgDetections out;
    dai::utilities::DetectionParserUtils::segmentationDecode(nnData, candidates, out, properties, logger);

    auto mask = out.getCvSegmentationMask();
    REQUIRE(mask.has_value());
    REQUIRE(mask->rows == height);
    REQUIRE(mask->cols == width);
    for(int i = 0; i < numDetections; ++i) {
        const int expected = i < 255 ? i : 255;  // 255 = unassigned; later detections get no pixels
        REQUIRE(int(mask->at<uint8_t>(i / width, i % width)) == expected);
    }
}

TEST_CASE("Segmentation mask matches a per-pixel reference for random boxes", "[detection-parser-segmentation]") {
    constexpr int width = 24, height = 18;
    const auto seed = GENERATE(take(40, random(0u, 1000000u)));
    INFO("seed " << seed);
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> coord(-6.f, width + 6.f), proto(-1.f, 1.f);
    const size_t numDetections = GENERATE(0, 1, 254, 255, 256, 400);

    xt::xarray<float> protoValues = xt::zeros<float>({1, 1, height, width});
    for(auto& v : protoValues) v = proto(rng);
    dai::NNData nnData;
    nnData.addTensor("proto", protoValues);
    nnData.addTensor("mask_0", xt::xarray<float>(xt::ones<float>({1, 1, 1, 1})));
    nnData.transformation = dai::ImgTransformation(width, height);

    std::vector<DetectionCandidate> candidates;
    for(size_t i = 0; i < numDetections; ++i) {
        const float x0 = coord(rng), y0 = coord(rng), x1 = coord(rng), y1 = coord(rng);  // may be inverted or off-image
        candidates.push_back(DetectionCandidate{x0, y0, x1, y1, 0.9f, 0, 0, 0, 0});
    }

    dai::DetectionParserProperties properties;
    properties.parser.strides = {8};
    auto pool = std::make_shared<spdlog::details::thread_pool>(8, 1);
    auto logger = std::make_shared<spdlog::async_logger>("test", std::make_shared<spdlog::sinks::null_sink_mt>(), pool);

    dai::ImgDetections out;
    dai::utilities::DetectionParserUtils::segmentationDecode(nnData, candidates, out, properties, logger);
    auto mask = out.getCvSegmentationMask();
    REQUIRE(mask.has_value());

    const auto covers = [&](const DetectionCandidate& c, int x, int y) {
        return x >= std::floor(c.xmin) && x < std::ceil(c.xmax) && y >= std::floor(c.ymin) && y < std::ceil(c.ymax);
    };
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            int expected = 255;
            for(size_t i = 0; i < std::min<size_t>(numDetections, 255) && expected == 255; ++i) {
                if(protoValues(0, 0, y, x) > 0 && covers(candidates[i], x, y)) expected = int(i);
            }
            INFO("pixel " << x << "," << y << " detections " << numDetections);
            REQUIRE(int(mask->at<uint8_t>(y, x)) == expected);
        }
    }
}
