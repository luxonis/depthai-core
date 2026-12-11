#include <spdlog/async.h>
#include <spdlog/sinks/null_sink.h>

#include <catch2/catch_all.hpp>
#include <opencv2/core.hpp>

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
