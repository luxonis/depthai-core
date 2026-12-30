#include <spdlog/async.h>
#include <spdlog/sinks/null_sink.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/utilities/SpatialLocationCalculator/SpatialUtils.hpp"

namespace {

constexpr unsigned SIZE = 32;

const std::array<std::array<float, 3>, 3> INTRINSICS = {{{40.0f, 0.0f, 16.0f}, {0.0f, 40.0f, 16.0f}, {0.0f, 0.0f, 1.0f}}};

std::shared_ptr<spdlog::async_logger> logger() {
    static auto pool = std::make_shared<spdlog::details::thread_pool>(64, 1);
    return std::make_shared<spdlog::async_logger>("spatial_utils_test", std::make_shared<spdlog::sinks::null_sink_mt>(), pool);
}

std::shared_ptr<dai::ImgFrame> depthFrame(std::size_t bytes) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(SIZE);
    frame->setHeight(SIZE);
    frame->setType(dai::ImgFrame::Type::RAW16);
    frame->setData(std::vector<std::uint8_t>(bytes, 0x10));
    frame->transformation = dai::ImgTransformation(SIZE, SIZE, INTRINSICS);
    return frame;
}

dai::ImgDetections detections() {
    dai::ImgDetections detections;
    dai::ImgDetection detection;
    detection.setBoundingBox(dai::RotatedRect(dai::Point2f(0.5f, 0.5f, true), dai::Size2f(0.5f, 0.5f, true), 0.0f));
    detections.detections.push_back(detection);
    detections.transformation = dai::ImgTransformation(SIZE, SIZE, INTRINSICS);
    detections.setSegmentationMask(std::vector<std::uint8_t>(SIZE * SIZE, 0), SIZE, SIZE);
    return detections;
}

}  // namespace

TEST_CASE("spatial utils: a depth frame with less data than its size throws", "[SpatialUtils]") {
    const auto depth = depthFrame(4);
    dai::SpatialImgDetections spatialDetections;
    REQUIRE_THROWS_WITH(
        dai::utilities::SpatialUtils::computeSpatialDetections(*depth, dai::SpatialLocationCalculatorConfig(), detections(), spatialDetections, logger()),
        Catch::Matchers::ContainsSubstring("DepthFrame has 4 bytes of data"));
    auto withoutDetections = detections();
    withoutDetections.detections.clear();
    REQUIRE_NOTHROW(
        dai::utilities::SpatialUtils::computeSpatialDetections(*depth, dai::SpatialLocationCalculatorConfig(), withoutDetections, spatialDetections, logger()));
    dai::SpatialLocationCalculatorConfigData roi;
    roi.roi = dai::Rect(0.25f, 0.25f, 0.5f, 0.5f);
    std::vector<dai::SpatialLocations> locations;
    REQUIRE_THROWS_WITH(dai::utilities::SpatialUtils::computeSpatialData(depth, {roi}, locations, logger()),
                        Catch::Matchers::ContainsSubstring("DepthFrame has 4 bytes of data"));
}

TEST_CASE("spatial utils: a segmentation mask with less data than its size throws", "[SpatialUtils]") {
    auto withShortMask = detections();
    withShortMask.setData(std::vector<std::uint8_t>(2, 0));
    dai::SpatialLocationCalculatorConfig config;
    config.useSegmentation = true;
    dai::SpatialImgDetections spatialDetections;
    REQUIRE_THROWS_WITH(
        dai::utilities::SpatialUtils::computeSpatialDetections(*depthFrame(SIZE * SIZE * 2), config, withShortMask, spatialDetections, logger()),
        Catch::Matchers::ContainsSubstring("Segmentation mask has 2 bytes of data"));
}

TEST_CASE("spatial utils: a ROI centered on the principal point gives a point on the optical axis", "[SpatialUtils]") {
    const auto depth = depthFrame(SIZE * SIZE * 2);
    dai::SpatialLocationCalculatorConfigData roi;
    roi.roi = dai::Rect(dai::Point2f(12, 12), dai::Point2f(21, 21));
    std::vector<dai::SpatialLocations> locations;
    dai::utilities::SpatialUtils::computeSpatialData(depth, {roi}, locations, logger());
    REQUIRE(locations.size() == 1);
    CHECK(locations[0].spatialCoordinates.x == 0.0f);
    CHECK(locations[0].spatialCoordinates.y == 0.0f);
}
