#include <catch2/catch_all.hpp>
#include <cstdint>
#include <stdexcept>
#include <utility>

#include "depthai/pipeline/node/SpatialDetectionNetwork.hpp"

namespace {

std::shared_ptr<dai::node::SpatialDetectionNetwork> makeSpatialDetectionNetwork() {
    return dai::node::SpatialDetectionNetwork::create(nullptr);
}

}  // namespace

TEST_CASE("SpatialDetectionNetwork depth threshold setters commute and stay synchronized", "[onhost]") {
    const auto [lower, upper] = GENERATE(std::pair<uint32_t, uint32_t>{0, 1000},
                                         std::pair<uint32_t, uint32_t>{250, 4500},
                                         std::pair<uint32_t, uint32_t>{1000, 2000},
                                         std::pair<uint32_t, uint32_t>{60000, 65535});
    CAPTURE(lower, upper);

    auto lowerFirst = makeSpatialDetectionNetwork();
    lowerFirst->setDepthLowerThreshold(lower);
    lowerFirst->setDepthUpperThreshold(upper);

    auto upperFirst = makeSpatialDetectionNetwork();
    upperFirst->setDepthUpperThreshold(upper);
    upperFirst->setDepthLowerThreshold(lower);

    const auto thresholdsA = lowerFirst->spatialLocationCalculator->initialConfig->getDepthThresholds();
    const auto thresholdsB = upperFirst->spatialLocationCalculator->initialConfig->getDepthThresholds();

    CHECK(thresholdsA == std::pair<int32_t, int32_t>{static_cast<int32_t>(lower), static_cast<int32_t>(upper)});
    CHECK(thresholdsB == thresholdsA);
    CHECK(lowerFirst->properties.depthThresholds.lowerThreshold == lower);
    CHECK(lowerFirst->properties.depthThresholds.upperThreshold == upper);
    CHECK(upperFirst->properties.depthThresholds.lowerThreshold == lower);
    CHECK(upperFirst->properties.depthThresholds.upperThreshold == upper);
}

TEST_CASE("SpatialDetectionNetwork depth threshold updates preserve the opposite bound", "[onhost]") {
    auto node = makeSpatialDetectionNetwork();

    node->setDepthUpperThreshold(4000);
    node->setDepthLowerThreshold(500);
    CHECK(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{500, 4000});

    node->setDepthLowerThreshold(1200);
    CHECK(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{1200, 4000});

    node->setDepthUpperThreshold(3000);
    CHECK(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{1200, 3000});

    node->setDepthLowerThreshold(800);
    CHECK(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{800, 3000});
    CHECK(node->properties.depthThresholds.lowerThreshold == 800);
    CHECK(node->properties.depthThresholds.upperThreshold == 3000);
}

TEST_CASE("SpatialDetectionNetwork setters preserve strong exception safety on invalid arguments", "[onhost]") {
    auto node = makeSpatialDetectionNetwork();

    node->setDepthLowerThreshold(500);
    node->setDepthUpperThreshold(4000);
    node->setSpatialCalculationStepSize(3);
    node->setBoundingBoxScaleFactor(0.75f);

    REQUIRE(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{500, 4000});

    SECTION("Invalid lower threshold leaves config and properties unchanged") {
        CHECK_THROWS_AS(node->setDepthLowerThreshold(4000), std::invalid_argument);
        CHECK_THROWS_AS(node->setDepthLowerThreshold(5000), std::invalid_argument);
        CHECK(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{500, 4000});
        CHECK(node->properties.depthThresholds.lowerThreshold == 500);
        CHECK(node->properties.depthThresholds.upperThreshold == 4000);
    }

    SECTION("Invalid upper threshold leaves config and properties unchanged") {
        CHECK_THROWS_AS(node->setDepthUpperThreshold(500), std::invalid_argument);
        CHECK_THROWS_AS(node->setDepthUpperThreshold(100), std::invalid_argument);
        CHECK(node->spatialLocationCalculator->initialConfig->getDepthThresholds() == std::pair<int32_t, int32_t>{500, 4000});
        CHECK(node->properties.depthThresholds.lowerThreshold == 500);
        CHECK(node->properties.depthThresholds.upperThreshold == 4000);
    }

    SECTION("Invalid step size leaves config and properties unchanged") {
        CHECK_THROWS_AS(node->setSpatialCalculationStepSize(0), std::invalid_argument);
        CHECK_THROWS_AS(node->setSpatialCalculationStepSize(-2), std::invalid_argument);
        CHECK(node->spatialLocationCalculator->initialConfig->getStepSize() == 3);
        CHECK(node->properties.stepSize == 3);
    }

    SECTION("Invalid bounding box scale factor leaves config and properties unchanged") {
        CHECK_THROWS_AS(node->setBoundingBoxScaleFactor(0.0f), std::invalid_argument);
        CHECK_THROWS_AS(node->setBoundingBoxScaleFactor(-0.5f), std::invalid_argument);
        CHECK(node->spatialLocationCalculator->initialConfig->getBoundingBoxScaleFactor() == Catch::Approx(0.75f));
        CHECK(node->properties.detectedBBScaleFactor == Catch::Approx(0.75f));
    }
}
