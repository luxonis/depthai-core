#include <catch2/catch_test_macros.hpp>
#include <depthai/pipeline/node/GPUStereo.hpp>
#include <depthai/properties/GPUStereoProperties.hpp>
#include <depthai/properties/RectificationProperties.hpp>
#include <depthai/utility/Serialization.hpp>

TEST_CASE("GPUStereo rectification toggle updates Rectification subnode properties", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();

    node->setRectification(false);
    {
        auto& rectProps = (*node->rectification)->properties;
        REQUIRE(rectProps.enableRectification == false);
    }

    node->setRectification(true);
    {
        auto& rectProps = (*node->rectification)->properties;
        REQUIRE(rectProps.enableRectification == true);
    }
}

TEST_CASE("GPUStereo compute mode defaults to GPU_ONLY and is settable", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();
    REQUIRE(node->initialConfig->getComputeMode() == dai::GPUStereoConfig::ComputeMode::GPU_ONLY);

    node->initialConfig->setComputeMode(dai::GPUStereoConfig::ComputeMode::GPU_CPU);
    REQUIRE(node->initialConfig->getComputeMode() == dai::GPUStereoConfig::ComputeMode::GPU_CPU);
}

TEST_CASE("GPUStereo temporal filter defaults to on and is settable", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();
    REQUIRE(node->initialConfig->getTemporalFilter() == true);

    node->initialConfig->setTemporalFilter(false);
    REQUIRE(node->initialConfig->getTemporalFilter() == false);
}

TEST_CASE("GPUStereo max disparity defaults to 0 (auto) and clamps negative values", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();
    REQUIRE(node->initialConfig->getMaxDisparity() == 0);

    node->initialConfig->setMaxDisparity(128);
    REQUIRE(node->initialConfig->getMaxDisparity() == 128);

    node->initialConfig->setMaxDisparity(-10);
    REQUIRE(node->initialConfig->getMaxDisparity() == 0);
}

TEST_CASE("GPUStereo confidence threshold is clamped to [0, 255]", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();

    node->initialConfig->setConfidenceThreshold(-1);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(0));

    node->initialConfig->setConfidenceThreshold(0);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(0));

    node->initialConfig->setConfidenceThreshold(255);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(255));

    node->initialConfig->setConfidenceThreshold(256);
    REQUIRE(node->initialConfig->confidenceThreshold == static_cast<std::uint8_t>(255));
}

TEST_CASE("GPUStereoConfig serialization roundtrip preserves all fields", "[GPUStereo]") {
    dai::GPUStereoConfig original;
    original.setConfidenceThreshold(42);
    original.setComputeMode(dai::GPUStereoConfig::ComputeMode::GPU_CPU);
    original.setTemporalFilter(false);
    original.setMaxDisparity(192);

    std::vector<std::uint8_t> metadata;
    dai::DatatypeEnum datatype = dai::DatatypeEnum::Buffer;
    original.serialize(metadata, datatype);
    REQUIRE(datatype == dai::DatatypeEnum::GPUStereoConfig);

    dai::GPUStereoConfig restored;
    dai::utility::deserialize(metadata, restored);
    REQUIRE(restored.getConfidenceThreshold() == 42);
    REQUIRE(restored.getComputeMode() == dai::GPUStereoConfig::ComputeMode::GPU_CPU);
    REQUIRE(restored.getTemporalFilter() == false);
    REQUIRE(restored.getMaxDisparity() == 192);
}
