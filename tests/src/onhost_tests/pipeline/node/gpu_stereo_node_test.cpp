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

namespace {
bool linksTo(dai::Node::Output& output, const dai::Node& node, const std::string& inputName) {
    for(const auto& connection : output.getConnections()) {
        if(connection.inputNode.lock().get() == &node && connection.inputName == inputName) return true;
    }
    return false;
}
}  // namespace

TEST_CASE("GPUStereo takes the pair of its Rectification subnode as one MessageGroup, with rectification on or off", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();
    REQUIRE(node->rectification != nullptr);
    auto& rectification = **node->rectification;

    REQUIRE(linksTo(rectification.syncedOutput, *node, "pairInternal"));
    REQUIRE_FALSE(linksTo(rectification.output1, *node, "leftFrameInternal"));
    REQUIRE(node->left.getParent().getName() == std::string("ImageManip"));
    REQUIRE(node->right.getParent().getName() == std::string("ImageManip"));
    REQUIRE(&node->left != &node->right);

    node->setRectification(false);
    REQUIRE(node->rectification != nullptr);
    REQUIRE(linksTo(rectification.syncedOutput, *node, "pairInternal"));
}

TEST_CASE("GPUStereo and its subnodes hold no Sync and no MessageDemux besides the Sync of Rectification", "[GPUStereo]") {
    auto node = dai::node::GPUStereo::create();
    int syncNodes = 0, demuxNodes = 0;
    for(const auto& sub : node->getAllNodes()) {
        if(sub->getName() == std::string("Sync")) ++syncNodes;
        if(sub->getName() == std::string("MessageDemux")) ++demuxNodes;
    }
    REQUIRE(syncNodes == 1);
    REQUIRE(demuxNodes == 0);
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
