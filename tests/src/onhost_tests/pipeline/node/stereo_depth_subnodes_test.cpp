#include <catch2/catch_all.hpp>
#include <memory>
#include <string>

#include "depthai/depthai.hpp"

// Host-only checks of the subnodes that StereoDepth creates and links (no device required)

namespace {
// True if 'out' has exactly one connection, and it ends in the input 'inputName' of 'node'
bool linksOnlyTo(dai::Node::Output& out, const dai::Node& node, const std::string& inputName) {
    const auto connections = out.getConnections();
    if(connections.size() != 1) return false;
    const auto inputNode = connections[0].inputNode.lock();
    return inputNode.get() == &node && connections[0].inputName == inputName;
}
}  // namespace

TEST_CASE("StereoDepth rectifies and syncs with subnodes") {
    auto stereo = dai::node::StereoDepth::create();

    // left/right are the inputs of the grayscale conversion
    REQUIRE(&stereo->left == &stereo->manipLeft->inputImage);
    REQUIRE(&stereo->right == &stereo->manipRight->inputImage);
    REQUIRE(stereo->manipLeft->initialConfig->getFrameType() == dai::ImgFrame::Type::GRAY8);
    REQUIRE(stereo->manipRight->initialConfig->getFrameType() == dai::ImgFrame::Type::GRAY8);

    // ImageManip -> Rectification -> MessageDemux -> stereo matching
    // input1/input2 of the Rectification are the inputs of its own Sync subnode
    REQUIRE(linksOnlyTo(stereo->manipLeft->out, *stereo->rectification->sync, "input1"));
    REQUIRE(linksOnlyTo(stereo->manipRight->out, *stereo->rectification->sync, "input2"));
    // The rectified pair stays one MessageGroup up to the MessageDemux; StereoDepth has no Sync subnode of its own
    REQUIRE(linksOnlyTo(stereo->rectification->syncedOutput, *stereo->messageDemux, "input"));
    REQUIRE(stereo->rectification->output1.getConnections().empty());
    REQUIRE(stereo->rectification->output2.getConnections().empty());
    REQUIRE(linksOnlyTo(stereo->messageDemux->outputs["output1"], *stereo, "left"));
    REQUIRE(linksOnlyTo(stereo->messageDemux->outputs["output2"], *stereo, "right"));

    // The stereo matching node itself neither rectifies nor syncs
    REQUIRE_FALSE(stereo->properties.enableRectification);
    REQUIRE_FALSE(stereo->properties.enableFrameSync);
}

TEST_CASE("StereoDepth custom meshes are rejected") {
    auto stereo = dai::node::StereoDepth::create();
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    REQUIRE_THROWS(stereo->loadMeshData({}, {}));
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
}
