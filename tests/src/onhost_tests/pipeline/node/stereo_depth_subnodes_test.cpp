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
    dai::Pipeline pipeline(false);
    auto stereo = pipeline.create<dai::node::StereoDepth>();

    // left/right are the inputs of the grayscale conversion
    REQUIRE(&stereo->left == &stereo->manipLeft->inputImage);
    REQUIRE(&stereo->right == &stereo->manipRight->inputImage);
    REQUIRE(stereo->manipLeft->initialConfig->getFrameType() == dai::ImgFrame::Type::GRAY8);
    REQUIRE(stereo->manipRight->initialConfig->getFrameType() == dai::ImgFrame::Type::GRAY8);

    // ImageManip -> Rectification -> Sync -> MessageDemux -> stereo matching
    REQUIRE(linksOnlyTo(stereo->manipLeft->out, *stereo->rectification, "input1"));
    REQUIRE(linksOnlyTo(stereo->manipRight->out, *stereo->rectification, "input2"));
    REQUIRE(linksOnlyTo(stereo->rectification->output1, *stereo->sync, "left"));
    REQUIRE(linksOnlyTo(stereo->rectification->output2, *stereo->sync, "right"));
    REQUIRE(linksOnlyTo(stereo->sync->out, *stereo->messageDemux, "input"));
    REQUIRE(linksOnlyTo(stereo->messageDemux->outputs["left"], *stereo, "left"));
    REQUIRE(linksOnlyTo(stereo->messageDemux->outputs["right"], *stereo, "right"));

    // The stereo matching node itself neither rectifies nor syncs
    REQUIRE_FALSE(stereo->properties.enableRectification);
    REQUIRE_FALSE(stereo->properties.enableFrameSync);
}

TEST_CASE("StereoDepth custom meshes are rejected") {
    dai::Pipeline pipeline(false);
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    REQUIRE_THROWS(stereo->loadMeshData({}, {}));
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
}
