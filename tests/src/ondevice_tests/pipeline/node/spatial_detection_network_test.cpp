#include <catch2/catch_all.hpp>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/depthai.hpp"
#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
#include "depthai/pipeline/node/SpatialDetectionNetwork.hpp"

TEST_CASE("SpatialDetectionNetwork model description and NNArchive API") {
    const bool useDepthNode = GENERATE(false, true);
    CAPTURE(useDepthNode);
    // Create pipeline
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    dai::node::DepthSource depthSource;
    dai::node::SpatialDetectionNetwork::Model model;
    if(useDepthNode) {
        depthSource = p.create<dai::node::Depth>()->build(dai::node::Depth::Algorithm::AUTO, 30.0f, std::pair<uint32_t, uint32_t>{640, 400});
        model = dai::NNModelDescription{"yolov6-nano"};
    } else {
        auto left = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
        auto right = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
        auto stereo =
            p.create<dai::node::StereoDepth>()->build(*left->requestOutput(std::make_pair(640, 400)), *right->requestOutput(std::make_pair(640, 400)));
        stereo->setSubpixel(false);
        depthSource = stereo;
        model = dai::NNArchive(dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", p.getDefaultDevice()->getPlatformAsString()}));
    }

    auto nn = p.create<dai::node::SpatialDetectionNetwork>();
    REQUIRE_NOTHROW(nn->build(camera, depthSource, model));
    auto detectionsQueue = nn->out.createOutputQueue();
    p.start();

    for(int i = 0; i < 10; i++) {
        auto tensor = detectionsQueue->get<dai::SpatialImgDetections>();
        REQUIRE(tensor != nullptr);
    }
}
