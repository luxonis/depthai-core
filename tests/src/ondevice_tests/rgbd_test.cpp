#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>

#include "depthai/depthai.hpp"

namespace {

std::shared_ptr<dai::node::RGBD> buildManually(dai::Pipeline& pipeline) {
    auto platform = pipeline.getDefaultDevice()->getPlatform();
    // Define sources and outputs
    auto left = pipeline.create<dai::node::Camera>();
    auto right = pipeline.create<dai::node::Camera>();
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    auto rgbd = pipeline.create<dai::node::RGBD>()->build();
    auto color = pipeline.create<dai::node::Camera>();
    std::shared_ptr<dai::node::ImageAlign> align = nullptr;
    if(platform == dai::Platform::RVC4) {
        align = pipeline.create<dai::node::ImageAlign>();
    }

    color->build();

    left->build(dai::CameraBoardSocket::CAM_B);
    right->build(dai::CameraBoardSocket::CAM_C);
    stereo->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::DEFAULT);

    auto* out = color->requestOutput(std::pair<int, int>(1280, 800), dai::ImgFrame::Type::RGB888i, dai::ImgResizeMode::CROP, std::nullopt, true);
    left->requestOutput(std::pair<int, int>(1280, 800))->link(stereo->left);
    right->requestOutput(std::pair<int, int>(1280, 800))->link(stereo->right);

    if(platform == dai::Platform::RVC4) {
        stereo->depth.link(align->input);
        out->link(align->inputAlignTo);
        align->outputAligned.link(rgbd->inDepth);
    } else {
        out->link(stereo->inputAlignTo);
        stereo->depth.link(rgbd->inDepth);
    }
    out->link(rgbd->inColor);
    return rgbd;
}

}  // namespace

TEST_CASE("basic rgbd") {
    enum class Build { MANUAL, AUTOCREATE, DEPTH_NODE };
    const auto build = GENERATE(Build::MANUAL, Build::AUTOCREATE, Build::DEPTH_NODE);
    CAPTURE(static_cast<int>(build));
    const std::size_t width = build == Build::MANUAL ? 1280 : 640;
    const std::size_t height = build == Build::MANUAL ? 800 : 400;
    // Create pipeline
    dai::Pipeline pipeline;
    std::shared_ptr<dai::node::RGBD> rgbd;
    if(build == Build::MANUAL) {
        rgbd = buildManually(pipeline);
    } else if(build == Build::AUTOCREATE) {
        rgbd = pipeline.create<dai::node::RGBD>()->build(true);
    } else {
        auto color = pipeline.create<dai::node::Camera>()->build();
        auto depth = pipeline.create<dai::node::Depth>()->build(dai::node::Depth::Algorithm::AUTO, 30.0f, std::pair<uint32_t, uint32_t>{640, 400});
        rgbd = pipeline.create<dai::node::RGBD>()->build(color, depth, {640, 400}, 30.0f);
    }

    auto outQ = rgbd->pcl.createOutputQueue();
    auto rgbdQ = rgbd->rgbd.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 10; ++i) {
        auto pcl = outQ->get<dai::PointCloudData>();
        REQUIRE(pcl != nullptr);
        REQUIRE(pcl->getWidth() == width);
        REQUIRE(pcl->getHeight() == height);
        REQUIRE(pcl->getPoints().size() == width * height);
        REQUIRE(pcl->isColor() == true);
        REQUIRE(pcl->getMinX() <= pcl->getMaxX());
        REQUIRE(pcl->getMinY() <= pcl->getMaxY());
        REQUIRE(pcl->getMinZ() <= pcl->getMaxZ());
        auto rgbdData = rgbdQ->get<dai::RGBDData>();
        REQUIRE(rgbdData != nullptr);
        auto rgbFrame = rgbdData->getRGBFrame();
        REQUIRE(rgbFrame.has_value());
        REQUIRE(std::get<std::shared_ptr<dai::ImgFrame>>(rgbFrame.value())->getData().size() == width * height * 3);
        auto depthFrame = rgbdData->getDepthFrame();
        REQUIRE(depthFrame.has_value());
        REQUIRE(std::get<std::shared_ptr<dai::ImgFrame>>(depthFrame.value())->getData().size() == width * height * 2);
    }
}
