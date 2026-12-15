#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>

#include "depthai/depthai.hpp"

TEST_CASE("GPUStereo produces disparity on supported devices", "[GPUStereo][ondevice]") {
    std::shared_ptr<dai::Device> device;
    try {
        device = std::make_shared<dai::Device>();
    } catch(const std::exception& e) {
        WARN(std::string("Skipping GPUStereo test: no device available: ") + e.what());
        return;
    }

    if(!device->hasGPU()) {
        WARN("Skipping GPUStereo test: GPU not available on this device");
        return;
    }

    dai::Pipeline pipeline(device);

    auto monoLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, 30.0f);
    auto monoRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, 30.0f);

    auto leftOut = monoLeft->requestOutput({1280, 800}, dai::ImgFrame::Type::GRAY8);
    auto rightOut = monoRight->requestOutput({1280, 800}, dai::ImgFrame::Type::GRAY8);

    auto gpu = pipeline.create<dai::node::GPUStereo>();
    leftOut->link(gpu->left);
    rightOut->link(gpu->right);
    gpu->setRectification(true);
    gpu->initialConfig->setConfidenceThreshold(25);

    auto disparityQ = gpu->disparity.createOutputQueue();

    pipeline.start();

    constexpr int kNumFrames = 10;
    for(int i = 0; i < kNumFrames; ++i) {
        auto frame = disparityQ->get<dai::ImgFrame>();
        REQUIRE(frame != nullptr);
        REQUIRE(frame->getWidth() > 0);
        REQUIRE(frame->getHeight() > 0);
        REQUIRE_FALSE(frame->getData().empty());
    }
}

TEST_CASE("GPUStereo converts camera frames to gray", "[GPUStereo][ondevice]") {
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::BGR888i);
    const bool rectify = GENERATE(true, false);
    CAPTURE(type, rectify);

    dai::Pipeline pipeline;
    if(!pipeline.getDefaultDevice()->isGpuStereoSupported()) SKIP("Requires GPUStereo support");

    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto gpu = pipeline.create<dai::node::GPUStereo>();
    gpu->setRectification(rectify).build(*left->requestOutput({1280, 800}, type), *right->requestOutput({1280, 800}, type));

    auto rectifiedQ = (*gpu->rectification)->output1.createOutputQueue();
    auto disparityQ = gpu->disparity.createOutputQueue();
    pipeline.start();

    bool timedOut = false;
    const auto rectified = rectifiedQ->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(rectified->getType() == dai::ImgFrame::Type::GRAY8);
    const auto disparity = disparityQ->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(disparity->getWidth() == 1280);
}
