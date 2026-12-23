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

TEST_CASE("GPUStereo supports compute modes, config options, and confidence semantics", "[GPUStereo][ondevice]") {
    const auto mode = GENERATE(dai::GPUStereoConfig::ComputeMode::GPU_ONLY, dai::GPUStereoConfig::ComputeMode::GPU_CPU);
    const bool temporal = GENERATE(true, false);
    CAPTURE(mode, temporal);

    dai::Pipeline pipeline;
    if(!pipeline.getDefaultDevice()->isGpuStereoSupported()) SKIP("Requires GPUStereo support");

    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, 30.0f);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, 30.0f);
    auto gpu = pipeline.create<dai::node::GPUStereo>();
    gpu->setRectification(true).build(*left->requestOutput({1280, 800}, dai::ImgFrame::Type::GRAY8),
                                      *right->requestOutput({1280, 800}, dai::ImgFrame::Type::GRAY8));
    constexpr std::uint8_t kConfThreshold = 25;
    gpu->initialConfig->setComputeMode(mode).setTemporalFilter(temporal).setMaxDisparity(128).setConfidenceThreshold(kConfThreshold);

    auto dispQ = gpu->disparity.createOutputQueue();
    auto confQ = gpu->confidenceMap.createOutputQueue();
    pipeline.start();

    bool timedOut = false;
    auto disp = dispQ->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE_FALSE(timedOut);
    auto conf = confQ->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(disp->getWidth() == 1280);
    REQUIRE(disp->getHeight() == 800);
    REQUIRE(conf->getWidth() == 1280);
    REQUIRE(conf->getHeight() == 800);

    // Higher confidence means more confident: every valid disparity pixel must meet the threshold.
    const auto* dispPtr = reinterpret_cast<const std::uint16_t*>(disp->getData().data());
    const auto* confPtr = conf->getData().data();
    const size_t pixels = static_cast<size_t>(disp->getWidth()) * disp->getHeight();
    size_t valid = 0;
    for(size_t i = 0; i < pixels; ++i) {
        if(dispPtr[i] > 0) {
            REQUIRE(confPtr[i] >= kConfThreshold);
            ++valid;
        }
    }
    REQUIRE(valid > 0);
}

TEST_CASE("GPUStereo supports non-4:3 resolution in GPU_ONLY mode", "[GPUStereo][ondevice]") {
    dai::Pipeline pipeline;
    if(!pipeline.getDefaultDevice()->isGpuStereoSupported()) SKIP("Requires GPUStereo support");

    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, 30.0f);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, 30.0f);
    auto gpu = pipeline.create<dai::node::GPUStereo>();
    gpu->setRectification(true).build(*left->requestOutput({1280, 720}, dai::ImgFrame::Type::GRAY8),
                                      *right->requestOutput({1280, 720}, dai::ImgFrame::Type::GRAY8));
    gpu->initialConfig->setComputeMode(dai::GPUStereoConfig::ComputeMode::GPU_ONLY);

    auto dispQ = gpu->disparity.createOutputQueue();
    pipeline.start();

    bool timedOut = false;
    auto disp = dispQ->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(disp->getWidth() == 1280);
    REQUIRE(disp->getHeight() == 720);
}
