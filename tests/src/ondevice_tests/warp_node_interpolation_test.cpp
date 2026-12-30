#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <tuple>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

namespace {
constexpr int inWidth = 128, inHeight = 96, outWidth = 64, outHeight = 48, left = 8, top = 6;

// Output (x, y) samples input (x + left, y + top)
std::shared_ptr<dai::node::Warp> cropWarp(dai::Pipeline& pipeline) {
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(outWidth, outHeight);
    warp->setMaxOutputFrameSize(outWidth * outHeight);
    warp->setWarpMesh(
        std::vector<std::pair<float, float>>{{left, top}, {left + outWidth - 1, top}, {left, top + outHeight - 1}, {left + outWidth - 1, top + outHeight - 1}},
        2,
        2);
    return warp;
}
}  // namespace

TEST_CASE("Warp with the default interpolation outputs frames", "[warp]") {
    dai::Pipeline pipeline;
    auto warp = cropWarp(pipeline);
    REQUIRE(warp->getInterpolation() == dai::Interpolation::AUTO);
    auto input = warp->inputImage.createInputQueue();
    auto output = warp->out.createOutputQueue();
    pipeline.start();

    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::GRAY8);
    frame->setSize(inWidth, inHeight);
    frame->setStride(inWidth);
    frame->setData(std::vector<uint8_t>(inWidth * inHeight, 128));
    input->send(frame);

    bool timedOut = false;
    auto warped = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(warped->getWidth() == outWidth);
    REQUIRE(warped->getHeight() == outHeight);
    pipeline.stop();
}

TEST_CASE("RVC4 Warp rejects nearest-neighbor interpolation at start", "[warp]") {
    // Waits up to 10 s without connecting: an RVC2 is still rebooting after the previous test closed it
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("Only RVC4 has no nearest-neighbor Warp");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(info));
    auto warp = cropWarp(pipeline);
    warp->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    warp->out.createOutputQueue();
    REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("NEAREST_NEIGHBOR (2) is not supported on RVC4"));
}

TEST_CASE("RVC4 Warp keeps a resized GRAY8 camera output running", "[warp]") {
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("RVC4-only test");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(info));
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(640, 480);
    warp->setMaxOutputFrameSize(640 * 480);
    warp->setWarpMesh(std::vector<std::pair<float, float>>{{0, 0}, {639, 0}, {0, 479}, {639, 479}}, 2, 2);
    camera->requestOutput({640, 480}, dai::ImgFrame::Type::GRAY8)->link(warp->inputImage);
    auto output = warp->out.createOutputQueue();
    pipeline.start();
    constexpr int moreFramesThanTheCameraPool = 30;
    for(int i = 0; i < moreFramesThanTheCameraPool; ++i) {
        bool timedOut = false;
        REQUIRE(output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut) != nullptr);
        REQUIRE_FALSE(timedOut);
    }
}
