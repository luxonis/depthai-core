#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

constexpr int WIDTH = 64, HEIGHT = 48;

std::shared_ptr<dai::ImgFrame> makeFrame(dai::ImgFrame::Type type, size_t bytesPerPixel) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(WIDTH, HEIGHT);
    frame->setStride(static_cast<unsigned int>(WIDTH * bytesPerPixel));
    frame->setData(std::vector<uint8_t>(WIDTH * HEIGHT * bytesPerPixel, 4));
    frame->setTransformation(dai::ImgTransformation(WIDTH, HEIGHT, {{{50, 0, WIDTH / 2.0F}, {0, 50, HEIGHT / 2.0F}, {0, 0, 1}}}));
    return frame;
}

std::shared_ptr<dai::MessageGroup> makeGroup(const std::shared_ptr<dai::node::RGBD>& rgbd) {
    auto group = std::make_shared<dai::MessageGroup>();
    group->add(rgbd->colorInputName, makeFrame(dai::ImgFrame::Type::RGB888i, 3));
    group->add(rgbd->depthInputName, makeFrame(dai::ImgFrame::Type::RAW16, 2));
    return group;
}

}  // namespace

TEST_CASE("RGBD without a connected output waits for frames and consumes them") {
    dai::Pipeline pipeline(false);
    auto rgbd = pipeline.create<dai::node::RGBD>()->build();
    rgbd->sync->setRunOnHost(true);
    auto* synced = rgbd->getInputRef("inSync");
    REQUIRE(synced != nullptr);
    pipeline.start();

    synced->send(makeGroup(rgbd));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(synced->has() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(5));

    REQUIRE_FALSE(synced->has());
    REQUIRE(pipeline.isRunning());
    pipeline.stop();
}

TEST_CASE("RGBD sends a point cloud to a connected output") {
    dai::Pipeline pipeline(false);
    auto rgbd = pipeline.create<dai::node::RGBD>()->build();
    rgbd->sync->setRunOnHost(true);
    auto cloudQueue = rgbd->pcl.createOutputQueue();
    pipeline.start();

    rgbd->getInputRef("inSync")->send(makeGroup(rgbd));
    bool timedOut = false;
    const auto cloud = cloudQueue->get<dai::PointCloudData>(std::chrono::seconds(5), timedOut);

    REQUIRE_FALSE(timedOut);
    REQUIRE(cloud != nullptr);
    REQUIRE(cloud->getPoints().size() == static_cast<size_t>(WIDTH * HEIGHT));
    pipeline.stop();
}
