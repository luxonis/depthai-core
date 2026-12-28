#include <catch2/catch_all.hpp>
#include <chrono>
#include <depthai/depthai.hpp>
#include <stdexcept>

#include "../helpers/fork_child.hpp"

// A fork() child gets none of the parent's threads. These children use a device the way a Python worker started with
// os.fork() or multiprocessing's fork and forkserver methods does, and must leave cleanly.

using namespace std::chrono_literals;
using dai::test::ChildExit;
using dai::test::exitedCleanly;
using dai::test::runInForkedChild;

namespace {

constexpr auto STREAM_TIMEOUT = 120s;  // device search and boot, then 30 frames

void streamFrames() {
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    pipeline.setAutoCalibrationMode(dai::Pipeline::AutoCalibrationMode::OFF);
    auto camera = pipeline.create<dai::node::Camera>()->build(device->getConnectedCameras().at(0));
    auto queue = camera->requestOutput({640, 400})->createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 30; ++i) {
        if(!queue->get<dai::ImgFrame>()) throw std::runtime_error("no frame");
    }
    pipeline.stop();
}

}  // namespace

TEST_CASE("a fork child streams from a device and exits") {
    const auto how = GENERATE(ChildExit::Normal, ChildExit::Immediate);
    REQUIRE(exitedCleanly(runInForkedChild(streamFrames, how, STREAM_TIMEOUT)));
}

TEST_CASE("a fork child streams from a device the parent used and closed") {
    {
        dai::Device device;
        REQUIRE_FALSE(device.getConnectedCameras().empty());
    }
    REQUIRE(exitedCleanly(runInForkedChild(streamFrames, ChildExit::Normal, STREAM_TIMEOUT)));
}

TEST_CASE("two fork children stream from a device one after another") {
    REQUIRE(exitedCleanly(runInForkedChild(streamFrames, ChildExit::Normal, STREAM_TIMEOUT)));
    REQUIRE(exitedCleanly(runInForkedChild(streamFrames, ChildExit::Normal, STREAM_TIMEOUT)));
}
