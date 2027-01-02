#include <catch2/catch_all.hpp>
#include <chrono>
#include <depthai/depthai.hpp>
#include <stdexcept>
#include <thread>

#include "../helpers/fork_child.hpp"

using namespace std::chrono_literals;
using dai::test::ChildExit;
using dai::test::exitedCleanly;
using dai::test::runInForkedChild;

namespace {

constexpr auto AUTO_CALIBRATION_TIMEOUT = 180s;

void runAutoCalibration() {
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::make_pair(1280u, 800u));
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::make_pair(1280u, 800u));
    auto autoCalibration = pipeline.create<dai::node::AutoCalibration>()->build(left, right);
    autoCalibration->initialConfig->flashCalibration = false;
    autoCalibration->initialConfig->mode = dai::AutoCalibrationConfig::Mode::CONTINUOUS;
    autoCalibration->initialConfig->sleepingTime = 1;
    autoCalibration->initialConfig->maxImagesPerRecalibration = 5;
    autoCalibration->initialConfig->maxIterations = 1;
    auto results = autoCalibration->output.createOutputQueue();
    pipeline.start();
    const auto deadline = std::chrono::steady_clock::now() + 60s;
    while(!results->tryGet()) {
        if(std::chrono::steady_clock::now() > deadline) throw std::runtime_error("AutoCalibration produced no result");
        std::this_thread::sleep_for(50ms);
    }
    pipeline.stop();
}

bool offers1280x800(dai::Device& device, dai::CameraBoardSocket socket) {
    for(const auto& feature : device.getConnectedCameraFeatures()) {
        if(feature.socket != socket) continue;
        for(const auto& config : feature.configs) {
            if(config.width == 1280 && config.height == 800) return true;
        }
    }
    return false;
}

}  // namespace

TEST_CASE("a fork child runs AutoCalibration and exits") {
    {
        dai::Device device;
        if(!offers1280x800(device, dai::CameraBoardSocket::CAM_B) || !offers1280x800(device, dai::CameraBoardSocket::CAM_C)) {
            SKIP("AutoCalibration needs CAM_B and CAM_C at 1280x800");
        }
    }
    const auto how = GENERATE(ChildExit::Normal, ChildExit::Immediate);
    REQUIRE(exitedCleanly(runInForkedChild(runAutoCalibration, how, AUTO_CALIBRATION_TIMEOUT)));
}
