#include <catch2/catch_all.hpp>
#include <chrono>
#include <depthai/depthai.hpp>
#include <stdexcept>
#include <thread>

#include "../helpers/fork_child.hpp"

// A fork() child gets none of the parent's threads. These children use a device the way a Python worker started with
// os.fork() or multiprocessing's fork and forkserver methods does, and must leave cleanly.

using namespace std::chrono_literals;
using dai::test::ChildExit;
using dai::test::exitedCleanly;
using dai::test::runInForkedChild;

namespace {

constexpr auto STREAM_TIMEOUT = 120s;            // device search and boot, then 30 frames
constexpr auto AUTO_CALIBRATION_TIMEOUT = 180s;  // device search and boot, then the first calibration result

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

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
void runAutoCalibration() {
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::make_pair(1280u, 800u));
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::make_pair(1280u, 800u));
    auto autoCalibration = pipeline.create<dai::node::AutoCalibration>()->build(left, right);
    autoCalibration->initialConfig->flashCalibration = false;  // never write a test device's EEPROM
    autoCalibration->initialConfig->mode = dai::AutoCalibrationConfig::Mode::CONTINUOUS;
    autoCalibration->initialConfig->sleepingTime = 1;
    autoCalibration->initialConfig->maxImagesPerRecalibration = 5;
    // The first result comes after maxIterations validations, and a validation that passes the data check but not the
    // calibration check adds a recalibration (about 17 s). One iteration bounds this to about 20 s, five can exceed 60 s.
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
#endif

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

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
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
#endif
