#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <depthai/depthai.hpp>
#include <memory>

using namespace std::chrono_literals;

namespace {
constexpr std::pair<std::uint32_t, std::uint32_t> kAutoCalibrationRequiredResolution{1280u, 800u};

bool hasResolution(const std::shared_ptr<dai::Device>& device, dai::CameraBoardSocket socket, std::pair<std::uint32_t, std::uint32_t> resolution) {
    for(const auto& feature : device->getConnectedCameraFeatures()) {
        if(feature.socket != socket) continue;
        for(const auto& cfg : feature.configs) {
            if(cfg.width == resolution.first && cfg.height == resolution.second) return true;
        }
    }
    return false;
}
}  // namespace

TEST_CASE("AutoCalibration: an undrained blocking queue on one camera does not stall the other camera") {
    auto device = std::make_shared<dai::Device>();
    if(!hasResolution(device, dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution)
       || !hasResolution(device, dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution)) {
        SKIP("Skipping AutoCalibration test: CAM_B/C does not advertise 1280x800 required by AutoCalibration.");
    }

    constexpr float fps = 30.f;
    dai::Pipeline pipeline(device);
    auto camLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution, fps);
    auto camRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution, fps);
    pipeline.create<dai::node::AutoCalibration>()->build(camLeft, camRight);
    auto blockedQueue = camLeft->requestOutput({640, 400})->createOutputQueue(4, true);  // Never drained
    auto rightQueue = camRight->requestOutput({640, 400})->createOutputQueue(4, false);

    pipeline.start();
    const auto countRightFrames = [&](std::chrono::seconds duration) {
        int frames = 0;
        const auto end = std::chrono::steady_clock::now() + duration;
        while(std::chrono::steady_clock::now() < end) {
            bool timedOut = false;
            if(rightQueue->get<dai::ImgFrame>(100ms, timedOut)) ++frames;
        }
        return frames;
    };
    countRightFrames(3s);  // Long enough for the blocked queue to fill
    constexpr auto window = 2s;
    const int framesAfterStall = countRightFrames(window);
    pipeline.stop();
    pipeline.wait();

    REQUIRE(framesAfterStall >= int(fps * window.count() / 2));  // at least half the frame rate; 0 while stalled
}
