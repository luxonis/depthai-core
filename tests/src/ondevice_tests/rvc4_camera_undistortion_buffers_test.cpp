// The GPU of the RVC4 undistorts camera frames in the buffers of the camera and of the output pool: no copy of an image per frame
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"

TEST_CASE("Undistorted camera output on RVC4 does not copy frames to the GPU") {
    std::mutex mutex;  // Used by the log callback: must outlive the pipeline and its device
    std::vector<std::string> gpuBufferLogs;
    dai::Pipeline pipeline;
    auto device = pipeline.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC4 || !device->hasGPU()) SKIP("Needs an RVC4 device with a GPU");

    device->setLogLevel(dai::LogLevel::TRACE);
    device->addLogCallback([&](dai::LogMessage message) {
        if(message.payload.find("ImageManip GPU created") == std::string::npos) return;
        std::lock_guard<std::mutex> lock(mutex);
        gpuBufferLogs.push_back(message.payload);
    });

    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto queue = camera->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, std::nullopt, true)->createOutputQueue();
    pipeline.start();
    constexpr int frames = 90;
    for(int i = 0; i < frames; ++i) {
        bool timedOut = false;
        REQUIRE(queue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut) != nullptr);
        REQUIRE_FALSE(timedOut);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    pipeline.stop();

    std::lock_guard<std::mutex> lock(mutex);
    const auto count = [&](const std::string& what) {
        return std::count_if(gpuBufferLogs.begin(), gpuBufferLogs.end(), [&](const std::string& line) { return line.find(what) != std::string::npos; });
    };
    CHECK(count("source buffer as staged") == 0);
    CHECK(count("destination buffer as staged") == 0);
    CHECK(count("source buffer as zero-copy") > 0);
    CHECK(count("destination buffer as zero-copy") > 0);
    // The camera and the output pool rotate through a few buffers; each is imported once, not once per frame
    CHECK(count("buffer as zero-copy") < frames / 2);
}
