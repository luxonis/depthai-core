#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

// Runs a ToF pipeline with these frequencies (empty: the default ones) and returns the number of depth frames in 5 s
int countDepthFrames(const std::vector<float>& frequenciesMHz) {
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto tof = pipeline.create<dai::node::ToF>()->build(dai::CameraBoardSocket::AUTO, dai::ToFConfig::Profile::MID_RANGE, std::nullopt, frequenciesMHz);
    REQUIRE(tof->tofBaseNode.getModulationFrequencies().size() == frequenciesMHz.size());
    auto depthQueue = tof->depth.createOutputQueue();
    pipeline.start();

    int frames = 0;
    const auto start = std::chrono::steady_clock::now();
    while(std::chrono::steady_clock::now() - start < std::chrono::seconds(20) && frames < 30) {  // The device can restart once to load the frequencies
        bool timedOut = false;
        auto depth = depthQueue->get<dai::ImgFrame>(std::chrono::milliseconds(500), timedOut);
        if(timedOut || !depth) continue;
        REQUIRE(depth->getWidth() > 0);
        REQUIRE(depth->getHeight() > 0);
        ++frames;
    }
    pipeline.stop();
    return frames;
}

}  // namespace

TEST_CASE("ToF runs modulation frequencies of the user", "[ToF]") {
    for(const auto& frequenciesMHz : std::vector<std::vector<float>>{{150.0f, 20.0f}, {200.0f, 185.714286f, 157.142857f}, {60.0f}}) {
        INFO("frequencies: " << frequenciesMHz.size());
        REQUIRE(countDepthFrames(frequenciesMHz) >= 30);
    }
    REQUIRE(countDepthFrames({}) >= 30);  // Back to the default frequencies: also leaves the device as it was
}

TEST_CASE("ToF gives no depth at the end of the unwrapping range", "[ToF]") {
    // 111.11 / 100 / 144.44 MHz: 10:9:13 times 11.11 MHz, unwrapping range 13491 mm. Pixels without a valid depth (dark
    // surfaces, the corners of the image) must be 0, not the end of the range.
    constexpr float rangeMm = 299792458.0f / (2.0f * 100.0f / 9.0f * 1e6f) * 1000.0f;
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto tof = pipeline.create<dai::node::ToF>()->build(
        dai::CameraBoardSocket::AUTO, dai::ToFConfig::Profile::MID_RANGE, std::nullopt, {1000.0f / 9.0f, 100.0f, 1300.0f / 9.0f});
    auto depthQueue = tof->depth.createOutputQueue();
    pipeline.start();

    int frames = 0;
    double maxDepthMm = 0.0;
    const auto start = std::chrono::steady_clock::now();
    while(std::chrono::steady_clock::now() - start < std::chrono::seconds(20) && frames < 30) {  // The device can restart once to load the frequencies
        bool timedOut = false;
        auto depth = depthQueue->get<dai::ImgFrame>(std::chrono::milliseconds(500), timedOut);
        if(timedOut || !depth) continue;
        double frameMax = 0.0;
        cv::minMaxLoc(depth->getFrame(), nullptr, &frameMax);
        maxDepthMm = std::max(maxDepthMm, frameMax);
        ++frames;
    }
    pipeline.stop();
    REQUIRE(frames >= 30);
    INFO("maximum depth " << maxDepthMm << " mm, unwrapping range " << rangeMm << " mm");
    REQUIRE(maxDepthMm > 0.0);
    REQUIRE(maxDepthMm < 0.995 * rangeMm);
}

TEST_CASE("ToF rejects invalid modulation frequencies", "[ToF]") {
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto tof = pipeline.create<dai::node::ToF>();
    REQUIRE_THROWS(tof->build(dai::CameraBoardSocket::AUTO, dai::ToFConfig::Profile::MID_RANGE, std::nullopt, {100.0f, 90.0f, 80.0f, 70.0f}));
    REQUIRE_THROWS(tof->build(dai::CameraBoardSocket::AUTO, dai::ToFConfig::Profile::MID_RANGE, std::nullopt, {1000.0f}));
}
