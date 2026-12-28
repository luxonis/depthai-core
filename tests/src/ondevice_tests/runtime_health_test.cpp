#include <algorithm>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <thread>

#include "depthai/depthai.hpp"

namespace {

bool waitFor(const dai::Pipeline& pipeline, dai::HealthPart part, dai::HealthStatus status, std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while(std::chrono::steady_clock::now() < deadline) {
        const auto health = pipeline.getHealth();
        if(std::any_of(health.begin(), health.end(), [&](const auto& entry) { return entry.part == part && entry.status == status; })) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return false;
}

}  // namespace

TEST_CASE("A running pipeline reports a camera that stops") {
    dai::Pipeline pipeline;
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto output = camera->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, 10)->createOutputQueue(1, false);
    auto control = camera->inputControl.createInputQueue();
    std::atomic<int> changes{0};
    pipeline.setHealthCallback([&](const dai::PartHealth& health) {
        if(health.part == dai::HealthPart::CAMERA) ++changes;
    });
    pipeline.start();

    REQUIRE(waitFor(pipeline, dai::HealthPart::TEMPERATURE, dai::HealthStatus::GOOD, std::chrono::seconds(5)));

    auto stop = std::make_shared<dai::CameraControl>();
    stop->setStopStreaming();
    control->send(stop);
    REQUIRE(waitFor(pipeline, dai::HealthPart::CAMERA, dai::HealthStatus::WARNING, std::chrono::seconds(15)));
    REQUIRE(changes == 1);
}

TEST_CASE("Health monitoring can be turned off") {
    dai::Pipeline pipeline;
    auto output = pipeline.create<dai::node::Camera>()->build()->requestOutput({640, 400})->createOutputQueue(1, false);
    pipeline.setHealthMonitoring(false);
    pipeline.start();
    REQUIRE(output->get<dai::ImgFrame>() != nullptr);
    std::this_thread::sleep_for(std::chrono::seconds(2));
    REQUIRE(pipeline.getHealth().empty());
    REQUIRE_THROWS(pipeline.setHealthMonitoring(true));
}
