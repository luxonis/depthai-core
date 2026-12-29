#include <algorithm>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <string>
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

TEST_CASE("An RVC4 checks the lens of a camera that sends no images to the host") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("The lens check runs on the device only on RVC4");
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->initialConfig->setOutputSize(320, 200);
    camera->requestOutput({640, 400})->link(manip->inputImage);
    pipeline.start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    std::string message;
    while(std::chrono::steady_clock::now() < deadline && message.find("learns") == std::string::npos) {
        for(const auto& health : pipeline.getHealth()) {
            if(health.part == dai::HealthPart::CAMERA) message = health.message;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    REQUIRE_THAT(message, Catch::Matchers::ContainsSubstring("first learns"));
}
