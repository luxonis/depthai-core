#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

using namespace std::chrono_literals;

std::shared_ptr<dai::ImgFrame> nextFrame(dai::MessageQueue& queue) {
    bool timedOut = false;
    auto frame = queue.get<dai::ImgFrame>(15s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(frame != nullptr);
    return frame;
}

double secondsBetween(const dai::ImgFrame& from, const dai::ImgFrame& to) {
    return std::chrono::duration<double>(to.getTimestampDevice() - from.getTimestampDevice()).count();
}

std::vector<dai::CameraBoardSocket> imageSockets(dai::Pipeline& pipeline) {
    std::vector<dai::CameraBoardSocket> sockets;
    for(const auto& camera : pipeline.getDefaultDevice()->getConnectedCameraFeatures()) {
        const auto& types = camera.supportedTypes;
        if(!types.empty() && (types.front() == dai::CameraSensorType::COLOR || types.front() == dai::CameraSensorType::MONO)) sockets.push_back(camera.socket);
    }
    return sockets;
}

}  // namespace

TEST_CASE("All cameras of a device count their frames from one moment") {
    dai::Pipeline pipeline;
    const auto sockets = imageSockets(pipeline);
    if(sockets.size() < 2) SKIP("The device has fewer than two cameras");
    const float firstFps = GENERATE(30.0f, 15.0f);
    CAPTURE(firstFps);

    std::vector<std::shared_ptr<dai::MessageQueue>> queues;
    for(const auto socket : sockets) {
        auto camera = pipeline.create<dai::node::Camera>()->build(socket, std::nullopt, queues.empty() ? firstFps : 30.0f);
        queues.push_back(camera->requestOutput({640, 400})->createOutputQueue(30, false));
    }
    pipeline.start();

    std::shared_ptr<dai::ImgFrame> reference;
    for(auto& queue : queues) {
        const auto frame = nextFrame(*queue);
        CHECK(frame->getSequenceNum() == 0);
        if(reference == nullptr) reference = frame;
        // Frame 0 is the one that is nearest to the common moment. An OS without the exact start leaves the cameras at any phase
        CHECK(std::abs(secondsBetween(*reference, *frame)) < 0.5 / firstFps + 0.5 / 30);
    }
}

TEST_CASE("A stopped camera does not delay the others and joins their count") {
    dai::Pipeline pipeline;
    const auto sockets = imageSockets(pipeline);
    if(sockets.size() < 2) SKIP("The device has fewer than two cameras");
    constexpr float STOPPED_FPS = 30.0f;
    const float otherFps = GENERATE(30.0f, 20.0f);
    CAPTURE(otherFps);

    auto stopped = pipeline.create<dai::node::Camera>()->build(sockets[0], std::nullopt, STOPPED_FPS);
    auto other = pipeline.create<dai::node::Camera>()->build(sockets[1], std::nullopt, otherFps);
    stopped->initialControl.setStopStreaming();
    auto stoppedQueue = stopped->requestOutput({640, 400})->createOutputQueue(30, false);
    auto otherQueue = other->requestOutput({640, 400})->createOutputQueue(30, false);
    auto controlQueue = stopped->inputControl.createInputQueue();
    pipeline.start();

    const auto first = nextFrame(*otherQueue);
    CHECK(first->getSequenceNum() == 0);
    std::this_thread::sleep_for(2s);
    CHECK_FALSE(stoppedQueue->has());
    auto control = std::make_shared<dai::CameraControl>();
    control->setStartStreaming();
    controlQueue->send(control);
    const auto joined = nextFrame(*stoppedQueue);
    CHECK(std::abs(secondsBetween(*first, *joined) * STOPPED_FPS - static_cast<double>(joined->getSequenceNum())) < 1.0);
}

TEST_CASE("A picture that a camera has no buffer for leaves a gap in its frame numbers") {
    dai::Pipeline pipeline;
    const auto sockets = imageSockets(pipeline);
    constexpr float FPS = 30.0f;

    std::vector<std::shared_ptr<dai::MessageQueue>> queues;
    for(const auto socket : sockets) {
        auto camera = pipeline.create<dai::node::Camera>()->build(socket, std::nullopt, FPS);
        camera->setOutputsNumFramesPool(3);  // too few to get every picture
        queues.push_back(camera->requestOutput({640, 400})->createOutputQueue(30, false));
    }
    pipeline.start();

    for(auto& queue : queues) {
        const auto first = nextFrame(*queue);
        for(int i = 0; i < 60; ++i) {
            const auto frame = nextFrame(*queue);
            const auto numbers = static_cast<double>(frame->getSequenceNum() - first->getSequenceNum());
            REQUIRE(std::abs(secondsBetween(*first, *frame) * FPS - numbers) < 0.5);
        }
    }
}
