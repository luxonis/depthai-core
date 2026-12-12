#include <httplib.h>

#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

#include "camera_test_utils.hpp"
#include "depthai/depthai.hpp"

namespace {

using namespace std::chrono_literals;

nlohmann::json get(httplib::Client& gate, const std::string& path) {
    auto response = gate.Get(path);
    REQUIRE(response);
    REQUIRE(response->status == 200);
    return nlohmann::json::parse(response->body);
}

// The device owns an exclusive session. Keep its ID so an older, successful exit cannot mask a crash.
std::string runningSession(httplib::Client& gate) {
    const auto sessions = get(gate, "/api/v1/sessions");
    std::string id;
    for(const auto& session : sessions.at("sessions")) {
        if(session.at("state") != "RUNNING") continue;
        REQUIRE(id.empty());
        id = session.at("id").get<std::string>();
    }
    REQUIRE_FALSE(id.empty());
    return id;
}

}  // namespace

TEST_CASE("A streaming camera exits cleanly and can be reopened", "[camera-hil]") {
    const bool fullQueue = GENERATE(false, true);
    std::string deviceId;
    for(int cycle = 0; cycle < 8; ++cycle) {
        CAPTURE(cycle, fullQueue);
        auto device = std::make_shared<dai::Device>();
        REQUIRE(device->getPlatform() == dai::Platform::RVC2NG);
        if(cycle == 0) deviceId = device->getDeviceId();
        REQUIRE(device->getDeviceId() == deviceId);
        const auto info = device->getDeviceInfo();
        REQUIRE(info.protocol == X_LINK_TCP_IP);
        httplib::Client gate(info.name, 11492);
        gate.set_connection_timeout(2);
        gate.set_read_timeout(2);
        const auto id = runningSession(gate);
        CAPTURE(id);
        std::chrono::steady_clock::time_point start;
        {
            dai::Pipeline pipeline(device);
            auto camera = pipeline.create<dai::node::Camera>()->build();
            auto queue = camera->requestOutput({1280, 800}, dai::ImgFrame::Type::NV16)->createOutputQueue(1, fullQueue);
            pipeline.start();
            const auto first = camera_test::nextFrame(queue);
            const auto next = camera_test::nextFrame(queue);
            REQUIRE(next->getSequenceNum() > first->getSequenceNum());
            REQUIRE(next->getType() == dai::ImgFrame::Type::NV16);
            REQUIRE(next->getData().size() == 1280 * 800 * 2);
            if(fullQueue) {
                // Leave the next frame unread so the producer can block on the one-slot queue.
                const auto deadline = std::chrono::steady_clock::now() + 2s;
                while(!queue->isFull() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(5ms);
                REQUIRE(queue->isFull());
            }
            start = std::chrono::steady_clock::now();
            if(cycle % 2 == 0) {
                pipeline.stop();
                pipeline.wait();
                REQUIRE_FALSE(pipeline.isRunning());
            }
            // Odd cycles exercise implicit shutdown when the pipeline leaves scope.
        }
        const auto elapsed = std::chrono::steady_clock::now() - start;
        CAPTURE(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());
        REQUIRE(device->isClosed());
        // A forced shutdown can return success to the host. Require a normal process exit as well.
        const auto session = get(gate, "/api/v1/sessions/" + id);
        REQUIRE(session.at("state") == "STOPPED");
        REQUIRE(elapsed < 5s);
    }
}
