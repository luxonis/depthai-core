#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

// A host that is killed cannot stop its pipeline. Its device has to end the session on its own, and nothing of it may be
// left for the next one.

namespace {

using namespace std::chrono_literals;
constexpr const char* READY_FD = "RESTART_TEST_READY_FD";

struct Encoding {
    dai::Pipeline pipeline;
    std::vector<std::shared_ptr<dai::MessageQueue>> queues;

    Encoding() {
        using Profile = dai::VideoEncoderProperties::Profile;
        auto camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
        for(const auto profile : {Profile::H265_MAIN, Profile::MJPEG}) {
            auto* output = camera->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 15.0f);
            auto encoder = pipeline.create<dai::node::VideoEncoder>()->build(*output);
            encoder->setDefaultProfilePreset(15.0f, profile);
            queues.push_back(encoder->out.createOutputQueue());
        }
        pipeline.start();
    }

    bool encodes() {
        for(int frame = 0; frame < 5; ++frame) {
            for(const auto& queue : queues) {
                bool timedOut = false;
                const auto encoded = queue->get<dai::EncodedFrame>(10s, timedOut);
                if(timedOut || encoded == nullptr || encoded->getData().empty()) return false;
            }
        }
        return true;
    }
};

// Starts this executable again as a host that encodes, and kills it while it does. Returns whether it encoded.
bool encodeUntilKilled() {
    int ready[2];
    REQUIRE(pipe(ready) == 0);
    const auto child = fork();
    REQUIRE(child >= 0);
    if(child == 0) {
        close(ready[0]);
        setenv(READY_FD, std::to_string(ready[1]).c_str(), 1);
        execl("/proc/self/exe", "restart_after_abrupt_exit_test", "[abrupt-exit-host]", nullptr);
        _exit(127);
    }
    close(ready[1]);
    pollfd event{ready[0], POLLIN, 0};
    char byte = 0;
    const bool encoded = poll(&event, 1, 60000) == 1 && read(ready[0], &byte, 1) == 1;
    kill(child, SIGKILL);
    waitpid(child, nullptr, 0);
    close(ready[0]);
    return encoded;
}

}  // namespace

TEST_CASE("Host that encodes until it is killed", "[.][abrupt-exit-host]") {
    const char* fd = std::getenv(READY_FD);
    REQUIRE(fd != nullptr);
    Encoding encoding;
    REQUIRE(encoding.encodes());
    REQUIRE(write(std::atoi(fd), "x", 1) == 1);
    while(encoding.encodes()) {
    }
}

TEST_CASE("The device encodes again after each host that was killed while it encoded") {
    // A TCP firmware sees its host go away and stops its encoders. Over USB nothing tells it.
    const auto devices = dai::Device::getAllAvailableDevices();
    if(std::none_of(devices.begin(), devices.end(), [](const auto& device) { return device.protocol == X_LINK_USB_EP; })) SKIP("Requires a USB device");
    // The RTOS of RVC2NG has 8 streams per encoder: a stream that each killed host leaves uses them up
    constexpr int KILLS = 10;
    for(int i = 0; i < KILLS; ++i) {
        CAPTURE(i);
        REQUIRE(encodeUntilKilled());
    }
    Encoding encoding;
    REQUIRE(encoding.encodes());
}
