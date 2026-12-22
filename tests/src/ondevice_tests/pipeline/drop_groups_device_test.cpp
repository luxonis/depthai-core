#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "device/TimesyncUdp.hpp"

using namespace std::chrono_literals;

namespace {

int64_t timestampNs(const dai::Buffer& buffer) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(buffer.getTimestamp().time_since_epoch()).count();
}

// A host node slower than the camera, so that the drop group must drop sets
class SlowSink : public dai::NodeCRTP<dai::node::ThreadedHostNode, SlowSink> {
   public:
    constexpr static const char* NAME = "SlowSink";
    Input in{*this, {"in", DEFAULT_GROUP, false, 1, {{{dai::DatatypeEnum::ImgFrame, true}}}, true}};
    std::mutex mtx;
    std::vector<int64_t> timestamps;

    void run() override {
        while(mainLoop()) {
            auto frame = in.tryGet<dai::ImgFrame>();
            if(!frame) {
                std::this_thread::sleep_for(1ms);
                continue;
            }
            {
                std::lock_guard<std::mutex> lock(mtx);
                timestamps.push_back(timestampNs(*frame));
            }
            std::this_thread::sleep_for(70ms);
        }
    }
};

std::vector<int64_t> within(const std::vector<int64_t>& timestamps, int64_t from, int64_t to) {
    std::vector<int64_t> kept;
    std::copy_if(timestamps.begin(), timestamps.end(), std::back_inserter(kept), [&](int64_t t) { return t >= from && t <= to; });
    return kept;
}

}  // namespace

TEST_CASE("A drop group spread over the host and a device drops the same frames in both places") {
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("Drop groups run on RVC4 devices only");
    if(!dai::TimesyncUdpResponder::withDevice(device.get(), [](dai::TimesyncUdpResponder&) {})) {
        SKIP("A drop group across the host and a device needs the device's UDP timesync link, which this device does not have");
    }
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->initialConfig->setOutputSize(160, 120);
    camera->requestOutput({320, 240}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f)->link(manip->inputImage);
    auto sink = pipeline.create<SlowSink>();
    camera->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f)->link(sink->in);
    constexpr auto tolerance = std::chrono::nanoseconds(1ms);
    const auto group = pipeline.createDropGroup(tolerance);
    manip->inputImage.setDropGroup(group);
    sink->in.setDropGroup(group);
    auto onDevice = manip->out.createOutputQueue(256, false);

    pipeline.start();
    std::vector<int64_t> deviceTimestamps;
    const auto end = std::chrono::steady_clock::now() + 4s;
    while(std::chrono::steady_clock::now() < end) {
        if(auto frame = onDevice->tryGet<dai::ImgFrame>()) {
            deviceTimestamps.push_back(timestampNs(*frame));
        } else {
            std::this_thread::sleep_for(1ms);
        }
    }
    pipeline.stop();

    std::vector<int64_t> hostTimestamps;
    {
        std::lock_guard<std::mutex> lock(sink->mtx);
        hostTimestamps = sink->timestamps;
    }
    REQUIRE(hostTimestamps.size() >= 20);
    REQUIRE(deviceTimestamps.size() <= 4 * 30 * 3 / 4);  // the slow sink takes at most every second frame, so the group drops sets
    // Two outputs of one capture can carry host timestamps a few microseconds apart: frames match within the group's tolerance
    const int64_t toleranceNs = tolerance.count();
    const int64_t from = std::max(hostTimestamps.front(), deviceTimestamps.front()) - toleranceNs;
    const int64_t to = std::min(hostTimestamps.back(), deviceTimestamps.back()) + toleranceNs;
    const auto onHost = within(hostTimestamps, from, to);
    const auto onTheDevice = within(deviceTimestamps, from, to);
    REQUIRE(onHost.size() == onTheDevice.size());
    for(size_t i = 0; i < onHost.size(); i++) {
        INFO("frame " << i << ": " << onHost[i] << " on the host, " << onTheDevice[i] << " on the device");
        REQUIRE(std::llabs(onHost[i] - onTheDevice[i]) <= toleranceNs);
    }
}
