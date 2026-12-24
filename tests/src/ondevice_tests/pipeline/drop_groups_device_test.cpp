#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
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

// Both got the same frames while both ran. Two outputs of one capture can carry host timestamps a few microseconds apart:
// frames match within the group's tolerance
void requireSameFrames(const std::vector<int64_t>& first, const std::vector<int64_t>& second, int64_t toleranceNs) {
    const int64_t from = std::max(first.front(), second.front()) - toleranceNs;
    const int64_t to = std::min(first.back(), second.back()) + toleranceNs;
    const auto a = within(first, from, to);
    const auto b = within(second, from, to);
    REQUIRE(a.size() == b.size());
    for(size_t i = 0; i < a.size(); i++) {
        INFO("frame " << i << ": " << a[i] << " and " << b[i]);
        REQUIRE(std::llabs(a[i] - b[i]) <= toleranceNs);
    }
}

// The timestamps of the frames that two queues get for a while, after the ones still in them are thrown away
std::pair<std::vector<int64_t>, std::vector<int64_t>> collect(dai::MessageQueue& first, dai::MessageQueue& second, std::chrono::milliseconds duration) {
    first.tryGetAll();
    second.tryGetAll();
    std::pair<std::vector<int64_t>, std::vector<int64_t>> timestamps;
    const auto end = std::chrono::steady_clock::now() + duration;
    while(std::chrono::steady_clock::now() < end) {
        auto a = first.tryGet<dai::ImgFrame>();
        auto b = second.tryGet<dai::ImgFrame>();
        if(a) timestamps.first.push_back(timestampNs(*a));
        if(b) timestamps.second.push_back(timestampNs(*b));
        if(!a && !b) std::this_thread::sleep_for(1ms);
    }
    return timestamps;
}

}  // namespace

TEST_CASE("A drop group spread over the host and a device drops the same frames in both places") {
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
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
    requireSameFrames(hostTimestamps, deviceTimestamps, tolerance.count());
}

TEST_CASE("A drop group over both LEONs of an RVC2 device drops the same frames on each") {
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC2) SKIP("Only RVC2 devices run nodes on two LEONs");
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto manip = pipeline.create<dai::node::ImageManip>();  // LeonRT
    manip->initialConfig->setOutputSize(160, 120);
    camera->requestOutput({320, 240}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f)->link(manip->inputImage);
    auto script = pipeline.create<dai::node::Script>();  // LeonOS, slower than the camera
    script->setScript(R"(
import time
while True:
    frame = node.inputs["in"].get()
    time.sleep(0.07)
    node.outputs["out"].send(frame)
)");
    camera->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f)->link(script->inputs["in"]);
    script->inputs["in"].setBlocking(false);
    script->inputs["in"].setMaxSize(1);
    constexpr auto tolerance = std::chrono::nanoseconds(1ms);
    const auto group = pipeline.createDropGroup(tolerance);
    manip->inputImage.setDropGroup(group);
    script->inputs["in"].setDropGroup(group);
    auto fromManip = manip->out.createOutputQueue(256, false);
    auto fromScript = script->outputs["out"].createOutputQueue(256, false);

    pipeline.start();
    std::vector<int64_t> manipTimestamps, scriptTimestamps;
    const auto end = std::chrono::steady_clock::now() + 4s;
    while(std::chrono::steady_clock::now() < end) {
        auto manipFrame = fromManip->tryGet<dai::ImgFrame>();
        auto scriptFrame = fromScript->tryGet<dai::ImgFrame>();
        if(manipFrame) manipTimestamps.push_back(timestampNs(*manipFrame));
        if(scriptFrame) scriptTimestamps.push_back(timestampNs(*scriptFrame));
        if(!manipFrame && !scriptFrame) std::this_thread::sleep_for(1ms);
    }
    pipeline.stop();

    REQUIRE(scriptTimestamps.size() >= 20);
    REQUIRE(manipTimestamps.size() <= 4 * 30 * 3 / 4);  // the slow script takes at most every second frame, so the group drops sets
    requireSameFrames(scriptTimestamps, manipTimestamps, tolerance.count());
}

TEST_CASE("A drop group over the host and both LEONs of an RVC2 device drops the same frames everywhere") {
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC2) SKIP("Only RVC2 devices run nodes on two LEONs");
    if(!dai::TimesyncUdpResponder::withDevice(device.get(), [](dai::TimesyncUdpResponder&) {})) {
        SKIP("A drop group across the host and a device needs the device's UDP timesync link, which this device does not have");
    }
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto small = camera->requestOutput({320, 240}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f);
    auto manip = pipeline.create<dai::node::ImageManip>();  // LeonRT
    manip->initialConfig->setOutputSize(160, 120);
    small->link(manip->inputImage);
    auto script = pipeline.create<dai::node::Script>();  // LeonOS
    script->setScript(R"(
while True:
    node.outputs["out"].send(node.inputs["in"].get())
)");
    small->link(script->inputs["in"]);
    auto sink = pipeline.create<SlowSink>();
    camera->requestOutput({640, 480}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f)->link(sink->in);
    constexpr auto tolerance = std::chrono::nanoseconds(1ms);
    const auto group = pipeline.createDropGroup(tolerance);
    manip->inputImage.setDropGroup(group);
    script->inputs["in"].setDropGroup(group);
    sink->in.setDropGroup(group);
    auto fromManip = manip->out.createOutputQueue(256, false);
    auto fromScript = script->outputs["out"].createOutputQueue(256, false);

    pipeline.start();
    std::vector<int64_t> manipTimestamps, scriptTimestamps;
    const auto end = std::chrono::steady_clock::now() + 4s;
    while(std::chrono::steady_clock::now() < end) {
        auto manipFrame = fromManip->tryGet<dai::ImgFrame>();
        auto scriptFrame = fromScript->tryGet<dai::ImgFrame>();
        if(manipFrame) manipTimestamps.push_back(timestampNs(*manipFrame));
        if(scriptFrame) scriptTimestamps.push_back(timestampNs(*scriptFrame));
        if(!manipFrame && !scriptFrame) std::this_thread::sleep_for(1ms);
    }
    pipeline.stop();

    std::vector<int64_t> hostTimestamps;
    {
        std::lock_guard<std::mutex> lock(sink->mtx);
        hostTimestamps = sink->timestamps;
    }
    REQUIRE(hostTimestamps.size() >= 20);
    REQUIRE(manipTimestamps.size() <= 4 * 30 * 3 / 4);  // the slow sink takes at most every second frame, so the group drops sets
    requireSameFrames(hostTimestamps, manipTimestamps, tolerance.count());
    requireSameFrames(hostTimestamps, scriptTimestamps, tolerance.count());
}

TEST_CASE("A drop group on a device uses the tolerance set while the pipeline runs") {
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    if(!dai::TimesyncUdpResponder::withDevice(device.get(), [](dai::TimesyncUdpResponder&) {})) {
        SKIP("A running pipeline changes a drop group on a device over the device's UDP timesync link, which this device does not have");
    }
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto small = camera->requestOutput({320, 240}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->initialConfig->setOutputSize(160, 120);
    small->link(manip->inputImage);
    auto script = pipeline.create<dai::node::Script>();  // on RVC2 the group spans both LEONs
    script->setScript(R"(
while True:
    node.outputs["out"].send(node.inputs["in"].get())
)");
    small->link(script->inputs["in"]);
    script->inputs["in"].setBlocking(true);
    constexpr auto wide = std::chrono::nanoseconds(50ms);  // longer than a frame: each input takes every second frame
    constexpr auto narrow = std::chrono::nanoseconds(1ms);
    auto group = pipeline.createDropGroup(wide);
    manip->inputImage.setDropGroup(group);
    script->inputs["in"].setDropGroup(group);
    auto fromManip = manip->out.createOutputQueue(256, false);
    auto fromScript = script->outputs["out"].createOutputQueue(256, false);

    pipeline.start();
    std::this_thread::sleep_for(1s);
    const auto [wideManip, wideScript] = collect(*fromManip, *fromScript, 3s);
    group.setTolerance(narrow);
    std::this_thread::sleep_for(500ms);
    const auto [narrowManip, narrowScript] = collect(*fromManip, *fromScript, 3s);
    pipeline.stop();

    for(const auto* timestamps : {&wideManip, &wideScript}) {  // the two can pair neighbouring frames: they are one instant at this tolerance
        REQUIRE(timestamps->size() >= 20);
        for(size_t i = 1; i < timestamps->size(); i++) REQUIRE((*timestamps)[i] - (*timestamps)[i - 1] > wide.count());
    }
    REQUIRE(narrowManip.size() > wideManip.size() * 3 / 2);
    REQUIRE(narrowScript.size() > wideScript.size() * 3 / 2);
    requireSameFrames(narrowManip, narrowScript, narrow.count());
}

TEST_CASE("A Sync of two synced cameras thinned to the same rate gets the same captures") {
    constexpr float SENSOR_FPS = 30.0f;
    constexpr float OUTPUT_FPS = 15.0f;
    dai::Pipeline pipeline;
    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, SENSOR_FPS);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, SENSOR_FPS);
    auto sync = pipeline.create<dai::node::Sync>();
    left->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, OUTPUT_FPS)->link(sync->inputs["left"]);
    right->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, OUTPUT_FPS)->link(sync->inputs["right"]);
    auto out = sync->out.createOutputQueue(64, false);
    pipeline.build();
    REQUIRE(sync->getSyncThreshold() == std::chrono::nanoseconds(std::llround(0.5e9 / SENSOR_FPS)));  // half the sensors' frame period
    REQUIRE(sync->inputs["left"].getDropGroup().getId() >= 0);

    pipeline.start();
    std::this_thread::sleep_for(1s);
    out->tryGetAll();
    int groups = 0;
    int64_t largestSpread = 0;
    const auto end = std::chrono::steady_clock::now() + 4s;
    while(std::chrono::steady_clock::now() < end) {
        auto group = out->tryGet<dai::MessageGroup>();
        if(!group) {
            std::this_thread::sleep_for(1ms);
            continue;
        }
        groups++;
        const int64_t spread = timestampNs(*group->get<dai::ImgFrame>("left")) - timestampNs(*group->get<dai::ImgFrame>("right"));
        largestSpread = std::max(largestSpread, spread < 0 ? -spread : spread);
    }
    pipeline.stop();
    INFO(groups << " groups, largest spread " << largestSpread << " ns");
    REQUIRE(groups >= 4 * OUTPUT_FPS * 3 / 4);  // a capture that one camera keeps, the other keeps too
    REQUIRE(groups <= 4 * OUTPUT_FPS * 11 / 10);
    REQUIRE(largestSpread < std::chrono::nanoseconds(1ms).count());  // the same capture, not one a sensor period later
}

TEST_CASE("A Sync makes a drop group only with a threshold it derives and cameras on every linked input") {
    dai::Pipeline pipeline;
    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, 30.0f);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, 30.0f);
    auto* leftOut = left->requestOutput({640, 400});
    auto* rightOut = right->requestOutput({640, 400});
    auto sync = [&](bool linkRight) {
        auto node = pipeline.create<dai::node::Sync>();
        leftOut->link(node->inputs["left"]);
        if(linkRight) rightOut->link(node->inputs["right"]);
        return node;
    };
    auto grouped = sync(true);
    auto ownThreshold = sync(true);
    ownThreshold->setSyncThreshold(5ms);
    auto outOfSync = sync(true);
    outOfSync->setSyncAttempts(0);
    auto deviceTime = sync(true);
    deviceTime->setTimestampSource(dai::node::Sync::TimestampSource::DEVICE);
    auto oneLinked = sync(false);
    auto hostFed = sync(false);
    auto queue = hostFed->inputs["right"].createInputQueue();  // no camera feeds this input
    auto userGrouped = sync(true);
    const auto own = pipeline.createDropGroup(1ms);
    userGrouped->inputs["left"].setDropGroup(own);
    pipeline.build();

    const auto group = grouped->inputs["left"].getDropGroup();
    REQUIRE(group.getId() >= 0);
    REQUIRE(grouped->inputs["right"].getDropGroup().getId() == group.getId());
    REQUIRE(group.getTolerance() == grouped->getSyncThreshold());
    for(const auto& node : {ownThreshold, outOfSync, deviceTime, oneLinked, hostFed}) {
        REQUIRE(node->inputs["left"].getDropGroup().getId() == -1);
        REQUIRE(node->inputs["right"].getDropGroup().getId() == -1);
    }
    REQUIRE(userGrouped->inputs["left"].getDropGroup().getId() == own.getId());
    REQUIRE(userGrouped->inputs["right"].getDropGroup().getId() == -1);
    REQUIRE(ownThreshold->getSyncThreshold() == 5ms);
    REQUIRE(hostFed->getSyncThreshold() == grouped->getSyncThreshold());  // from the camera of the other input
}
