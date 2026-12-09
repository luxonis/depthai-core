#include <algorithm>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

std::vector<dai::CameraBoardSocket> thermalSockets(const std::shared_ptr<dai::Device>& device) {
    std::vector<dai::CameraBoardSocket> sockets;
    for(const auto& features : device->getConnectedCameraFeatures()) {
        if(std::find(features.supportedTypes.begin(), features.supportedTypes.end(), dai::CameraSensorType::THERMAL) != features.supportedTypes.end()) {
            sockets.push_back(features.socket);
        }
    }
    return sockets;
}

// Waits up to 10 s for a device without connecting to it, as an RVC2 that the previous case closed is still rebooting.
// Connects only to a device of the given platform, else returns nullptr.
std::shared_ptr<dai::Device> openDevice(std::optional<XLinkPlatform_t> platform = std::nullopt) {
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(platform && info.platform != *platform) return nullptr;
    return std::make_shared<dai::Device>(info);
}

std::optional<dai::CameraBoardSocket> rvc4ThermalSocket(const std::shared_ptr<dai::Device>& device) {
    if(!device) return std::nullopt;
    const auto sockets = thermalSockets(device);
    if(sockets.empty()) return std::nullopt;
    return sockets.front();
}

std::shared_ptr<dai::ImgFrame> nextFrame(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(60), timedOut);  // the Seek Eagle's first frame comes 6-15 s after the start
    REQUIRE_FALSE(timedOut);
    REQUIRE(frame != nullptr);
    return frame;
}

float halfToFloat(uint16_t half) {
    const uint32_t exponent = (half >> 10) & 0x1Fu, mantissa = half & 0x3FFu;
    float value = 0;
    if(exponent == 0) {
        value = std::ldexp(static_cast<float>(mantissa), -24);
    } else if(exponent == 31) {
        value = mantissa != 0 ? std::numeric_limits<float>::quiet_NaN() : std::numeric_limits<float>::infinity();
    } else {
        value = std::ldexp(static_cast<float>(mantissa | 0x400u), static_cast<int>(exponent) - 25);
    }
    return (half & 0x8000u) != 0 ? -value : value;
}

float medianTemperature(dai::ImgFrame& frame) {
    const auto data = frame.getData();
    std::vector<float> values;
    for(size_t i = 0; i + 1 < data.size(); i += 2) {
        const float value = halfToFloat(static_cast<uint16_t>(data[i] | data[i + 1] << 8));
        if(std::isfinite(value)) values.push_back(value);
    }
    REQUIRE_FALSE(values.empty());
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2), values.end());
    return values[values.size() / 2];
}

int lumaRange(dai::ImgFrame& frame) {
    const auto data = frame.getData();
    const size_t end = std::min<size_t>(data.size(), static_cast<size_t>(frame.getStride()) * frame.getHeight());
    REQUIRE(end > 0);
    const auto [lo, hi] = std::minmax_element(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(end));
    return static_cast<int>(*hi) - static_cast<int>(*lo);
}

}  // namespace

// Two Thermal nodes on one socket used to build, then the second one took the frames of the first and the pipeline ran with no output
TEST_CASE("Thermal: a second Thermal node on the same socket is refused at build") {
    dai::Pipeline pipeline(openDevice());
    const auto sockets = thermalSockets(pipeline.getDefaultDevice());
    if(sockets.empty()) SKIP("The device has no thermal camera");

    auto first = pipeline.create<dai::node::Thermal>()->build(sockets.front());
    REQUIRE(first->getBoardSocket() == sockets.front());

    auto second = pipeline.create<dai::node::Thermal>();
    REQUIRE_THROWS_WITH(second->build(sockets.front()), Catch::Matchers::ContainsSubstring("already used by another Thermal node"));
    if(sockets.size() == 1) {
        REQUIRE_THROWS_WITH(second->build(), Catch::Matchers::ContainsSubstring("every thermal camera of the device is already used"));
    } else {
        REQUIRE(second->build()->getBoardSocket() != sockets.front());
    }
}

// A Camera node on the thermal socket of an RVC4 device failed only on the device, and AUTO could pick that socket
TEST_CASE("Thermal: the Camera node refuses a thermal socket and AUTO skips it") {
    dai::Pipeline pipeline(openDevice());
    auto device = pipeline.getDefaultDevice();
    const auto sockets = thermalSockets(device);
    if(sockets.empty()) SKIP("The device has no thermal camera");
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("Only RVC4 refuses a Camera node on a thermal socket");

    REQUIRE_THROWS_WITH(pipeline.create<dai::node::Camera>()->build(sockets.front()),
                        Catch::Matchers::ContainsSubstring("is a thermal camera: use the Thermal node"));
    bool otherCamera = false;
    for(const auto& features : device->getConnectedCameraFeatures()) {
        const bool autoSocket = features.socket == dai::CameraBoardSocket::CAM_A || features.socket == dai::CameraBoardSocket::CAM_B
                                || features.socket == dai::CameraBoardSocket::CAM_C;
        if(autoSocket && std::find(sockets.begin(), sockets.end(), features.socket) == sockets.end()) otherCamera = true;
    }
    if(otherCamera) {
        const auto socket = pipeline.create<dai::node::Camera>()->build()->getBoardSocket();
        REQUIRE(std::find(sockets.begin(), sockets.end(), socket) == sockets.end());
    } else {
        REQUIRE_THROWS(pipeline.create<dai::node::Camera>()->build());
    }
}

// Linking the raw output on RVC2 built a pipeline whose raw output never sent a frame
TEST_CASE("Thermal: the raw output is refused on RVC2") {
    auto device = openDevice(X_LINK_MYRIAD_X);
    if(!device) SKIP("Only RVC2 has no raw thermal frames");
    dai::Pipeline pipeline(device);
    const auto sockets = thermalSockets(device);
    if(sockets.empty()) SKIP("The device has no thermal camera");

    auto thermal = pipeline.create<dai::node::Thermal>()->build(sockets.front());
    auto rawQueue = thermal->raw.createOutputQueue();
    REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("raw output is RVC4 only"));
}

// RVC4 discovery gave the host the Seek Eagle's wire mode size instead of the size of its frames
TEST_CASE("Thermal: RVC4 discovery reports the thermal camera's output size") {
    auto device = openDevice(X_LINK_RVC4);
    const auto socket = rvc4ThermalSocket(device);
    if(!socket) SKIP("The device is not an RVC4 with a thermal camera");

    for(const auto& features : device->getConnectedCameraFeatures()) {
        if(features.socket != *socket) continue;
        CHECK(features.width == 320);
        CHECK(features.height == 240);
        REQUIRE_FALSE(features.configs.empty());
        for(const auto& config : features.configs) {
            CHECK(config.width == 320);
            CHECK(config.height == 240);
        }
    }
}

// The RVC4 color output was YUV422i, which RVC4 ImageManip does not take
TEST_CASE("Thermal: RVC4 color output is NV12 and goes through ImageManip") {
    auto device = openDevice(X_LINK_RVC4);
    const auto socket = rvc4ThermalSocket(device);
    if(!socket) SKIP("The device is not an RVC4 with a thermal camera");

    dai::Pipeline pipeline(device);
    auto thermal = pipeline.create<dai::node::Thermal>()->build(*socket);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->initialConfig->setOutputSize(160, 120);
    thermal->color.link(manip->inputImage);
    auto colorQueue = thermal->color.createOutputQueue(4, false);
    auto rawQueue = thermal->raw.createOutputQueue(4, false);
    auto manipQueue = manip->out.createOutputQueue(4, false);
    pipeline.start();

    const auto color = nextFrame(colorQueue);
    CHECK(color->getType() == dai::ImgFrame::Type::NV12);
    CHECK(color->getWidth() == 320);
    CHECK(color->getHeight() == 240);
    CHECK(color->getData().size() >= 320 * 240 * 3 / 2);
    const auto raw = nextFrame(rawQueue);
    CHECK(raw->getType() == dai::ImgFrame::Type::RAW16);
    CHECK(raw->getWidth() == 320);
    CHECK(raw->getHeight() == 240);
    const auto resized = nextFrame(manipQueue);
    CHECK(resized->getWidth() == 160);
    CHECK(resized->getHeight() == 120);
}

// Orientation flipped the pixels but not the frames' transformation, so Align mirrored the thermal overlay
TEST_CASE("Thermal: RVC4 orientation flips the frames' transformation") {
    auto device = openDevice(X_LINK_RVC4);
    const auto socket = rvc4ThermalSocket(device);
    if(!socket) SKIP("The device is not an RVC4 with a thermal camera");

    dai::Pipeline pipeline(device);
    auto thermal = pipeline.create<dai::node::Thermal>()->build(*socket);
    thermal->initialConfig->imageParams.orientation = dai::ThermalConfig::Mirror;
    auto temperatureQueue = thermal->temperature.createOutputQueue(4, false);
    auto configQueue = thermal->inputConfig.createInputQueue();
    pipeline.start();

    auto matrix = nextFrame(temperatureQueue)->transformation.getMatrix();
    CHECK(matrix[0][0] < 0);
    CHECK(matrix[1][1] > 0);

    auto config = std::make_shared<dai::ThermalConfig>();
    config->imageParams.orientation = dai::ThermalConfig::Flip;
    configQueue->send(config);
    bool flipped = false;
    for(int i = 0; i < 100 && !flipped; i++) {  // the config reaches the sensor a few frames later
        matrix = nextFrame(temperatureQueue)->transformation.getMatrix();
        flipped = matrix[0][0] > 0 && matrix[1][1] < 0;
    }
    CHECK(flipped);
}

// A NaN temperatureOffset made every pixel about -2019 deg C, and linearMin above linearMax gave a black color image
TEST_CASE("Thermal: RVC4 ignores invalid ThermalConfig values") {
    auto device = openDevice(X_LINK_RVC4);
    const auto socket = rvc4ThermalSocket(device);
    if(!socket) SKIP("The device is not an RVC4 with a thermal camera");

    dai::Pipeline pipeline(device);
    auto thermal = pipeline.create<dai::node::Thermal>()->build(*socket);
    thermal->initialConfig->ambientParams.temperatureOffset = std::numeric_limits<float>::quiet_NaN();
    thermal->initialConfig->agcParams.mode = dai::ThermalConfig::ThermalAGCMode::LINEAR;
    thermal->initialConfig->agcParams.linearLockMode = dai::ThermalConfig::ThermalLinearAGCLockMode::MANUAL;
    thermal->initialConfig->agcParams.linearMin = 40.0f;
    thermal->initialConfig->agcParams.linearMax = 20.0f;
    auto temperatureQueue = thermal->temperature.createOutputQueue(4, false);
    auto colorQueue = thermal->color.createOutputQueue(4, false);
    pipeline.start();

    const float median = medianTemperature(*nextFrame(temperatureQueue));
    CHECK(median > -40.0f);
    CHECK(median < 100.0f);
    CHECK(lumaRange(*nextFrame(colorQueue)) > 50);
}

// Two Thermal nodes made without build() both took the RVC4 thermal camera, and the second one's Seek SDK ran out of memory
TEST_CASE("Thermal: RVC4 refuses a second Thermal node on the same camera without build()") {
    auto device = openDevice(X_LINK_RVC4);
    const auto sockets = device ? thermalSockets(device) : std::vector<dai::CameraBoardSocket>{};
    if(sockets.size() != 1) SKIP("The device is not an RVC4 with one thermal camera");

    dai::Pipeline pipeline(device);
    auto first = pipeline.create<dai::node::Thermal>();
    auto second = pipeline.create<dai::node::Thermal>();
    auto firstQueue = first->color.createOutputQueue(4, false);
    auto secondQueue = second->color.createOutputQueue(4, false);
    REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("already used by another Thermal node"));
}

// The configs between two Seek frames were merged, so a later config's triggerFFC = false dropped the earlier shutter trigger
TEST_CASE("Thermal: RVC4 keeps a shutter trigger that a later config does not repeat") {
    using namespace std::chrono_literals;
    auto device = openDevice(X_LINK_RVC4);
    const auto socket = rvc4ThermalSocket(device);
    if(!socket) SKIP("The device is not an RVC4 with a thermal camera");

    dai::Pipeline pipeline(device);
    auto thermal = pipeline.create<dai::node::Thermal>()->build(*socket);
    thermal->initialConfig->ffcParams.autoFFC = false;  // no shutter cycles but the triggered one
    auto temperatureQueue = thermal->temperature.createOutputQueue(8, false);
    auto configQueue = thermal->inputConfig.createInputQueue();
    pipeline.start();
    const auto largestGap = [&temperatureQueue](int frames) {  // a shutter cycle stops the frames for about 0.4 s
        auto previous = nextFrame(temperatureQueue)->getTimestampDevice();
        std::chrono::steady_clock::duration largest{};
        for(int i = 0; i < frames; i++) {
            const auto timestamp = nextFrame(temperatureQueue)->getTimestampDevice();
            largest = std::max(largest, timestamp - previous);
            previous = timestamp;
        }
        return largest;
    };
    for(int i = 0; i < 100; i++) nextFrame(temperatureQueue);
    REQUIRE(largestGap(60) < 300ms);

    auto trigger = std::make_shared<dai::ThermalConfig>();
    trigger->ffcParams.triggerFFC = true;
    auto later = std::make_shared<dai::ThermalConfig>();
    later->ffcParams.triggerFFC = false;
    later->imageParams.colorPalette = dai::ThermalConfig::ThermalColorPalette::IRON;
    configQueue->send(trigger);
    configQueue->send(later);
    CHECK(largestGap(60) >= 300ms);
}
