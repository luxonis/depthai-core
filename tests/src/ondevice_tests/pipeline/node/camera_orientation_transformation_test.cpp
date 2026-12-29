#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

namespace {
// Calibrated color/mono sockets of the first device, and that device's info to reopen it
std::pair<dai::DeviceInfo, std::vector<dai::CameraBoardSocket>> findCalibratedCameras() {
    dai::Device device;
    auto deviceInfo = device.getDeviceInfo();
    deviceInfo.state = X_LINK_ANY_STATE;
    std::vector<dai::CameraBoardSocket> sockets;
    const auto eeprom = device.readCalibration().getEepromData();
    for(const auto& camera : device.getConnectedCameraFeatures()) {
        const bool isIsp = std::any_of(camera.supportedTypes.begin(), camera.supportedTypes.end(), [](auto type) {
            return type == dai::CameraSensorType::COLOR || type == dai::CameraSensorType::MONO;
        });
        if(isIsp && eeprom.cameraData.count(camera.socket)) sockets.push_back(camera.socket);
    }
    return {deviceInfo, sockets};
}

std::map<std::pair<dai::CameraBoardSocket, bool>, dai::ImgTransformation> capture(const dai::DeviceInfo& deviceInfo,
                                                                                  const std::vector<dai::CameraBoardSocket>& sockets,
                                                                                  dai::CameraImageOrientation orientation,
                                                                                  const dai::Device::Config& config = {},
                                                                                  std::optional<float> undistortAlpha = std::nullopt) {
    const auto start = std::chrono::steady_clock::now();
    auto rebooted = [&] {
        const auto devices = dai::XLinkConnection::getAllConnectedDevices(X_LINK_ANY_STATE, true, std::chrono::milliseconds(50));
        return std::any_of(devices.begin(), devices.end(), [&](const auto& info) {
            return info.deviceId == deviceInfo.deviceId && (info.state == X_LINK_UNBOOTED || info.state == X_LINK_BOOTLOADER || info.state == X_LINK_GATE);
        });
    };
    while(!rebooted() && std::chrono::steady_clock::now() - start < std::chrono::seconds(30)) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    dai::Pipeline pipeline(std::make_shared<dai::Device>(config, deviceInfo));
    std::map<std::pair<dai::CameraBoardSocket, bool>, std::shared_ptr<dai::MessageQueue>> queues;  // Key: socket, ISP output
    for(const auto socket : sockets) {
        auto camera = pipeline.create<dai::node::Camera>()->build(socket);
        camera->setImageOrientation(orientation);
        queues[{socket, false}] =
            camera
                ->requestOutput(
                    {640, 400}, std::nullopt, dai::ImgResizeMode::CROP, std::nullopt, undistortAlpha ? std::optional<bool>(true) : std::nullopt, undistortAlpha)
                ->createOutputQueue();
        queues[{socket, true}] = camera->requestIspOutput()->createOutputQueue();
    }
    pipeline.start();
    std::map<std::pair<dai::CameraBoardSocket, bool>, dai::ImgTransformation> captures;
    for(const auto& [key, queue] : queues) {
        const auto frame = queue->get<dai::ImgFrame>();
        REQUIRE(frame != nullptr);
        captures[key] = frame->getTransformation();
    }
    pipeline.stop();
    return captures;
}

void checkIntrinsics(const dai::ImgTransformation& actual, const dai::ImgTransformation& expected, double tolerance = 1e-2) {
    CHECK(actual.getSize() == expected.getSize());
    const auto actualK = actual.getIntrinsicMatrix();
    const auto expectedK = expected.getIntrinsicMatrix();
    for(int row = 0; row < 3; ++row) {
        for(int col = 0; col < 3; ++col) {
            CAPTURE(row, col);
            CHECK_THAT(actualK[row][col], Catch::Matchers::WithinAbs(expectedK[row][col], tolerance));
        }
    }
}
}  // namespace

TEST_CASE("Camera intrinsics follow setImageOrientation", "[camera][orientation]") {
    const auto [deviceInfo, sockets] = findCalibratedCameras();
    if(sockets.empty()) SKIP("No calibrated camera");

    const auto undistortAlpha = GENERATE(std::optional<float>{}, std::optional<float>{0.5f});
    CAPTURE(undistortAlpha.has_value());
    const auto normal = capture(deviceInfo, sockets, dai::CameraImageOrientation::NORMAL, {}, undistortAlpha);
    for(const auto orientation :
        {dai::CameraImageOrientation::HORIZONTAL_MIRROR, dai::CameraImageOrientation::VERTICAL_FLIP, dai::CameraImageOrientation::ROTATE_180_DEG}) {
        const int flips = static_cast<int>(orientation);
        for(const auto& [key, oriented] : capture(deviceInfo, sockets, orientation, {}, undistortAlpha)) {
            CAPTURE(flips, static_cast<int>(key.first), key.second);
            auto expected = normal.at(key);
            if(flips & 1) expected.addFlipHorizontal();
            if(flips & 2) expected.addFlipVertical();
            // addFlip* maps x to W - x, the reversed readout to W - 1 - x: one pixel of the ISP frame, before the output's resize
            // Alpha scaling fits the view after that resize, so its principal point is only known to one pixel
            const bool alphaScaled = undistortAlpha && !key.second;
            const float pixel = alphaScaled ? 1 : normal.at(key).getIntrinsicMatrix()[0][0] / normal.at({key.first, true}).getIntrinsicMatrix()[0][0];
            expected.addTransformation({{{1, 0, flips & 1 ? -pixel : 0}, {0, 1, flips & 2 ? -pixel : 0}, {0, 0, 1}}});
            checkIntrinsics(oriented, expected, alphaScaled ? 1 : 1e-2);
        }
    }
}

// The calibration does not know a BoardConfig orientation, so the intrinsics depend on the sensor readout alone.
TEST_CASE("Camera intrinsics follow a BoardConfig orientation", "[camera][orientation]") {
    using Orientation = dai::CameraImageOrientation;
    const auto [deviceInfo, sockets] = findCalibratedCameras();
    if(sockets.empty()) SKIP("No calibrated camera");

    dai::Device::Config config;
    for(const auto socket : sockets) config.board.camera[socket].orientation = Orientation::ROTATE_180_DEG;
    const auto [requested, readout] =
        GENERATE(table<Orientation, Orientation>({{Orientation::AUTO, Orientation::ROTATE_180_DEG}, {Orientation::NORMAL, Orientation::NORMAL}}));
    const auto expected = capture(deviceInfo, sockets, readout);
    for(const auto& [key, transformation] : capture(deviceInfo, sockets, requested, config)) {
        CAPTURE(static_cast<int>(requested), static_cast<int>(key.first), key.second);
        checkIntrinsics(transformation, expected.at(key));
    }
}
