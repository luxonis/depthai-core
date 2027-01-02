#include <algorithm>
#include <catch2/catch_all.hpp>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraFeatures.hpp"
#include "depthai/common/CameraSensorType.hpp"
#include "depthai/common/EepromData.hpp"
#include "depthai/common/StereoPair.hpp"
#include "depthai/depthai.hpp"
#include "depthai/utility/CompilerWarnings.hpp"

namespace {

constexpr std::array<std::array<float, 3>, 3> kIdentityRotation = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};

std::vector<std::vector<float>> makeIdentityRotation() {
    return {{kIdentityRotation[0][0], kIdentityRotation[0][1], kIdentityRotation[0][2]},
            {kIdentityRotation[1][0], kIdentityRotation[1][1], kIdentityRotation[1][2]},
            {kIdentityRotation[2][0], kIdentityRotation[2][1], kIdentityRotation[2][2]}};
}

std::vector<std::vector<float>> makeIntrinsics() {
    return {{1000.0f, 0.0f, 640.0f}, {0.0f, 1000.0f, 400.0f}, {0.0f, 0.0f, 1.0f}};
}

struct StereoPairTestContext {
    std::shared_ptr<dai::Device> device = std::make_shared<dai::Device>();
    dai::CalibrationHandler originalCalibration = device->getCalibration();
    std::vector<dai::CameraFeatures> originalFeatures = device->getConnectedCameraFeatures();
    std::vector<dai::StereoPair> originalPairs = device->getStereoPairs();

    ~StereoPairTestContext() {
        try {
            device->setCalibration(originalCalibration);
            device->overrideCameraFeatures(originalFeatures);
        } catch(...) {
        }
    }

    void requireStereoPair() const {
        if(originalPairs.empty()) {
            SKIP("Device does not expose any stereo pairs");
        }
    }

    dai::StereoPair pairUnderTest() const {
        requireStereoPair();
        return originalPairs.front();
    }

    std::pair<dai::CameraBoardSocket, dai::CameraBoardSocket> featureOrderForPair() const {
        const auto pair = pairUnderTest();

        std::vector<dai::CameraBoardSocket> ordered;
        for(const auto& feature : originalFeatures) {
            if(feature.socket == pair.left || feature.socket == pair.right) {
                ordered.push_back(feature.socket);
            }
        }

        REQUIRE(ordered.size() == 2);
        return {ordered[0], ordered[1]};
    }

    void applyCalibration(const dai::CalibrationHandler& calibration) const {
        device->setCalibration(calibration);
    }

    dai::CalibrationHandler calibrationWithPairExtrinsics(const std::vector<float>& translation) const {
        auto calibration = originalCalibration;
        const auto [socket1, socket2] = featureOrderForPair();
        const auto intrinsics = makeIntrinsics();
        const std::vector<float> zeroTranslation = {0.0f, 0.0f, 0.0f};

        calibration.setCameraIntrinsics(socket1, intrinsics, 1280, 800);
        calibration.setCameraIntrinsics(socket2, intrinsics, 1280, 800);
        // Keep these translation-sign tests independent of the orientation of the live pair selected by the fixture.
        // An identity destination root represents the legacy forward-facing/single-pair case deterministically.
        calibration.setCameraExtrinsics(socket2, dai::CameraBoardSocket::AUTO, makeIdentityRotation(), zeroTranslation, zeroTranslation);
        calibration.setCameraExtrinsics(socket1, socket2, makeIdentityRotation(), translation, translation);
        return calibration;
    }

    bool pairPresent(const std::vector<dai::StereoPair>& pairs) const {
        const auto pair = pairUnderTest();
        return std::any_of(pairs.begin(), pairs.end(), [&](const dai::StereoPair& candidate) {
            return (candidate.left == pair.left && candidate.right == pair.right) || (candidate.left == pair.right && candidate.right == pair.left);
        });
    }
};

}  // namespace

TEST_CASE("Test device and pipeline setCalibration before pipeline build") {
    const bool setOnPipeline = GENERATE(false, true);
    CAPTURE(setOnPipeline);
    dai::Pipeline p;
    auto camQ = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A)->requestOutput({640, 480})->createOutputQueue();
    dai::CalibrationHandler calibHandler = p.getDefaultDevice()->getCalibration();
    calibHandler.validateCalibrationHandler();

    {
        constexpr auto socket = dai::CameraBoardSocket::CAM_B;
        std::vector<float> distortionCoefficients(14);
        std::iota(distortionCoefficients.begin(), distortionCoefficients.end(), 0.0f);
        dai::CalibrationHandler newCalibration;
        newCalibration.setCameraIntrinsics(socket, makeIntrinsics(), 1280, 800);
        newCalibration.setDistortionCoefficients(socket, distortionCoefficients);
        p.getDefaultDevice()->setCalibration(newCalibration);

        const auto readBack = p.getDefaultDevice()->getCalibration();
        REQUIRE(readBack.getCameraIntrinsics(socket) == makeIntrinsics());
        REQUIRE(readBack.getDistortionCoefficients(socket) == distortionCoefficients);
    }

    calibHandler.setDeviceName("test_device_name");
    if(setOnPipeline) {
        p.setCalibrationData(calibHandler);
    } else {
        p.getDefaultDevice()->setCalibration(calibHandler);

        auto calibPreBuild = p.getDefaultDevice()->getCalibration();
        REQUIRE(calibPreBuild.getEepromData().deviceName == "test_device_name");

        p.build();

        auto calibPostBuild = p.getDefaultDevice()->getCalibration();
        REQUIRE(calibPostBuild.getEepromData().deviceName == "test_device_name");
    }

    p.start();

    auto calibPostStart = p.getDefaultDevice()->getCalibration();
    REQUIRE(calibPostStart.getEepromData().deviceName == "test_device_name");

    p.stop();
}

TEST_CASE("getStereoPairs filters out pairs when one camera is not stereo capable") {
    StereoPairTestContext ctx;
    ctx.requireStereoPair();

    auto features = ctx.originalFeatures;
    const auto pair = ctx.pairUnderTest();
    for(auto& feature : features) {
        if(feature.socket == pair.left || feature.socket == pair.right) {
            feature.sensorName = "OV9282";
            feature.width = 1280;
            feature.height = 800;
            feature.supportedTypes = {feature.socket == pair.left ? dai::CameraSensorType::THERMAL : dai::CameraSensorType::MONO};
        }
    }
    ctx.device->overrideCameraFeatures(features);
    ctx.applyCalibration(ctx.calibrationWithPairExtrinsics({5.0f, 1.0f, 0.0f}));

    REQUIRE_FALSE(ctx.pairPresent(ctx.device->getStereoPairs()));
}
