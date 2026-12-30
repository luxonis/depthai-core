#include <catch2/catch_all.hpp>
#include <cmath>
#include <depthai/depthai.hpp>
#include <memory>

#include "../../../src/pipeline/node/DynamicCalibrationTransforms.hpp"

namespace {
using Socket = dai::CameraBoardSocket;
using Transform = std::vector<std::vector<float>>;
const std::vector<dai::StereoPair> stereoPairs = {{Socket::CAM_B, Socket::CAM_C}};

Transform pose(float angle, float x, float y, float z) {
    const auto c = std::cos(angle);
    const auto s = std::sin(angle);
    const auto cy = std::cos(angle * 0.5f);
    const auto sy = std::sin(angle * 0.5f);
    return {{c * cy, -s, c * sy, x}, {s * cy, c, s * sy, y}, {-sy, 0, cy, z}, {0, 0, 0, 1}};
}

Transform inverse(Transform transform) {
    dai::matrix::invertSe3Matrix4x4InPlace(transform);
    return transform;
}

void requireTransform(const Transform& actual, const Transform& expected, float translationTolerance = 1e-5f) {
    REQUIRE(actual.size() == expected.size());
    for(size_t row = 0; row < expected.size(); ++row) {
        REQUIRE(actual[row].size() == expected[row].size());
        for(size_t col = 0; col < expected[row].size(); ++col) {
            REQUIRE(actual[row][col] == Catch::Approx(expected[row][col]).margin(col == 3 && row < 3 ? translationTolerance : 1e-5f));
        }
    }
}

dai::CalibrationHandler factoryRig(Socket housingOrigin) {
    dai::EepromData eeprom;
    eeprom.housingExtrinsics.toCameraSocket = housingOrigin;
    eeprom.housingExtrinsics.rotationMatrix = dai::matrix::extractRotationMatrix(pose(0.1f, 0, 0, 0));
    eeprom.housingExtrinsics.translation = {1, 2, 3};
    dai::CalibrationHandler handler(eeprom);
    const Transform intrinsics = {{800, 0, 320}, {0, 800, 240}, {0, 0, 1}};
    for(auto socket : {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C, Socket::CAM_D}) {
        handler.setCameraIntrinsics(socket, intrinsics, 640, 480);
    }
    handler.setCameraExtrinsics(Socket::CAM_A, Socket::CAM_B, dai::matrix::extractRotationMatrix(pose(0.2f, 0, 0, 0)), {3, 1, 2}, {4, 0, 0});
    handler.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, dai::matrix::extractRotationMatrix(pose(-0.1f, 0, 0, 0)), {7, 0, 1});
    handler.setCameraExtrinsics(Socket::CAM_C, Socket::CAM_D, dai::matrix::extractRotationMatrix(pose(0.3f, 0, 0, 0)), {2, -1, 3});
    return handler;
}
}  // namespace

TEST_CASE("DynamicCalibration factory link requirements", "[DynamicCalibrationTransforms]") {
    const auto current = factoryRig(Socket::CAM_A);
    const std::vector<Socket> sockets = {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C, Socket::CAM_D};
    std::map<Socket, Transform> poses;
    for(size_t i = 0; i < sockets.size(); ++i) poses[sockets[i]] = pose(0.1f * i, 0.02f * i, 0, 0);
    SECTION("Fully observed rig needs no factory calibration") {
        const auto result = dai::node::detail::assembleDynamicCalibration(current, {}, sockets, poses, true, {}, dai::Platform::RVC2);
        for(const auto& entry : poses) {
            requireTransform(result.getHousingCalibration(entry.first, dai::HousingCoordinateSystem::AUTO, false, dai::LengthUnit::METER),
                             inverse(entry.second));
        }
    }
    SECTION("Unobserved cameras require a stereo pair") {
        poses.erase(Socket::CAM_A);
        REQUIRE_THROWS_WITH(dai::node::detail::assembleDynamicCalibration(current, current, sockets, poses, true, {}, dai::Platform::RVC2),
                            "DynamicCalibration requires a stereo pair to anchor unobserved cameras to factory extrinsics.");
    }
    SECTION("Missing factory links fail explicitly") {
        poses.erase(Socket::CAM_A);
        REQUIRE_THROWS(dai::node::detail::assembleDynamicCalibration(current, {}, sockets, poses, true, stereoPairs, dai::Platform::RVC2));
    }
    SECTION("No housing preserves relative poses") {
        poses.erase(Socket::CAM_A);
        const auto result = dai::node::detail::assembleDynamicCalibration(current, current, sockets, poses, false, stereoPairs, dai::Platform::RVC2);
        requireTransform(result.getCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, false, dai::LengthUnit::METER),
                         dai::matrix::matMul(poses.at(Socket::CAM_C), inverse(poses.at(Socket::CAM_B))));
    }
    SECTION("Unobserved cameras require a stereo pair whose reference camera is calibrated") {
        poses.erase(Socket::CAM_B);
        REQUIRE_THROWS_WITH(dai::node::detail::assembleDynamicCalibration(current, current, sockets, poses, true, stereoPairs, dai::Platform::RVC2),
                            "DynamicCalibration requires a stereo pair whose default depth reference camera is a calibration input to anchor unobserved "
                            "cameras to factory extrinsics.");
    }
    SECTION("Anchor falls back to a later stereo pair whose reference camera is calibrated") {
        // The device's first pair (B, C) references CAM_B, which is not a calibration input; (A, D) references CAM_A, which is.
        poses.erase(Socket::CAM_B);
        const std::vector<dai::StereoPair> devicePairs = {{Socket::CAM_B, Socket::CAM_C}, {Socket::CAM_A, Socket::CAM_D}};
        const auto result = dai::node::detail::assembleDynamicCalibration(current, current, sockets, poses, true, devicePairs, dai::Platform::RVC2);
        // CAM_B follows the CAM_A anchor through its factory transform, while the calibrated links keep the DCL poses.
        requireTransform(result.getCameraExtrinsics(Socket::CAM_A, Socket::CAM_B, false, dai::LengthUnit::METER),
                         current.getCameraExtrinsics(Socket::CAM_A, Socket::CAM_B, false, dai::LengthUnit::METER));
        requireTransform(result.getCameraExtrinsics(Socket::CAM_C, Socket::CAM_D, false, dai::LengthUnit::METER),
                         dai::matrix::matMul(poses.at(Socket::CAM_D), inverse(poses.at(Socket::CAM_C))));
    }
}

TEST_CASE("Stereo depth preserves requested alignment on the wire", "[DynamicCalibrationTransforms]") {
    using Align = dai::StereoDepthConfig::AlgorithmControl::DepthAlign;
    const auto alignment = GENERATE(Align::AUTO, Align::LEFT, Align::RIGHT, Align::RECTIFIED_LEFT, Align::RECTIFIED_RIGHT, Align::CENTER);
    dai::StereoDepthConfig config;
    config.algorithmControl.depthAlign = alignment;
    std::vector<std::uint8_t> metadata;
    dai::DatatypeEnum datatype;
    config.serialize(metadata, datatype);
    dai::StereoDepthConfig decoded;
    dai::utility::deserialize(metadata, decoded);
    REQUIRE(decoded.algorithmControl.depthAlign == alignment);
    REQUIRE(config.algorithmControl.depthAlign == alignment);
    REQUIRE(datatype == dai::DatatypeEnum::StereoDepthConfig);
    struct StereoDepthAccess : dai::node::StereoDepth {
        StereoDepthAccess() : dai::node::StereoDepth(std::make_unique<dai::StereoDepthProperties>()) {}
        using dai::node::StereoDepth::getProperties;
    };
    StereoDepthAccess stereo;
    stereo.initialConfig->algorithmControl.depthAlign = alignment;
    REQUIRE(stereo.getProperties().initialConfig.algorithmControl.depthAlign == alignment);
    REQUIRE(stereo.initialConfig->algorithmControl.depthAlign == alignment);
}

TEST_CASE("Stereo AUTO reference follows platform and measured CAM_A proximity", "[DynamicCalibrationTransforms]") {
    // Left is 10 cm from CAM_A. These right distances cover both sides of
    // the strict 80% boundary, including equal camera distances.
    const auto rightDistance = GENERATE(7.0f, 8.0f, 9.0f, 10.0f, 12.0f);
    auto calibration = factoryRig(Socket::CAM_A);
    const auto identity = dai::matrix::extractRotationMatrix(pose(0, 0, 0, 0));
    calibration.updateCameraExtrinsics(Socket::CAM_A, Socket::CAM_B, identity, {10, 0, 0});
    calibration.updateCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, identity, {rightDistance - 10, 0, 0});
    const auto expected = rightDistance == 7.0f ? Socket::CAM_C : Socket::CAM_B;
    REQUIRE(dai::node::detail::stereoDepthReferenceCamera(stereoPairs.front(), calibration, dai::Platform::RVC4) == expected);
    REQUIRE(dai::node::detail::stereoDepthReferenceCamera(stereoPairs.front(), calibration, dai::Platform::RVC2) == Socket::CAM_B);

    using Align = dai::StereoDepthConfig::AlgorithmControl::DepthAlign;
    for(auto alignment : {Align::LEFT, Align::RECTIFIED_LEFT}) {
        REQUIRE(dai::node::detail::stereoDepthReferenceCamera(stereoPairs.front(), calibration, dai::Platform::RVC4, alignment) == Socket::CAM_B);
    }
    for(auto alignment : {Align::RIGHT, Align::RECTIFIED_RIGHT}) {
        REQUIRE(dai::node::detail::stereoDepthReferenceCamera(stereoPairs.front(), calibration, dai::Platform::RVC4, alignment) == Socket::CAM_C);
    }
    REQUIRE_THROWS(dai::node::detail::stereoDepthReferenceCamera(stereoPairs.front(), calibration, dai::Platform::RVC4, Align::CENTER));
    REQUIRE(dai::node::detail::stereoDepthReferenceCamera(stereoPairs.front(), {}, dai::Platform::RVC4) == Socket::CAM_B);

    // Selection uses active calibration, while passive-camera links use factory data.
    const auto factory = factoryRig(Socket::CAM_A);
    const std::vector<Socket> sockets = {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C, Socket::CAM_D};
    const std::map<Socket, Transform> poses = {{Socket::CAM_B, pose(0.4f, 0.02f, 0.03f, -0.01f)}, {Socket::CAM_C, pose(-0.3f, 0.09f, -0.02f, 0.04f)}};
    const auto result = dai::node::detail::assembleDynamicCalibration(calibration, factory, sockets, poses, true, stereoPairs, dai::Platform::RVC4);
    for(auto socket : {Socket::CAM_A, Socket::CAM_D}) {
        requireTransform(result.getCameraExtrinsics(expected, socket), factory.getCameraExtrinsics(expected, socket));
    }
    for(const auto& entry : poses) {
        requireTransform(result.getHousingCalibration(entry.first, dai::HousingCoordinateSystem::AUTO, false, dai::LengthUnit::METER), inverse(entry.second));
    }
}
