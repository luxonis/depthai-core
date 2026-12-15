// The RVC4 firmware's distortion refinement store (device/rvc4/src/DistortionRefinementStore.hpp), on a temporary
// directory instead of /persist/calibration.
#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>

#include "DistortionRefinementStore.hpp"

namespace {
dai::DistortionRefinements refinements() {
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4;
    refinement.gridBounds = {-0.8, -0.5, 0.8, 0.5};
    refinement.controlPoints = std::vector<double>(32, 0.0);
    refinement.controlPoints[5] = 0.01;
    return {{dai::CameraBoardSocket::CAM_B, refinement}, {dai::CameraBoardSocket::CAM_C, refinement}};
}
}  // namespace

TEST_CASE("Distortion refinement store keeps the refinements bound to their EEPROM data and device") {
    const auto directory = std::filesystem::temp_directory_path() / ("depthai_refinement_store_test_" + std::to_string(std::random_device{}())) / "calibration";
    std::filesystem::remove_all(directory.parent_path());
    const auto file = directory / "distortion-refinement-user.cbor";
    const std::vector<uint8_t> eeprom(512, 7), otherEeprom(512, 8);

    REQUIRE(dai::loadDistortionRefinements(file, eeprom, "device").empty());
    dai::storeDistortionRefinements(file, eeprom, refinements(), "device");
    const auto loaded = dai::loadDistortionRefinements(file, eeprom, "device");
    REQUIRE(loaded.size() == 2);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_C).controlPoints == refinements().at(dai::CameraBoardSocket::CAM_C).controlPoints);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_B).gridBounds == refinements().at(dai::CameraBoardSocket::CAM_B).gridBounds);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_B).nx == 4);
    CHECK(dai::loadDistortionRefinements(directory / "distortion-refinement-factory.cbor", eeprom, "device").empty());

    CHECK_THROWS(dai::loadDistortionRefinements(file, otherEeprom, "device"));  // the EEPROM changed after the refinements were stored
    CHECK_THROWS(dai::loadDistortionRefinements(file, eeprom, "other-device"));

    SECTION("A corrupted file is rejected") {
        std::fstream stream(file, std::ios::in | std::ios::out | std::ios::binary);
        const auto offset = static_cast<std::streamoff>(std::filesystem::file_size(file) - 40);
        stream.seekg(offset);
        const char byte = static_cast<char>(stream.get());
        stream.seekp(offset);
        stream.put(static_cast<char>(byte ^ 0x55));
        stream.close();
        CHECK_THROWS(dai::loadDistortionRefinements(file, eeprom, "device"));
    }
    SECTION("The largest valid refinements fit") {
        dai::DistortionRefinement largest = refinements().at(dai::CameraBoardSocket::CAM_B);
        largest.nx = largest.ny = 128;
        largest.controlPoints.assign(2 * 128 * 128, 0.01);
        dai::storeDistortionRefinements(file, eeprom, {{dai::CameraBoardSocket::CAM_B, largest}, {dai::CameraBoardSocket::CAM_C, largest}}, "device");
        CHECK(dai::loadDistortionRefinements(file, eeprom, "device").at(dai::CameraBoardSocket::CAM_C).controlPoints == largest.controlPoints);
    }
    SECTION("Removing the refinements deletes the file, also twice") {
        dai::storeDistortionRefinements(file, eeprom, {}, "device");
        dai::storeDistortionRefinements(file, eeprom, {}, "device");
        CHECK_FALSE(std::filesystem::exists(file));
        CHECK(dai::loadDistortionRefinements(file, eeprom, "device").empty());
    }
    std::filesystem::remove_all(directory.parent_path());
}
