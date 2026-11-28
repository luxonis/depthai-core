// The RVC4 firmware's B-spline calibration store (device/rvc4/src/BsplineCalibrationStore.hpp), on a temporary
// directory instead of /persist/calibration.
#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>

#include "BsplineCalibrationStore.hpp"

namespace {
dai::BsplineLenses lenses() {
    dai::BsplineCameraCalibration lens;
    lens.width = 1280;
    lens.height = 800;
    lens.nx = lens.ny = 4;
    lens.fovXDegrees = 80;
    lens.intrinsics = {400, 400, 0, 0};
    lens.controlPoints = std::vector<double>(32, 0.0);
    lens.controlPoints[5] = 0.01;
    return {{dai::CameraBoardSocket::CAM_B, lens}, {dai::CameraBoardSocket::CAM_C, lens}};
}
}  // namespace

TEST_CASE("B-spline calibration store keeps the model bound to its EEPROM data and device") {
    const auto directory = std::filesystem::temp_directory_path() / "depthai_bspline_store_test" / "calibration";
    std::filesystem::remove_all(directory.parent_path());
    const auto file = directory / "bspline-user.cbor";
    const std::vector<uint8_t> eeprom(512, 7), otherEeprom(512, 8);

    REQUIRE(dai::loadBsplineCalibration(file, eeprom, "device").empty());
    dai::storeBsplineCalibration(file, eeprom, lenses(), "device");
    const auto loaded = dai::loadBsplineCalibration(file, eeprom, "device");
    REQUIRE(loaded.size() == 2);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_C).controlPoints == lenses().at(dai::CameraBoardSocket::CAM_C).controlPoints);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_B).intrinsics == lenses().at(dai::CameraBoardSocket::CAM_B).intrinsics);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_B).width == 1280);
    CHECK(dai::loadBsplineCalibration(directory / "bspline-factory.cbor", eeprom, "device").empty());

    CHECK_THROWS(dai::loadBsplineCalibration(file, otherEeprom, "device"));  // the EEPROM changed after the model was stored
    CHECK_THROWS(dai::loadBsplineCalibration(file, eeprom, "other-device"));

    SECTION("A corrupted file is rejected") {
        std::fstream stream(file, std::ios::in | std::ios::out | std::ios::binary);
        const auto offset = static_cast<std::streamoff>(std::filesystem::file_size(file) - 40);
        stream.seekg(offset);
        const char byte = static_cast<char>(stream.get());
        stream.seekp(offset);
        stream.put(static_cast<char>(byte ^ 0x55));
        stream.close();
        CHECK_THROWS(dai::loadBsplineCalibration(file, eeprom, "device"));
    }
    SECTION("Removing the model deletes the file, also twice") {
        dai::storeBsplineCalibration(file, eeprom, {}, "device");
        dai::storeBsplineCalibration(file, eeprom, {}, "device");
        CHECK_FALSE(std::filesystem::exists(file));
        CHECK(dai::loadBsplineCalibration(file, eeprom, "device").empty());
    }
    std::filesystem::remove_all(directory.parent_path());
}
