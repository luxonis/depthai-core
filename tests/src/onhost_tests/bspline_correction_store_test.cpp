// The RVC4 firmware's B-spline calibration store (device/rvc4/src/BsplineCorrectionStore.hpp), on a temporary
// directory instead of /persist/calibration.
#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>

#include "BsplineCorrectionStore.hpp"

namespace {
dai::BsplineCorrections corrections() {
    dai::BsplineCorrection correction;
    correction.nx = correction.ny = 4;
    correction.gridBounds = {-0.8, -0.5, 0.8, 0.5};
    correction.controlPoints = std::vector<double>(32, 0.0);
    correction.controlPoints[5] = 0.01;
    return {{dai::CameraBoardSocket::CAM_B, correction}, {dai::CameraBoardSocket::CAM_C, correction}};
}
}  // namespace

TEST_CASE("B-spline correction store keeps the corrections bound to their EEPROM data and device") {
    const auto directory = std::filesystem::temp_directory_path() / ("depthai_bspline_store_test_" + std::to_string(std::random_device{}())) / "calibration";
    std::filesystem::remove_all(directory.parent_path());
    const auto file = directory / "bspline-user.cbor";
    const std::vector<uint8_t> eeprom(512, 7), otherEeprom(512, 8);

    REQUIRE(dai::loadBsplineCorrections(file, eeprom, "device").empty());
    dai::storeBsplineCorrections(file, eeprom, corrections(), "device");
    const auto loaded = dai::loadBsplineCorrections(file, eeprom, "device");
    REQUIRE(loaded.size() == 2);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_C).controlPoints == corrections().at(dai::CameraBoardSocket::CAM_C).controlPoints);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_B).gridBounds == corrections().at(dai::CameraBoardSocket::CAM_B).gridBounds);
    CHECK(loaded.at(dai::CameraBoardSocket::CAM_B).nx == 4);
    CHECK(dai::loadBsplineCorrections(directory / "bspline-factory.cbor", eeprom, "device").empty());

    CHECK_THROWS(dai::loadBsplineCorrections(file, otherEeprom, "device"));  // the EEPROM changed after the corrections were stored
    CHECK_THROWS(dai::loadBsplineCorrections(file, eeprom, "other-device"));

    SECTION("A corrupted file is rejected") {
        std::fstream stream(file, std::ios::in | std::ios::out | std::ios::binary);
        const auto offset = static_cast<std::streamoff>(std::filesystem::file_size(file) - 40);
        stream.seekg(offset);
        const char byte = static_cast<char>(stream.get());
        stream.seekp(offset);
        stream.put(static_cast<char>(byte ^ 0x55));
        stream.close();
        CHECK_THROWS(dai::loadBsplineCorrections(file, eeprom, "device"));
    }
    SECTION("The largest valid corrections fit") {
        dai::BsplineCorrection largest = corrections().at(dai::CameraBoardSocket::CAM_B);
        largest.nx = largest.ny = 128;
        largest.controlPoints.assign(2 * 128 * 128, 0.01);
        dai::storeBsplineCorrections(file, eeprom, {{dai::CameraBoardSocket::CAM_B, largest}, {dai::CameraBoardSocket::CAM_C, largest}}, "device");
        CHECK(dai::loadBsplineCorrections(file, eeprom, "device").at(dai::CameraBoardSocket::CAM_C).controlPoints == largest.controlPoints);
    }
    SECTION("Removing the corrections deletes the file, also twice") {
        dai::storeBsplineCorrections(file, eeprom, {}, "device");
        dai::storeBsplineCorrections(file, eeprom, {}, "device");
        CHECK_FALSE(std::filesystem::exists(file));
        CHECK(dai::loadBsplineCorrections(file, eeprom, "device").empty());
    }
    std::filesystem::remove_all(directory.parent_path());
}
