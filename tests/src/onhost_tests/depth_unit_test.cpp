#define CATCH_CONFIG_MAIN
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <depthai/common/DepthUnit.hpp>
#include <limits>

#include "utility/DepthConversion.hpp"

namespace {

constexpr float kPi = 3.14159265358979323846f;

float toUnit(float meters, dai::DepthUnit unit) {
    return meters * dai::getLengthUnitMultiplier(unit);
}

float toMeters(float value, dai::DepthUnit unit) {
    return value / dai::getLengthUnitMultiplier(unit);
}

float toAngleUnit(float radians, dai::AngleUnit unit) {
    return radians * dai::getAngleUnitToRadianMultiplier(unit);
}

float toRadians(float value, dai::AngleUnit unit) {
    return value / dai::getAngleUnitToRadianMultiplier(unit);
}

}  // namespace

TEST_CASE("DepthUnit multipliers", "[DepthUnit]") {
    REQUIRE(dai::getLengthUnitMultiplier(dai::DepthUnit::METER) == Catch::Approx(1.0f));
    REQUIRE(dai::getLengthUnitMultiplier(dai::DepthUnit::CENTIMETER) == Catch::Approx(100.0f));
    REQUIRE(dai::getLengthUnitMultiplier(dai::DepthUnit::MILLIMETER) == Catch::Approx(1000.0f));
    REQUIRE(dai::getLengthUnitMultiplier(dai::DepthUnit::INCH) == Catch::Approx(39.3701f));
    REQUIRE(dai::getLengthUnitMultiplier(dai::DepthUnit::FOOT) == Catch::Approx(3.28084f));
    REQUIRE(dai::getLengthUnitMultiplier(dai::DepthUnit::CUSTOM) == Catch::Approx(1.0f));
}

TEST_CASE("DepthUnit conversions", "[DepthUnit]") {
    constexpr float depthMeters = 2.5f;

    REQUIRE(toUnit(depthMeters, dai::DepthUnit::CENTIMETER) == Catch::Approx(250.0f));
    REQUIRE(toUnit(depthMeters, dai::DepthUnit::MILLIMETER) == Catch::Approx(2500.0f));
    REQUIRE(toUnit(depthMeters, dai::DepthUnit::FOOT) == Catch::Approx(8.2021f));

    constexpr float depthMm = 750.0f;
    REQUIRE(toMeters(depthMm, dai::DepthUnit::MILLIMETER) == Catch::Approx(0.75f));
}

TEST_CASE("AngleUnit multipliers", "[AngleUnit]") {
    REQUIRE(dai::getAngleUnitToRadianMultiplier(dai::AngleUnit::RADIAN) == Catch::Approx(1.0f));
    REQUIRE(dai::getAngleUnitToRadianMultiplier(dai::AngleUnit::DEGREE) == Catch::Approx(180.0f / kPi));
}

TEST_CASE("AngleUnit conversions", "[AngleUnit]") {
    constexpr float radians = kPi / 2.0f;

    REQUIRE(toAngleUnit(radians, dai::AngleUnit::DEGREE) == Catch::Approx(90.0f));
    REQUIRE(toRadians(180.0f, dai::AngleUnit::DEGREE) == Catch::Approx(kPi));
}

TEST_CASE("Disparity to RAW16 depth keeps in-range values", "[DepthUnit][DisparityToDepth]") {
    REQUIRE(dai::utility::disparityToDepthU16(75000.0f, 3.0f) == 25000);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, 3.0f) == 333);
    REQUIRE(dai::utility::disparityToDepthU16(65535.0f, 1.0f) == 65535);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, 2000.0f) == 0);

    constexpr float multiplier = 7.5e6f;
    for(float disparity = 0.25f; disparity < 300.0f; disparity += 0.0625f) {
        const float depth = multiplier / disparity;
        if(depth > 65535.0f) continue;
        REQUIRE(dai::utility::disparityToDepthU16(multiplier, disparity) == static_cast<std::uint16_t>(depth));
    }
}

TEST_CASE("Disparity to RAW16 depth invalidates values that do not fit", "[DepthUnit][DisparityToDepth]") {
    constexpr float multiplier = 7.5e6f;
    const float disparity = multiplier / 74472.5f;
    REQUIRE(multiplier / disparity > 65535.0f);
    REQUIRE(dai::utility::disparityToDepthU16(multiplier, disparity) == 0);

    REQUIRE(dai::utility::disparityToDepthU16(65535.5f, 1.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(65536.0f, 1.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(1.0e9f, 1.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, std::numeric_limits<float>::denorm_min()) == 0);
}

TEST_CASE("Disparity to RAW16 depth invalidates zero, negative and non-finite values", "[DepthUnit][DisparityToDepth]") {
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    constexpr float inf = std::numeric_limits<float>::infinity();

    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, 0.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, -0.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, -4.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(-1000.0f, 4.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, nan) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(nan, 4.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(inf, 4.0f) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(1000.0f, inf) == 0);
    REQUIRE(dai::utility::disparityToDepthU16(0.0f, 4.0f) == 0);
}
