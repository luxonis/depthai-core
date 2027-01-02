#include <catch2/catch_all.hpp>
#include <depthai/common/DepthUnit.hpp>
#include <utility>

namespace {
Catch::Matchers::WithinRelMatcher sameWithinSixDigits(double expected) {
    return Catch::Matchers::WithinRel(expected, 1e-6);
}
}  // namespace

TEST_CASE("length and angle multipliers follow the SI definition of the unit") {
    using dai::LengthUnit;
    const std::pair<LengthUnit, double> metres[] = {
        {LengthUnit::METER, 1}, {LengthUnit::CENTIMETER, 0.01}, {LengthUnit::MILLIMETER, 0.001}, {LengthUnit::INCH, 0.0254}, {LengthUnit::FOOT, 0.3048}};
    for(const auto& [target, metresOfTarget] : metres) {
        CHECK_THAT(static_cast<double>(dai::getLengthUnitMultiplier(target)), sameWithinSixDigits(1 / metresOfTarget));
        CHECK(dai::isConvertibleLengthUnit(target));
        for(const auto& [source, metresOfSource] : metres) {
            CHECK_THAT(static_cast<double>(dai::getDistanceUnitScale(target, source)), sameWithinSixDigits(metresOfSource / metresOfTarget));
        }
    }
    CHECK_FALSE(dai::isConvertibleLengthUnit(LengthUnit::CUSTOM));
    const std::pair<dai::SIPrefix, double> prefixes[] = {{dai::SIPrefix::GIGA, 1e9},
                                                         {dai::SIPrefix::MEGA, 1e6},
                                                         {dai::SIPrefix::KILO, 1e3},
                                                         {dai::SIPrefix::DEKA, 10},
                                                         {dai::SIPrefix::DEFAULT, 1},
                                                         {dai::SIPrefix::CENTI, 0.01},
                                                         {dai::SIPrefix::MILLI, 0.001}};
    for(const auto& [prefix, factor] : prefixes) CHECK_THAT(static_cast<double>(dai::getSIPrefixMultiplier(prefix)), sameWithinSixDigits(1 / factor));
    CHECK_THAT(static_cast<double>(dai::getAngleUnitToRadianMultiplier(dai::AngleUnit::DEGREE)), sameWithinSixDigits(180 / 3.14159265358979));
    CHECK(dai::getAngleUnitToRadianMultiplier(dai::AngleUnit::RADIAN) == 1);
}
