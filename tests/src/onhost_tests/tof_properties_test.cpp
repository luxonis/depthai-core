#include <catch2/catch_all.hpp>
#include <cstdint>
#include <vector>

#include "depthai/properties/ToFProperties.hpp"
#include "depthai/utility/Serialization.hpp"

TEST_CASE("ToF modulation frequencies survive the serialization of the properties", "[ToF]") {
    for(const auto& frequenciesHz : std::vector<std::vector<std::uint32_t>>{{}, {15000000}, {150000000, 20000000}, {200000000, 185714286, 157142857}}) {
        dai::ToFProperties properties;
        properties.modulationFrequenciesHz = frequenciesHz;
        properties.fps = 15.0f;

        dai::ToFProperties received;
        dai::utility::deserialize(dai::utility::serialize(properties), received);
        REQUIRE(received.modulationFrequenciesHz == frequenciesHz);
        REQUIRE(received.fps == properties.fps);
    }
}
