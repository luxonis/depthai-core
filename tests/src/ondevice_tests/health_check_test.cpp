#include <catch2/catch_all.hpp>
#include <chrono>

#include "depthai/depthai.hpp"

TEST_CASE("The health check runs every step on a working device") {
    const auto [found, deviceInfo] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);

    dai::HealthCheckConfig config;
    config.powerSupplyCheckDuration = std::chrono::seconds(1);
    const auto metrics = dai::Device::performHealthCheck(deviceInfo, config);

    INFO(metrics.toString());
    CHECK(metrics.cameraFunctionality == dai::HealthCheckResult::PASS);
    CHECK(metrics.temperature == dai::HealthCheckResult::PASS);
    CHECK(metrics.chipTemperatureCelsius > 0.0f);
    CHECK(metrics.bandwidthMbps > 0.0f);  // Needs a second connection: an RVC2 PoE device must have rebooted before it
}
