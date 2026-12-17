#include <catch2/catch_all.hpp>
#include <stdexcept>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/properties/IMUProperties.hpp"

TEST_CASE("IMU node rejects a report rate of 0 Hz") {
    dai::Pipeline pipeline;  // The implicit device is created at start(), not here
    auto imu = pipeline.create<dai::node::IMU>();
    const auto& properties = static_cast<const dai::IMUProperties&>(imu->getProperties());

    CHECK_THROWS_AS(imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 0), std::invalid_argument);
    CHECK_THROWS_AS(imu->enableIMUSensor(std::vector<dai::IMUSensor>{dai::IMUSensor::ACCELEROMETER_RAW, dai::IMUSensor::GYROSCOPE_RAW}, 0),
                    std::invalid_argument);

    dai::IMUSensorConfig config;
    config.sensorId = dai::IMUSensor::GYROSCOPE_RAW;
    config.reportRate = 0;
    CHECK_THROWS_AS(imu->enableIMUSensor(config), std::invalid_argument);
    CHECK_THROWS_AS(imu->enableIMUSensor(std::vector<dai::IMUSensorConfig>{config}), std::invalid_argument);
    CHECK(properties.imuSensors.empty());

    CHECK_NOTHROW(imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 100));
    config.reportRate = 200;
    CHECK_NOTHROW(imu->enableIMUSensor(config));
    REQUIRE(properties.imuSensors.size() == 2);
    CHECK(properties.imuSensors[0].reportRate == 100);
    CHECK(properties.imuSensors[1].reportRate == 200);
}
