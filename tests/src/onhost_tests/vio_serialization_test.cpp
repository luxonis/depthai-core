#include <catch2/catch_all.hpp>

#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/properties/BasaltVIOProperties.hpp"
#include "depthai/utility/Serialization.hpp"

TEST_CASE("Odometry serialize and parse keep all fields") {
    dai::Odometry in(1, 2, 3, 0, 0, 0.6, 0.8, dai::Point3d{0.1, 0.2, 0.3});
    in.angularVelocity = {0.4, 0.5, 0.6};
    in.status = dai::Odometry::TrackingStatus::DEGRADED;
    in.mapStatus = dai::Odometry::MapStatus::LOCALIZED;
    in.sequenceNum = 42;
    dai::Odometry out;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(in), out));
    REQUIRE(out.sequenceNum == 42);
    REQUIRE(out.transform.matrix == in.transform.matrix);
    REQUIRE(out.velocity.z == 0.3);
    REQUIRE(out.angularVelocity.x == 0.4);
    REQUIRE(out.angularVelocity.z == 0.6);
    REQUIRE(out.status == dai::Odometry::TrackingStatus::DEGRADED);
    REQUIRE(out.mapStatus == dai::Odometry::MapStatus::LOCALIZED);
}

TEST_CASE("BasaltVIOProperties serialize and parse keep all fields") {
    dai::BasaltVIOProperties in;
    in.runOnHostMode = 2;
    in.config = "{\"value0\": {}}";
    in.imuTimeOffsetNs = -5000000;
    in.numThreads = 2;
    in.useSpecTranslation = false;
    in.localTransform = dai::Transform{};
    in.localTransform->matrix[0][3] = 0.1;
    in.gyroBiasStd = {1e-6, 2e-6, 3e-6};
    in.imuModel = "LSM6DSV";
    dai::BasaltVIOProperties out;
    dai::utility::deserialize(dai::utility::serialize(in), out);
    REQUIRE(out.runOnHostMode == 2);
    REQUIRE(out.config == in.config);
    REQUIRE(out.imuTimeOffsetNs == -5000000);
    REQUIRE(out.numThreads == 2);
    REQUIRE_FALSE(out.useSpecTranslation);
    REQUIRE(out.localTransform.has_value());
    REQUIRE(out.localTransform->matrix == in.localTransform->matrix);
    REQUIRE_FALSE(out.imuExtrinsics.has_value());
    REQUIRE(out.gyroBiasStd == in.gyroBiasStd);
    REQUIRE(out.accelBias.empty());
    REQUIRE(out.imuModel == "LSM6DSV");
}
