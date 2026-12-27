#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <vector>

#include "depthai/basalt/BasaltVIO.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/rtabmap/RTABMapSLAM.hpp"

// Uses every public member of BasaltVIO, RTABMapSLAM and Odometry once: a removed or changed signature breaks this build.
TEST_CASE("The VIO and SLAM public API compiles and runs") {
    dai::Pipeline p(false);
    auto vio = p.create<dai::node::BasaltVIO>();
    dai::node::BasaltVIO::VioConfig config{};
    config.optical_flow_type = "multiscale_frame_to_frame";
    config.vio_linearization_type = dai::node::BasaltVIO::LinearizationType::ABS_QR;
    config.optical_flow_matching_guess_type = dai::node::BasaltVIO::MatchingGuessType::REPROJ_AVG_DEPTH;
    config.vio_kf_marg_criteria = dai::node::BasaltVIO::KeyframeMargCriteria::KF_MARG_DEFAULT;
    vio->setDefaultVIOConfig();
    vio->setConfig(config);
    REQUIRE_THROWS(vio->setConfigPath("/nonexistent/basalt_config.json"));
    vio->setImuUpdateRate(200);
    vio->setUseSpecTranslation(true);
    vio->setUseImuCalibration(true);
    vio->setNumThreads(1);
    vio->setCalibrationPath("");
    vio->setLocalTransform(std::make_shared<dai::TransformData>());
    vio->setImuExtrinsics(std::make_shared<dai::TransformData>());
    vio->setAccelBias(std::vector<double>(9, 0.0));
    vio->setAccelNoiseStd({0.01, 0.01, 0.01});
    vio->setGyroBias(std::vector<double>(12, 0.0));
    vio->setGyroNoiseStd({0.001, 0.001, 0.001});
    vio->setAccelBiasStd({0.001, 0.001, 0.001});
    vio->setGyroBiasStd({0.0001, 0.0001, 0.0001});
    vio->setImuModel("BMI270");
    vio->runSyncOnHost(true);
    REQUIRE(vio->leftInputName == "left");
    REQUIRE(vio->rightInputName == "right");
    for(dai::Node::Input* in : {&vio->left, &vio->right, &vio->imu}) REQUIRE(in != nullptr);
    for(dai::Node::Output* out : {&vio->transform, &vio->passthrough, &vio->imuOdom}) REQUIRE(out != nullptr);

    auto slam = p.create<dai::node::RTABMapSLAM>();
    slam->setParams({{"RGBD/CreateOccupancyGrid", "true"}});
    slam->setDatabasePath("");
    slam->setLoadDatabaseOnStart(false);
    slam->setSaveDatabaseOnClose(false);
    slam->setSaveDatabasePeriodically(false);
    slam->setSaveDatabasePeriod(30.0);
    slam->setPublishObstacleCloud(true);
    slam->setPublishGroundCloud(true);
    slam->setPublishGrid(true);
    slam->setFreq(1.0f);
    slam->setAlphaScaling(-1.0f);
    slam->setOdometryVariance(1e-4f, 1e-4f);
    slam->setUseFeatures(false);
    slam->setLocalTransform(slam->getLocalTransform());
    for(dai::Node::Input* in : {&slam->rect, &slam->depth, &slam->features, &slam->odom}) REQUIRE(in != nullptr);
    for(dai::Node::Output* out : {&slam->transform,
                                  &slam->odomCorrection,
                                  &slam->obstaclePCL,
                                  &slam->groundPCL,
                                  &slam->occupancyGridMap,
                                  &slam->passthroughRect,
                                  &slam->passthroughDepth,
                                  &slam->passthroughFeatures,
                                  &slam->passthroughOdom})
        REQUIRE(out != nullptr);
    void (dai::node::RTABMapSLAM::*save)() = &dai::node::RTABMapSLAM::saveDatabase;
    void (dai::node::RTABMapSLAM::*newMap)() = &dai::node::RTABMapSLAM::triggerNewMap;
    REQUIRE(save != nullptr);
    REQUIRE(newMap != nullptr);

    dai::Odometry a;
    dai::Odometry b(dai::Transform{}, dai::Point3d{1, 2, 3});
    dai::Odometry c(1, 2, 3, 0, 0, 0, 1, dai::Point3d{});
    REQUIRE(b.velocity.y == 2);
    REQUIRE(c.getTranslation().z == 3);
    REQUIRE(a.status == dai::Odometry::TrackingStatus::OK);
    REQUIRE(a.getDatatype() == dai::DatatypeEnum::Odometry);
}

TEST_CASE("BasaltVIO without a device runs on the host") {
    dai::Pipeline p(false);
    auto vio = p.create<dai::node::BasaltVIO>();
    REQUIRE(vio->runOnHost());
    vio->setRunOnHost(false);
    REQUIRE_FALSE(vio->runOnHost());
    vio->setRunOnHost(true);
    REQUIRE(vio->runOnHost());
    vio->setImuTimeOffset(std::chrono::milliseconds(-5));
    dai::node::BasaltVIO::VioConfig config{};
    config.vio_max_kfs = 9;
    vio->setConfig(config);  // stored as Basalt's JSON in the properties
    REQUIRE(vio->properties.config.find("\"config.vio_max_kfs\": 9") != std::string::npos);
}

// Forcing the device without an RVC4 device fails at build and names the way out.
TEST_CASE("BasaltVIO setRunOnHost(false) without an RVC4 device throws at build") {
    dai::Pipeline p(false);
    auto vio = p.create<dai::node::BasaltVIO>();
    vio->setRunOnHost(false);
    REQUIRE_THROWS_WITH(p.build(), Catch::Matchers::ContainsSubstring("setRunOnHost(true)"));
}
