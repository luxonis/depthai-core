#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <vector>

#include "depthai/okvis/OkvisSLAM.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/properties/OkvisSLAMProperties.hpp"
#include "depthai/utility/Serialization.hpp"
#include "okvis/OkvisHelpers.hpp"
#include "utility/ImuResampler.hpp"

namespace {

constexpr int64_t MS = 1'000'000;
constexpr double GRAVITY = 9.81007;

dai::okvis_slam::ImuSample restingSample(int64_t tNs, double yawRate = 0.0) {
    dai::okvis_slam::ImuSample s;
    s.tNs = tNs;
    s.accel = Eigen::Vector3d(0.0, 0.0, GRAVITY);
    s.gyro = Eigen::Vector3d(0.0, 0.0, yawRate);
    return s;
}

}  // namespace

TEST_CASE("OkvisSLAM public API defaults and setters work without a device") {
    dai::Pipeline p(false);
    auto slam = p.create<dai::node::OkvisSLAM>();

    REQUIRE(slam->leftInputName == "left");
    REQUIRE(slam->rightInputName == "right");
    for(dai::Node::Input* in : {&slam->left, &slam->right, &slam->imu}) REQUIRE(in != nullptr);
    for(dai::Node::Output* out : {&slam->transform, &slam->passthrough, &slam->imuOdom, &slam->mapPoints}) REQUIRE(out != nullptr);

    slam->setConfigPath("/tmp/okvis_test.yaml");
    slam->setVocabularyDir("/tmp/voc");
    slam->setLoopClosure(false);
    slam->setBlocking(true);
    REQUIRE(slam->left.getBlocking());
    REQUIRE(slam->right.getBlocking());
    slam->setNumThreads(2);
    slam->setPublishMapPoints(true);
    slam->setUseImuCalibration(false);
    slam->setUseSpecTranslation(false);
    slam->setImuTimeOffset(std::chrono::milliseconds(-5));
    slam->setLocalTransform(std::make_shared<dai::TransformData>());
    slam->setImuExtrinsics(std::make_shared<dai::TransformData>());
    slam->runSyncOnHost(true);

    REQUIRE(slam->properties.configPath == "/tmp/okvis_test.yaml");
    REQUIRE(slam->properties.vocabularyDir == "/tmp/voc");
    REQUIRE(slam->properties.doLoopClosures == false);
    REQUIRE(slam->properties.blocking);
    REQUIRE(slam->properties.numThreads == 2);
    REQUIRE(slam->properties.publishMapPoints);
    REQUIRE_FALSE(slam->properties.useImuCalibration);
    REQUIRE_FALSE(slam->properties.useSpecTranslation);
    REQUIRE(slam->properties.imuTimeOffsetNs == -5 * MS);
    REQUIRE(slam->properties.localTransform.has_value());
    REQUIRE(slam->properties.imuExtrinsics.has_value());

    // Unset fields in setConfig() must preserve previous setter values
    slam->setLoopClosure(false);
    slam->setConfig(dai::node::OkvisSLAM::OkvisConfig{});
    REQUIRE(slam->properties.doLoopClosures == false);

    dai::node::OkvisSLAM::OkvisConfig cfg;
    cfg.doLoopClosures = true;
    cfg.doFinalBa = true;
    cfg.enforceRealtime = false;
    cfg.onlineExtrinsics = true;
    cfg.maxKeypoints = 300;
    cfg.detectionThreshold = 42.0;
    cfg.absoluteThreshold = 15.0;
    cfg.numKeyframes = 7;
    slam->setConfig(cfg);
    REQUIRE(slam->properties.doLoopClosures == true);
    REQUIRE(slam->properties.doFinalBa == true);
    REQUIRE(slam->properties.enforceRealtime == false);
    REQUIRE(slam->properties.onlineExtrinsics == true);
    REQUIRE(slam->properties.maxKeypoints == 300);
    REQUIRE(slam->properties.detectionThreshold == Catch::Approx(42.0));
    REQUIRE(slam->properties.absoluteThreshold == Catch::Approx(15.0));
    REQUIRE(slam->properties.numKeyframes == 7);

    slam->setDefaultConfig();
    REQUIRE(slam->properties.configPath.empty());
    REQUIRE_FALSE(slam->properties.doLoopClosures.has_value());
    REQUIRE(slam->properties.maxKeypoints == 0);
    REQUIRE(slam->properties.numThreads == 0);
}

TEST_CASE("OkvisSLAMProperties serialize and parse keep all fields") {
    dai::OkvisSLAMProperties in;
    in.configPath = "/etc/okvis.yaml";
    in.vocabularyDir = "/opt/okvis";
    in.doLoopClosures = false;
    in.doFinalBa = true;
    in.enforceRealtime = false;
    in.onlineExtrinsics = true;
    in.blocking = true;
    in.numThreads = 3;
    in.maxKeypoints = 250;
    in.detectionThreshold = 38.5;
    in.absoluteThreshold = 18.0;
    in.numKeyframes = 6;
    in.publishMapPoints = true;
    in.useImuCalibration = false;
    in.useSpecTranslation = false;
    in.imuTimeOffsetNs = -2 * MS;
    in.localTransform = dai::Transform{};
    in.localTransform->matrix[0][3] = 0.25;

    dai::OkvisSLAMProperties out;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(in), out));
    REQUIRE(out.configPath == in.configPath);
    REQUIRE(out.vocabularyDir == in.vocabularyDir);
    REQUIRE(out.doLoopClosures == in.doLoopClosures);
    REQUIRE(out.doFinalBa == in.doFinalBa);
    REQUIRE(out.enforceRealtime == in.enforceRealtime);
    REQUIRE(out.onlineExtrinsics == in.onlineExtrinsics);
    REQUIRE(out.blocking == in.blocking);
    REQUIRE(out.numThreads == in.numThreads);
    REQUIRE(out.maxKeypoints == in.maxKeypoints);
    REQUIRE(out.detectionThreshold == Catch::Approx(in.detectionThreshold));
    REQUIRE(out.absoluteThreshold == Catch::Approx(in.absoluteThreshold));
    REQUIRE(out.numKeyframes == in.numKeyframes);
    REQUIRE(out.publishMapPoints == in.publishMapPoints);
    REQUIRE(out.useImuCalibration == in.useImuCalibration);
    REQUIRE(out.useSpecTranslation == in.useSpecTranslation);
    REQUIRE(out.imuTimeOffsetNs == in.imuTimeOffsetNs);
    REQUIRE(out.localTransform.has_value());
    REQUIRE(out.localTransform->matrix == in.localTransform->matrix);
    REQUIRE_FALSE(out.imuExtrinsics.has_value());
}

TEST_CASE("OkvisImuOdometry stationary and constant yaw integration") {
    {
        dai::okvis_slam::OkvisImuOdometry odom(GRAVITY);
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
        odom.restart(0, T, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), false);
        for(int k = 1; k <= 200; ++k) odom.add(restingSample(5 * MS * k, 0.0));
        REQUIRE(odom.timestampNs() == 1000 * MS);
        REQUIRE((odom.pose().translation() - Eigen::Vector3d(1.0, 2.0, 3.0)).norm() < 1e-10);
        REQUIRE(odom.velocity().norm() < 1e-10);
    }

    {
        dai::okvis_slam::OkvisImuOdometry odom(GRAVITY);
        odom.restart(0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), false);
        for(int k = 1; k <= 200; ++k) odom.add(restingSample(5 * MS * k, 0.5));
        const Eigen::AngleAxisd aa(odom.pose().linear());
        const Eigen::Vector3d rot = aa.axis() * aa.angle();
        REQUIRE(rot.z() == Catch::Approx(0.5).margin(1e-10));
        REQUIRE(rot.head<2>().norm() < 1e-10);
        REQUIRE(odom.pose().translation().norm() < 1e-10);
    }

    {
        dai::okvis_slam::OkvisImuOdometry odom(GRAVITY);
        odom.restart(0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, 0.5), Eigen::Vector3d::Zero(), false);
        for(int k = 1; k <= 200; ++k) odom.add(restingSample(5 * MS * k, 0.5));
        const Eigen::AngleAxisd aaBias(odom.pose().linear());
        REQUIRE(std::abs(aaBias.angle()) < 1e-10);
    }
}

TEST_CASE("OkvisImuOdometry replay, stale hold, and LOST hold") {
    dai::okvis_slam::OkvisImuOdometry odom(GRAVITY);
    REQUIRE_FALSE(odom.add(restingSample(5 * MS, 0.5)));
    for(int k = 2; k <= 40; ++k) odom.add(restingSample(5 * MS * k, 0.5));
    odom.restart(100 * MS, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), false);
    REQUIRE(odom.timestampNs() == 200 * MS);
    const Eigen::AngleAxisd aa(odom.pose().linear());
    REQUIRE((aa.axis() * aa.angle()).z() == Catch::Approx(0.05).margin(1e-10));
    REQUIRE(odom.angularVelocity().z() == Catch::Approx(0.5));

    odom.restart(0, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), false);
    int64_t t = 0;
    while(t < 1000 * MS) {
        t += 5 * MS;
        REQUIRE(odom.add(restingSample(t, 0.5)));
        REQUIRE_FALSE(odom.stale());
    }
    REQUIRE(odom.add(restingSample(t + 5 * MS, 0.5)));
    REQUIRE(odom.stale());
    REQUIRE(odom.timestampNs() == 1000 * MS);

    odom.restart(t + 5 * MS, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), false);
    REQUIRE_FALSE(odom.stale());
    REQUIRE(odom.timestampNs() == t + 5 * MS);

    odom.add(restingSample(t + 10 * MS, 0.5));
    odom.restart(t + 10 * MS, Eigen::Isometry3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), true);
    odom.add(restingSample(t + 15 * MS, 0.5));
    REQUIRE(odom.timestampNs() == t + 10 * MS);
}

TEST_CASE("tryRefitRationalToEquidistant validates distortion models") {
    const std::vector<float> zeroDist(8, 0.0f);
    const auto fit = dai::okvis_slam::tryRefitRationalToEquidistant(zeroDist, 640, 400, 320.0, 320.0, 320.0, 200.0);
    REQUIRE(fit.has_value());
    REQUIRE(std::get<1>(*fit) <= 0.2);

    std::vector<float> tangentialDist(8, 0.0f);
    tangentialDist[2] = 0.01f;
    REQUIRE_FALSE(dai::okvis_slam::tryRefitRationalToEquidistant(tangentialDist, 640, 400, 320.0, 320.0, 320.0, 200.0).has_value());

    std::vector<float> extraCoeff(12, 0.0f);
    extraCoeff[10] = 1e-4f;
    REQUIRE_FALSE(dai::okvis_slam::tryRefitRationalToEquidistant(extraCoeff, 640, 400, 320.0, 320.0, 320.0, 200.0).has_value());
}

TEST_CASE("OkvisSLAM start throws when vocabulary is missing") {
    dai::Pipeline p(false);
    auto slam = p.create<dai::node::OkvisSLAM>();
    slam->setVocabularyDir("/nonexistent/okvis_voc_dir");
    slam->runSyncOnHost(true);
    REQUIRE_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("small_voc.yml.gz"));
}

TEST_CASE("OkvisImuOdometry holds after a discontinuity until a new frame") {
    dai::okvis_slam::OkvisImuOdometry odom(GRAVITY);
    const auto pose = Eigen::Isometry3d::Identity();
    const auto zero = Eigen::Vector3d::Zero();
    odom.restart(0, pose, Eigen::Vector3d::UnitX(), zero, zero, false);
    REQUIRE(odom.add(restingSample(300 * MS)));
    REQUIRE(odom.stale());
    REQUIRE(odom.add(restingSample(305 * MS)));
    REQUIRE(odom.pose().translation().isZero());
    odom.restart(300 * MS, pose, Eigen::Vector3d::UnitX(), zero, zero, false);
    REQUIRE_FALSE(odom.stale());
    REQUIRE(odom.pose().translation().x() == Catch::Approx(0.005));
}

TEST_CASE("ImuResampler processes complete intervals in batches larger than its pending queue") {
    dai::IMUData data;
    for(int i = 1; i <= 2000; ++i) {
        dai::IMUPacket packet{};
        packet.acceleroMeter.timestamp.nsec = 5 * MS * i;
        packet.gyroscope.timestamp = packet.acceleroMeter.timestamp;
        data.packets.push_back(packet);
    }
    const auto samples = dai::utility::ImuResampler{}.add(data);
    REQUIRE(samples.size() == 1999);
    REQUIRE(samples.front().tNs == 10 * MS);
}

TEST_CASE("Distortion refits reject models that miss visible edge rays") {
    const std::vector<float> noDistortion(8, 0.0f);
    REQUIRE_FALSE(dai::okvis_slam::tryRefitRationalToEquidistant(noDistortion, 640, 400, 100, 100, 320, 200));
    const std::vector<float> cancellingDistortion{1, 0, 0.0015f, 0, 0, 1, 0, 0};
    const auto exactFit = dai::okvis_slam::tryRefitRationalToRadTan4(cancellingDistortion, 640, 400, 400, 400, 320, 200);
    REQUIRE(exactFit);
    REQUIRE(std::get<2>(*exactFit) < 1e-6);
    const std::vector<float> barrelDistortion{0.5f, 0, 0.01f, 0, 0, 1, 0, 0};
    REQUIRE_FALSE(dai::okvis_slam::tryRefitRationalToRadTan4(barrelDistortion, 640, 400, 400, 400, 320, 200));
}

TEST_CASE("OkvisSLAM rapid start and stop exits cleanly") {
    const auto tempDir =
        std::filesystem::temp_directory_path() / ("dai_okvis_test_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(tempDir);
    { std::ofstream(tempDir / "small_voc.yml.gz") << ""; }
    struct TempGuard {
        std::filesystem::path p;
        ~TempGuard() {
            std::error_code ec;
            std::filesystem::remove_all(p, ec);
        }
    } guard{tempDir};

    SECTION("Incomplete YAML throws from pipeline.start()") {
        const auto yaml = tempDir / "incomplete.yaml";
        { std::ofstream(yaml) << "%YAML:1.0\ncameras: [ {}, {} ]\n"; }
        dai::Pipeline p(false);
        auto slam = p.create<dai::node::OkvisSLAM>();
        slam->setVocabularyDir(tempDir.string());
        slam->setConfigPath(yaml.string());
        slam->runSyncOnHost(true);
        REQUIRE_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("incomplete camera calibration"));
    }
    SECTION("Without frames the estimator shuts down cleanly") {
        for(int cycle = 0; cycle < 3; ++cycle) {
            dai::Pipeline p(false);
            auto slam = p.create<dai::node::OkvisSLAM>();
            slam->setVocabularyDir(tempDir.string());
            slam->runSyncOnHost(true);
            p.start();
            REQUIRE(p.isRunning());
            p.stop();
            p.wait();
            REQUIRE_FALSE(p.isRunning());
        }
    }
}
