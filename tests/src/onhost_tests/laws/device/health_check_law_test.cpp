#include "../../../helpers/fake_helpers.hpp"
#include "depthai/device/HealthCheck.hpp"
#include "depthai/properties/internal/XLinkOutProperties.hpp"
using dai::HealthCheckResult;
using Type = dai::HealthCheckIssueType;
using Stage = dai::HealthCheckIssueStage;
using Issues = std::multiset<std::pair<Type, Stage>>;

struct Health {       // The camera under test
    int cameras = 2;  // 0, or CAM_B and CAM_C
    enum { GOOD, NONE, ONE_CAMERA, NO_EXTRINSICS, BAD_IMU } calibration = GOOD;
    enum { WORKS, MISSING, BROKEN, SILENT } imu = WORKS;  // Broken: the call fails. Silent: packets without data
    bool frames = true;                                   // False: the frames have no data
    int drivers = 2;                                      // 0, 1 (only the laser), 2, -1: no driver starts, -2: the call fails
};

struct Firmware {  // Sends what the device nodes of a health check send
    FakeCamera camera{X_LINK_RVC4};
    std::atomic<float> fps{0};
    std::thread thread;
    Health health;

    explicit Firmware(const Health& health) : health(health) {
        std::vector<dai::CameraFeatures> features;
        std::vector<Socket> sockets;
        for(int n = 0; n < health.cameras; ++n) {
            sockets.push_back(n ? Socket::CAM_C : Socket::CAM_B);
            features.push_back(FakeCamera::sensor(sockets.back(), dai::CameraSensorType::MONO, {{1280, 800}}));
        }
        camera.on("getConnectedCameras", sockets);
        camera.on("getConnectedCameraFeatures", features);
        dai::CalibrationHandler c;
        const std::vector<std::vector<float>> k = {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, r = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        c.setCameraIntrinsics(Socket::CAM_B, k, 1280, 800);
        if(health.calibration != Health::ONE_CAMERA) c.setCameraIntrinsics(Socket::CAM_C, k, 1280, 800);
        if(health.calibration != Health::ONE_CAMERA && health.calibration != Health::NO_EXTRINSICS)
            c.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, r, {-7.5f, 0, 0});
        auto data = c.getEepromData();
        if(health.calibration == Health::BAD_IMU) data.imuCalibrationParams.gyroscope.pop_back();
        if(health.calibration != Health::NONE) camera.setCalibration(dai::CalibrationHandler(data));
        camera.on("getConnectedIMU", health.imu == Health::MISSING ? "NONE" : "BMI270");
        if(health.imu == Health::BROKEN) camera.on("getConnectedIMU", [](const Json&) -> Json { throw std::runtime_error("I2C"); });
        camera.on("getIrDrivers", std::vector<std::tuple<std::string, int, int>>(static_cast<size_t>(health.drivers != 0), {"LM3644", 2, 99}));
        if(health.drivers == -2) camera.on("getIrDrivers", [](const Json&) -> Json { throw std::runtime_error("I2C"); });
        camera.on("setIrLaserDotProjectorBrightness", health.drivers > 0);
        camera.on("setIrFloodLightBrightness", health.drivers > 1);
        thread = std::thread([this] { run(); });
    }
    ~Firmware() {
        camera.end();
        thread.join();
    }
    void run() {
        for(int started = 0; camera.waitForPipeline(started);) {
            const auto schema = camera.schema();
            for(const auto& c : schema.connections) {
                const auto &from = schema.nodes.at(c.node1Id), &to = schema.nodes.at(c.node2Id);
                if(to.name != "XLinkOut") continue;
                dai::internal::XLinkOutProperties p;
                dai::utility::deserialize(to.properties, p);
                if(from.name == "Camera") {
                    auto frame = std::make_shared<dai::ImgFrame>();
                    if(health.frames) frame = frameOf(cv::Mat(4, 4, CV_8UC1, cv::Scalar(1)));
                    camera.send(p.streamName, frame);
                }
                if(from.name == "IMU") {
                    const auto imu = std::make_shared<dai::IMUData>();
                    imu->packets.resize(health.imu == Health::SILENT ? 0 : 3);
                    camera.send(p.streamName, imu);
                }
                if(from.name == "BenchmarkOut") {
                    const auto frame = camera.receive("__x_" + std::to_string(from.id) + "__input");
                    const auto start = std::chrono::steady_clock::now();
                    for(int n = 1; frame && camera.send(p.streamName, *frame); ++n) {
                        std::this_thread::sleep_until(start + n * 4ms);  // hygiene: allow-sleep: the speed of the camera is the input of the test
                        fps = static_cast<float>(n) / std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();
                    }
                }
            }
        }
    }
};

struct Expected {  // The rules of the documentation of HealthCheckMetrics and HealthCheckConfig
    HealthCheckResult camera = HealthCheckResult::NOT_RUN, cameraCalibration = camera, imu = camera, imuCalibration = camera, power = camera;
    Issues issues;
    void set(HealthCheckResult& result, bool good, Stage stage) {
        result = good ? HealthCheckResult::PASS : HealthCheckResult::FAIL;
        if(!good) issues.insert({Type::Error, stage});
    }
    Expected(const Health& h, const dai::HealthCheckConfig& c) {
        const bool readable = h.calibration != Health::NONE;
        if(c.verifyCameraFunctionality) set(camera, h.cameras > 0 && h.frames, Stage::CameraFunctionality);
        if(c.verifyCameraCalibration) set(cameraCalibration, h.cameras > 0 && readable && h.calibration != Health::ONE_CAMERA, Stage::CameraCalibration);
        if(c.verifyImuFunctionality) set(imu, h.imu == Health::WORKS, Stage::ImuFunctionality);
        if(c.verifyImuCalibration)
            set(imuCalibration, h.imu != Health::MISSING && h.imu != Health::BROKEN && readable && h.calibration != Health::BAD_IMU, Stage::ImuCalibration);
        if(c.verifyPowerSupply) set(power, h.cameras > 0 && h.frames && h.drivers >= 0, Stage::PowerSupply);
        if(c.verifyPowerSupply && h.cameras > 0 && h.frames && (h.drivers == 0 || h.drivers == 1)) issues.insert({Type::Warning, Stage::PowerSupply});
    }
};

static void check(Firmware& firmware, const dai::HealthCheckConfig& config, const dai::HealthCheckMetrics& got) {
    const auto& h = firmware.health;
    const Expected wanted(h, config);
    INFO(got.toString());
    CAPTURE(h.cameras, int(h.calibration), int(h.imu), h.frames, h.drivers);
    CAPTURE(
        config.verifyCameraFunctionality, config.verifyCameraCalibration, config.verifyImuFunctionality, config.verifyImuCalibration, config.verifyPowerSupply);
    CHECK(got.cameraFunctionality == wanted.camera);
    CHECK(got.cameraCalibration == wanted.cameraCalibration);
    CHECK(got.imuFunctionality == wanted.imu);
    CHECK(got.imuCalibration == wanted.imuCalibration);
    CHECK(got.powerSupplyFunctionality == wanted.power);
    CHECK_FALSE(got.deviceInUse);
    CHECK_FALSE(got.missingUdevRules);
    CHECK(got.usbGeneration == dai::UsbGeneration::UNKNOWN);  // A network camera
    Issues issues;
    for(const auto& i : got.issues) {
        issues.insert({i.type, i.stage});
        CHECK_FALSE(i.message.empty());
        CHECK(got.toString().find(i.message.substr(0, 20)) != std::string::npos);
    }
    CHECK(issues == wanted.issues);
    if(config.verifyPowerSupply && h.drivers > 0 && h.frames && h.cameras) {
        for(auto call : {"setIrLaserDotProjectorBrightness", "setIrFloodLightBrightness"}) {
            std::vector<float> values;
            for(const auto& c : firmware.camera.calls(call)) values.push_back(c.args.at(0));
            REQUIRE(values.size() > 1);
            CHECK(values.back() == 0);  // The light is off after the check
            if(h.drivers == 2) CHECK(*std::max_element(values.begin(), values.end()) == 1);
        }
    }
    CHECK(soon([&] { return firmware.camera.resets == firmware.camera.sessions; }));  // No device stays open
}

// All checks run at the same time, each with its own camera
static void checkAll(const std::vector<std::pair<Health, dai::HealthCheckConfig>>& cases) {
    std::vector<std::unique_ptr<Firmware>> firmwares;
    std::vector<std::future<dai::HealthCheckMetrics>> results;
    for(const auto& [health, config] : cases) {
        firmwares.push_back(std::make_unique<Firmware>(health));
        results.push_back(std::async(std::launch::async,
                                     [info = firmwares.back()->camera.info(), config = config] { return dai::Device::performHealthCheck(info, config); }));
    }
    for(size_t n = 0; n < cases.size(); ++n) {
        CAPTURE(n);
        check(*firmwares[n], cases[n].second, results[n].get());
    }
}

TEST_CASE("a health check says for each part of the camera whether it works, with one issue for each failure", "[.]") {
    Rand r(2);
    std::vector<std::pair<Health, dai::HealthCheckConfig>> cases = {{Health(), dai::HealthCheckConfig(true, false, true, true, true, true, false)}};
    for(int n = 0; n < 9; ++n) {
        Health h;
        h.cameras = r.integer(0, 4) ? 2 : 0;
        h.calibration = decltype(h.calibration)(std::array{0, 0, 1, 2, 4}[r.integer(0, 4)]);
        h.imu = decltype(h.imu)(std::array{0, 0, 1, 2, 3}[r.integer(0, 4)]);
        h.frames = r.integer(0, 3) > 0;
        const auto flag = [&] { return r.integer(0, 3) > 0; };
        cases.emplace_back(h, dai::HealthCheckConfig(flag(), false, flag(), flag(), flag(), flag(), false));
    }
    checkAll(cases);
}

TEST_CASE("the check of the power supply turns the infrared light on and off, and says which driver does not work", "[.]") {
    std::vector<std::pair<Health, dai::HealthCheckConfig>> cases;
    for(int drivers : {-2, -1, 0, 1, 2}) {
        Health h;
        h.drivers = drivers;
        cases.emplace_back(h, dai::HealthCheckConfig(false, false, true, false, false, false, true, 100ms));
    }
    cases.push_back(cases[0]);
    cases.back().first.frames = false;
    checkAll(cases);
}

TEST_CASE("the measured bandwidth is the speed of the camera", "[.]") {
    const float mbit = 1024 * 1024 * 8 / 1e6f;  // One frame
    std::vector<float> ratios;
    const auto good = [&] {
        Firmware firmware(Health{});
        const auto got = dai::Device::performHealthCheck(firmware.camera.info(), dai::HealthCheckConfig(false, true, false, false, false, false, false));
        INFO(got.toString());
        CHECK(got.issues.empty());
        ratios.push_back(got.bandwidthMbps / (firmware.fps * mbit));
        return std::abs(ratios.back() - 1) < 0.2;
    };
    bool found = false;
    for(int n = 0; n < 10 && !found; ++n) found = good();  // Other programs on the PC disturb the two clocks: one quiet run is enough
    CAPTURE(ratios);
    CHECK(found);
}

static const dai::HealthCheckConfig everything(true, true, true, false, true, false, true, 100ms);

static void allFailed(const dai::HealthCheckMetrics& m, Stage stage) {
    CHECK(m.cameraFunctionality == HealthCheckResult::FAIL);
    CHECK(m.cameraCalibration == HealthCheckResult::NOT_RUN);
    CHECK(m.imuFunctionality == HealthCheckResult::FAIL);
    CHECK(m.imuCalibration == HealthCheckResult::NOT_RUN);
    CHECK(m.powerSupplyFunctionality == HealthCheckResult::FAIL);
    CHECK(m.bandwidthMbps == 0);
    REQUIRE(m.issues.size() == 1);
    CHECK(m.issues[0].type == Type::Error);
    CHECK(m.issues[0].stage == stage);
}

TEST_CASE("a camera in use fails each requested check", "[.]") {
    FakeCamera camera;
    camera.on("isPipelineRunning", true);
    const auto busy = dai::Device::performHealthCheck(camera.info(), everything);
    allFailed(busy, Stage::DeviceAvailability);
    CHECK(busy.deviceInUse);
    camera.on("isPipelineRunning", [](const Json&) -> Json { throw std::runtime_error("no"); });
    allFailed(dai::Device::performHealthCheck(camera.info(), everything), Stage::DeviceAvailability);
}

TEST_CASE("a camera that is away fails each requested check", "[.]") {
    FakeCamera camera;
    camera.drop();
    const auto away = dai::Device::performHealthCheck(camera.info(), everything);
    allFailed(away, Stage::Connection);
    CHECK_FALSE(away.deviceInUse);
}

TEST_CASE("a request to stop ends the health check and leaves no device open", "[.]") {
    const std::vector<int> stops = {0, 1, 3, 5, 7};
    std::vector<std::unique_ptr<Firmware>> firmwares;
    std::vector<int> asked(stops.size());
    std::vector<std::future<dai::HealthCheckMetrics>> results;
    for(size_t n = 0; n < stops.size(); ++n) {
        firmwares.push_back(std::make_unique<Firmware>(Health{}));
        results.push_back(std::async(std::launch::async, [&, n, info = firmwares[n]->camera.info()] {
            return dai::Device::performHealthCheck(info, everything, [&, n] { return asked[n]++ >= stops[n]; });
        }));
    }
    for(size_t n = 0; n < stops.size(); ++n) {
        CAPTURE(stops[n]);
        const auto m = results[n].get();
        CHECK(asked[n] == stops[n] + 1);
        CHECK(m.powerSupplyFunctionality != HealthCheckResult::PASS);
        CHECK(m.issues.empty());
        CHECK(soon([&] { return firmwares[n]->camera.resets == firmwares[n]->camera.sessions; }));
    }
}

TEST_CASE("the health check of a camera") {  // The infrared light needs 2 s to its full power
    inNewProcesses({{"a health check says for each part of the camera whether it works, with one issue for each failure", {""}},
                    {"the check of the power supply turns the infrared light on and off, and says which driver does not work", {""}},
                    {"the measured bandwidth is the speed of the camera", {""}},
                    {"a camera in use fails each requested check", {""}},
                    {"a camera that is away fails each requested check", {"DEPTHAI_BOOTUP_TIMEOUT=300"}},
                    {"a request to stop ends the health check and leaves no device open", {""}}});
}
