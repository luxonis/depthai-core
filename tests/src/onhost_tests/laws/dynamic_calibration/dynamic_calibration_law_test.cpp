#include "rig.hpp"

TEST_CASE("DynamicCalibration turns each start into the true stereo pose, or refuses a kept baseline that is wrong by 15 degrees or more") {
    Rand r(11);
    const Rig rig(r);
    const auto images = rig.images();
    auto truth = rig.calibration();
    // 30 and not more: from 45 degrees on, the start is not a horizontal pair for Device::getStereoPairs(), and then CAM_A has no anchor
    for(const auto& [turned, keepCameraCenters, run] :
        {std::tuple{0., true, false}, {13., true, false}, {17., true, false}, {30., false, false}, {30., false, true}}) {
        CAPTURE(turned, keepCameraCenters, run);
        auto start = knocked(r, rig, turned, turned != 13);
        Driver d(images, truth, start);
        d.step(Control::loadImage());
        if(turned == 0) {
            const auto confidence = [&](dai::CalibrationHandler& c) {
                return d.step(Control::computeCalibrationMetrics(c)).metrics.at(0)->calibrationConfidence;
            };
            CHECK(confidence(truth) > confidence(start));
        }
        if(run) d.step(Control::setPerformanceMode(Control::PerformanceMode::SKIP_CHECKS));
        const auto result = d.step(run ? Control::startCalibration(0, 5, keepCameraCenters) : Control::calibrate(true, keepCameraCenters)).results.at(0);
        if(turned > 15 && keepCameraCenters) {
            CHECK_FALSE(result->calibrationData);
            CHECK(result->info == "A multisensor pairwise recalibration changed the translation direction by 15 degrees or more");
            continue;
        }
        checkTruePose(*result, truth);
        for(const auto s : {Socket::CAM_B, Socket::CAM_C}) {
            if(turned != 0) continue;  // Kept centres stay where they are in the housing. In centimeters
            const auto before = start.getHousingCalibration(s, dai::HousingCoordinateSystem::AUTO, false);
            const auto after = result->calibrationData->newCalibration.getHousingCalibration(s, dai::HousingCoordinateSystem::AUTO, false);
            for(size_t i = 0; i < 3; ++i) CHECK_THAT(after[i][3], WithinAbs(before[i][3], 1e-4));
        }
        // CAM_A is not observed: it follows CAM_B, the nearer camera, through the factory link. 1e-5: about 20 float32 products of 10 cm
        const auto a = result->calibrationData->newCalibration.getCameraExtrinsics(Socket::CAM_B, Socket::CAM_A);
        const auto factory = truth.getCameraExtrinsics(Socket::CAM_B, Socket::CAM_A);
        for(int i = 0; i < 12; ++i) CHECK_THAT(a[i / 4][i % 4], WithinAbs(factory[i / 4][i % 4], 1e-5));
    }
}

TEST_CASE("DynamicCalibration finds the poses of three cameras") {
    Rand r(14);
    const Rig rig(r);
    const auto truth = rig.calibration();
    const bool keepCameraCenters = GENERATE(true, false);
    CAPTURE(keepCameraCenters);
    Driver d(rig.images(3, !keepCameraCenters), std::nullopt, knocked(r, rig));  // No factory calibration is necessary
    d.step(Control::loadImage());
    const auto result = d.step(Control::calibrate(true, keepCameraCenters)).results.at(0);
    checkTruePose(*result, truth);
    checkTruePose(*result, truth, Socket::CAM_A, Socket::CAM_B);
}

TEST_CASE("a camera that the node does not see needs the factory calibration and a stereo pair, else the result tells what is missing") {
    Rand r(22);
    const Rig rig(r);
    const auto truth = rig.calibration();
    const auto images = rig.images();
    const auto unreadable = FakeCamera::Answer([](const nlohmann::json&) -> nlohmann::json { throw FakeCamera::RawError{"No name"}; });
    for(const bool pair : {true, false}) {
        CAPTURE(pair);
        Driver d(images, pair ? std::nullopt : std::optional(truth), truth, [&](Driver& x) {
            x.camera.on("readFromEeprom", unreadable);  // The node reads the name of the board there, and starts without it
            if(!pair) x.camera.on("getConnectedCameraFeatures", std::vector<dai::CameraFeatures>{});
        });
        d.step(Control::loadImage());
        const auto result = d.step(Control::calibrate(true)).results.at(0);
        CHECK_FALSE(result->calibrationData);
        CHECK_THAT(result->info,
                   Catch::Matchers::StartsWith(pair ? "Failed to read factory calibration from EEPROM: No factory calibration"
                                                    : "Failed to assemble calibration: DynamicCalibration requires a stereo pair"));
    }
}

TEST_CASE("only on a board with loose cameras the baseline may leave the plane of the images") {
    Rand r(18);
    Rig rig(r);
    auto& c = rig.cameras.at(Socket::CAM_C);
    c.t += c.r * cv::Vec3d(0, 0, 0.02);  // 2 cm behind the line of the others: 15 degrees
    const auto images = rig.images();
    for(const auto& [product, board, loose] : {std::tuple{"OAK-FFC-4P", "", true}, {"", "bw2098ffc", true}, {"OAK-D", "NG9097", false}}) {
        CAPTURE(product, board);
        auto eeprom = rig.calibration().getEepromData();
        eeprom.productName = product, eeprom.boardName = board;
        const dai::CalibrationHandler truth(eeprom);
        Driver d(images, truth, truth);
        d.step(Control::loadImage());
        const auto result = d.step(Control::calibrate(true, false)).results.at(0);
        CAPTURE(result->info);
        REQUIRE(result->calibrationData);
        const auto t = poseOf(result->calibrationData->newCalibration, Socket::CAM_B, Socket::CAM_C).second,
                   trueT = poseOf(truth, Socket::CAM_B, Socket::CAM_C).second;
        const double error = std::acos(std::min(1., t.dot(trueT) / cv::norm(t) / cv::norm(trueT))) * 180 / CV_PI;
        CHECK((error < 5) == loose);  // Else it is 15
    }
}
