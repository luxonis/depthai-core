#include "rig.hpp"
using Calib = dai::CalibrationHandler;
using H = dai::HousingCoordinateSystem;

namespace {
Calib linked(const std::vector<S>& to) {
    dai::EepromData data;
    for(size_t i = 0; i < to.size(); ++i) data.cameraData[static_cast<S>(i)].extrinsics = dai::Extrinsics(IDENTITY, {1, 0, 0}, to[i]);
    data.housingExtrinsics = data.imuExtrinsics = dai::Extrinsics(IDENTITY, {0, 0, 0}, S::CAM_A);
    return Calib(data);
}
std::string errorOf(const std::function<void()>& call) {
    try {
        call();
    } catch(const std::runtime_error& e) {
        return e.what();
    }
    return "";
}
struct Walk {
    S root;
    size_t length;
    std::string problem;
};
Walk walk(const std::vector<S>& to, S at) {
    for(size_t length = 1;; ++length) {
        const S next = to[static_cast<size_t>(at)];
        if(next == S::AUTO) return {at, length, ""};
        if(next == S::CAM_J) return {next, length, "Dangling"};
        if(length == to.size()) return {next, length, "cycle"};
        at = next;
    }
}
}  // namespace

TEST_CASE("every route between cameras, IMU and housing agrees with the true poses") {
    Rand r(seeds(50));
    const double tolerance = 1e-3;
    std::vector<S> sockets = {S::CAM_A, S::CAM_B, S::CAM_C, S::CAM_D, S::CAM_E};
    for(int i = 4; i > 0; --i) std::swap(sockets[static_cast<size_t>(i)], sockets[static_cast<size_t>(r.integer(0, i))]);
    const auto anyOf = [&](int count) { return sockets[static_cast<size_t>(r.integer(0, count - 1))]; };
    const auto anyUnit = [&] { return UNITS_PER_CM[static_cast<size_t>(r.integer(0, 4))]; };
    std::map<S, Pose> world;
    for(const auto s : sockets) world[s] = randomPose(r, 20);
    const Pose imu = randomPose(r, 20), housing = randomPose(r, 20);
    const S root = sockets[0];

    Calib c;
    c.setCameraExtrinsics(root, S::AUTO, IDENTITY, {0, 0, 0});
    for(int i = 1; i < 5; ++i) {
        const S from = sockets[static_cast<size_t>(i)], to = anyOf(i);
        const Pose t = relative(world[from], world[to]);
        c.setCameraExtrinsics(from, to, rotationOf(t.calibrated), translationOf(t.calibrated), translationOf(t.specified));
    }
    const S byImu = anyOf(5), byHousing = anyOf(5);
    const Pose t = relative(imu, world[byImu]);
    c.setImuExtrinsics(byImu, rotationOf(t.calibrated), translationOf(t.calibrated), translationOf(t.specified));
    auto data = c.getEepromData();
    data.housingExtrinsics = linkOf(relative(housing, world[byHousing]), byHousing, anyUnit());
    const Calib calib(data);

    CHECK_NOTHROW(calib.validateCalibrationHandler());
    for(const auto a : sockets) {
        const auto [unit, perCm] = anyUnit();
        for(const bool spec : {false, true}) {
            CAPTURE(a, unit, spec);
            S origin = S::AUTO;
            CHECK(poseError(calib.getExtrinsicsToOrigin(a, spec, origin), relative(world[a], world[root]).of(spec)) < tolerance);
            CHECK(origin == root);
            CHECK(poseError(calib.getImuToCameraExtrinsics(a, spec, unit), relative(imu, world[a]).of(spec), perCm) < tolerance);
            CHECK(poseError(calib.getCameraToImuExtrinsics(a, spec, unit), relative(world[a], imu).of(spec), perCm) < tolerance);
            CHECK(poseError(calib.getHousingCalibration(a, H::AUTO, spec, unit), relative(world[a], housing).of(spec), perCm) < tolerance);
            CHECK(calib.getCameraToImuExtrinsics(a, spec, Unit::CUSTOM) == calib.getCameraToImuExtrinsics(a, spec, Unit::METER));
            CHECK(calib.getHousingCalibration(a, H::AUTO, spec, Unit::CUSTOM) == calib.getHousingCalibration(a, H::AUTO, spec, Unit::METER));
            for(const auto b : sockets) {
                auto got = calib.getCameraExtrinsics(a, b, spec, unit);
                CHECK(poseError(got, relative(world[a], world[b]).of(spec), perCm) < tolerance);
                CHECK(calib.getCameraTranslationVector(a, b, spec, unit) == std::vector<float>{got[0][3], got[1][3], got[2][3]});
                CHECK_THAT(calib.getBaselineDistance(a, b, spec, unit) / perCm,
                           WithinAbs(cv::norm(cv::Vec3d(got[0][3], got[1][3], got[2][3])) / perCm, tolerance));
                got.pop_back();
                for(auto& row : got) row.pop_back();
                CHECK(calib.getCameraRotationMatrix(a, b) == got);
            }
        }
    }

    const S from = sockets[4], to = data.cameraData.at(from).extrinsics.toCameraSocket;
    const D4 next = randomPose(r, 20).calibrated;
    const auto specification = c.getCameraTranslationVector(from, to, true);
    c.updateCameraExtrinsics(from, to, rotationOf(next), translationOf(next));
    CHECK(poseError(c.getCameraExtrinsics(from, to), next) < tolerance);
    CHECK(c.getCameraTranslationVector(from, to, true) == specification);
}

TEST_CASE("an extrinsics matrix maps a point of the source into the destination") {
    auto c = linked({S::CAM_B, S::AUTO});
    c.setCameraExtrinsics(S::CAM_A, S::CAM_B, {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}, {1, 2, 3});
    CHECK(c.getCameraExtrinsics(S::CAM_A, S::CAM_B) == Rows{{0, -1, 0, 1}, {1, 0, 0, 2}, {0, 0, 1, 3}, {0, 0, 0, 1}});
    CHECK(c.getCameraExtrinsics(S::CAM_B, S::CAM_A) == Rows{{0, 1, 0, -2}, {-1, 0, 0, 1}, {0, 0, 1, -3}, {0, 0, 0, 1}});
}

TEST_CASE("a link uses its specification when one value is not zero, and refuses it when all are zero") {
    for(const bool chain : {false, true}) {
        for(const std::vector<float>& spec : {std::vector<float>{7.5f, 0, 0}, {0, 7.5f, 0}, {0, 0, 7.5f}, {0, 0, 0}}) {
            Calib c;
            c.setCameraExtrinsics(S::CAM_C, S::AUTO, IDENTITY, {0, 0, 0});
            c.setCameraExtrinsics(S::CAM_B, S::CAM_C, IDENTITY, {0, 0, 0}, {1, 1, 1});
            c.setCameraExtrinsics(S::CAM_A, chain ? S::CAM_B : S::CAM_C, IDENTITY, {0, 0, 0}, spec);
            if(spec == std::vector<float>(3)) {
                CHECK_THROWS_AS(c.getCameraTranslationVector(S::CAM_A, S::CAM_C, true), std::runtime_error);
                continue;
            }
            const float more = chain ? 1 : 0;
            CHECK(c.getCameraTranslationVector(S::CAM_A, S::CAM_C, true) == std::vector<float>{spec[0] + more, spec[1] + more, spec[2] + more});
        }
    }
}

TEST_CASE("extrinsics work exactly when both ends reach the same origin") {
    static constexpr size_t CAMERAS = 4, TREES = 64, FORESTS = 125;
    const std::array<S, 6> targets = {S::AUTO, S::CAM_A, S::CAM_B, S::CAM_C, S::CAM_D, S::CAM_J};
    std::map<std::string, size_t> seen;
    int arrays = 0;
    for(size_t n = 0; n < 6 * 6 * 6 * 6; ++n) {
        const std::vector<S> to = {targets[n % 6], targets[n / 6 % 6], targets[n / 36 % 6], targets[n / 216]};
        std::vector<Walk> walks;
        std::set<std::string> problems;
        for(size_t i = 0; i < CAMERAS; ++i) {
            walks.push_back(walk(to, static_cast<S>(i)));
            if(!walks[i].problem.empty()) problems.insert(walks[i].problem);
        }
        const auto meet = [&](size_t i, size_t j) { return walks[i].problem.empty() && walks[j].problem.empty() && walks[i].root == walks[j].root; };
        if(problems.empty() && !(meet(0, 1) && meet(0, 2) && meet(0, 3))) problems = {"Missing"};
        const auto calib = linked(to);
        const auto message = errorOf([&] { calib.validateCalibrationHandler(); });
        CAPTURE(to, message);
        CHECK(message.empty() == problems.empty());
        if(problems.size() == 1) CHECK_THAT(message, ContainsSubstring(*problems.begin()));
        if(problems.size() < 2) ++seen[problems.empty() ? "" : *problems.begin()];
        CHECK_NOTHROW(calib.validateCalibrationHandler(false));

        const auto works = [](const std::function<void()>& call) { return errorOf(call).empty(); };
        bool right = true;
        for(size_t i = 0; i < CAMERAS; ++i) {
            const S a = static_cast<S>(i);
            right &= works([&] { calib.getImuToCameraExtrinsics(a); }) == (i == 0 || meet(i, 0));
            right &= works([&] { calib.getHousingCalibration(a, H::AUTO); }) == meet(i, 0);
            for(size_t j = 0; j < CAMERAS; ++j) right &= works([&] { calib.getCameraExtrinsics(a, static_cast<S>(j)); }) == meet(i, j);
        }
        CHECK(right);

        const auto isArray = [](const Walk& w) { return w.problem.empty() && w.length == CAMERAS; };
        const bool array = isArray(walks[1]) || isArray(walks[2]);
        CHECK(calib.validateCameraArray() == array);
        arrays += array;
    }
    CHECK(arrays == 12);
    CHECK(seen[""] == TREES);
    CHECK(seen["Missing"] == FORESTS - TREES);
    CHECK(linked({S::AUTO}).validateCameraArray());
    CHECK(Calib().validateCameraArray());
}

TEST_CASE("a new link is refused exactly when it closes a cycle") {
    for(const S to : {S::AUTO, S::CAM_A, S::CAM_B, S::CAM_C, S::CAM_D}) {
        auto c = linked({S::CAM_B, S::CAM_C, S::AUTO});
        const auto message = errorOf([&] { c.setCameraExtrinsics(S::CAM_C, to, IDENTITY, {1, 2, 3}); });
        CHECK((message.find("cycle") != std::string::npos) == (to != S::AUTO && to != S::CAM_D));
        CHECK(message.empty() == (to == S::AUTO || to == S::CAM_D));
    }
}

TEST_CASE("a link without a rotation is refused") {
    auto data = linked({S::CAM_B, S::AUTO}).getEepromData();
    data.cameraData[S::CAM_A].extrinsics.rotationMatrix.clear();
    CHECK_THROWS_AS(Calib(data, true), std::runtime_error);
}

TEST_CASE("a housing frame has its database position and the calibrated rotation") {
    Rand r(7);
    REQUIRE(dai::getHousingCoordinates().size() >= 9);
    size_t cameras = 0;
    for(const auto& [product, positions] : dai::getHousingCoordinates()) {
        for(int s = 0; s < 10; ++s) {
            const auto camera = positions.find(static_cast<H>(s));
            if(camera == positions.end()) continue;
            ++cameras;
            const S socket = static_cast<S>(s);
            const Pose pose = randomPose(r, 20);
            dai::EepromData data;
            data.productName = product;
            data.cameraData[socket];
            data.housingExtrinsics = linkOf(pose, socket);
            auto frames = positions;
            frames[H::AUTO] = {0, 0, 0};
            for(const auto& [frame, millimeters] : frames) {
                CAPTURE(product, socket, frame);
                D4 expected = pose.calibrated.inv();
                for(int i = 0; i < 3; ++i) expected(i, 3) = (camera->second[static_cast<size_t>(i)] - millimeters[static_cast<size_t>(i)]) / 10.0;
                CHECK(poseError(Calib(data).getHousingCalibration(socket, frame, true), expected) < 1e-4);
                CHECK(poseError(Calib(data).getHousingCalibration(socket, frame, true, Unit::MILLIMETER), expected, 10) < 1e-4);
            }
        }
    }
    CHECK(cameras >= 18);
}

TEST_CASE("the cameras of an OAK-4-D-AF have the measured positions in each housing frame, also through a link") {
    dai::EepromData data;
    data.productName = "OAK-4-D-AF";
    data.cameraData[S::CAM_A];
    data.cameraData[S::CAM_C].extrinsics = dai::Extrinsics(IDENTITY, {0, 0, 0}, S::CAM_A);
    data.cameraData[S::CAM_C].extrinsics.specTranslation = {3.75f, 0, 0};
    data.housingExtrinsics = dai::Extrinsics(IDENTITY, {0, 0, 0}, S::CAM_C);
    data.housingExtrinsics.specTranslation = {1, 2, 3};
    const Calib known(data);
    const std::vector<std::pair<H, cv::Vec3d>> centimeters = {{H::CAM_A, {3.75, 0, -0.32}},
                                                              {H::CAM_B, {7.5, 0, 0}},
                                                              {H::CAM_C, {0, 0, 0}},
                                                              {H::FRONT_CAM_A, {3.75, 0, -0.567}},
                                                              {H::FRONT_CAM_B, {7.5, 0, -0.567}},
                                                              {H::FRONT_CAM_C, {0, 0, -0.567}},
                                                              {H::VESA_A, {7.5, 1.123, 6.083}},
                                                              {H::VESA_B, {0, 1.123, 6.083}}};
    for(const auto& [frame, position] : centimeters) {
        CAPTURE(frame);
        CHECK(poseError(known.getHousingCalibration(S::CAM_C, frame, true), rigid({}, position)) < 1e-5);
        CHECK(poseError(known.getHousingCalibration(S::CAM_A, frame, true), rigid({}, position - cv::Vec3d(3.75, 0, 0))) < 1e-5);
    }
    CHECK(known.getHousingCalibration(S::CAM_C, H::VESA_J, true) == known.getHousingCalibration(S::CAM_C, H::AUTO, true));
    data.productName = "my own camera";
    CHECK(poseError(Calib(data).getHousingCalibration(S::CAM_C, H::VESA_A, true), rigid({}, {-1, -2, -3})) < 1e-5);
}
