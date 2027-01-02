#include "rig.hpp"
using Calib = dai::CalibrationHandler;
using Call = std::function<void(Calib&)>;
using J = nlohmann::json;

namespace {
const Rows QUARTER_TURN = {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}, K = {{1000, 2, 640}, {0, 1000, 400}, {0, 0, 1}};
const Rows ROWS_OF_4 = {{1, 2, 3, 4}, {5, 6, 7, 8}, {9, 10, 11, 12}};
const std::vector<float> STEP = {1, 2, 3};

Calib twoCameras() {
    Calib c;
    for(const S s : {S::CAM_A, S::CAM_B}) c.setCameraIntrinsics(s, {{500, 0, 320}, {0, 500, 240}, {0, 0, 1}}, 640, 480);
    c.setCameraExtrinsics(S::CAM_B, S::AUTO, IDENTITY, {0, 0, 0});
    c.setCameraExtrinsics(S::CAM_A, S::CAM_B, IDENTITY, STEP, {4, 5, 6});
    return c;
}
bool answers(const Calib& c, const std::function<void(const Calib&)>& get) {
    try {
        get(c);
        return true;
    } catch(const std::runtime_error&) {
        return false;
    }
}
void refuse(const Call& call) {
    auto c = twoCameras();
    CHECK_THROWS_AS(call(c), std::runtime_error);
    CHECK(J::diff(twoCameras().eepromToJson(), c.eepromToJson()).dump() == "[]");
}
std::vector<Rows> wrongShapes(const Rows& good) {
    std::vector<Rows> all(6, good);
    all[0].pop_back(), all[1].push_back(good[0]), all[2][2].pop_back(), all[3][0].push_back(0), all[4].clear(), all[5][1].pop_back();
    return all;
}
std::vector<Rows> malformed(const Rows& good) {
    auto all = wrongShapes(good);
    for(size_t i = 0; i < 9; ++i)
        for(const float bad : {NAN, INFINITY}) all.push_back(good), all.back()[i / 3][i % 3] = bad;
    return all;
}
}  // namespace

TEST_CASE("a camera getter answers exactly when a calibration of version 4 or later holds its cameras") {
    using Get = std::function<void(const Calib&)>;
    static constexpr S A = S::CAM_A, B = S::CAM_B;
    const std::array<Get, 3> intrinsics = {
        [](auto& c) { c.getCameraIntrinsics(A, 320, 240); }, [](auto& c) { c.getDefaultIntrinsics(A); }, [](auto& c) { c.getDistortionCoefficients(A); }};
    const std::array<Get, 6> ofOne = {[](auto& c) { c.getFov(A, true); },
                                      [](auto& c) { c.getFov(A, false); },
                                      [](auto& c) { c.getLensPosition(A); },
                                      [](auto& c) { c.getDistortionModel(A); },
                                      [](auto& c) { c.getSourceWidth(A); },
                                      [](auto& c) { c.getSourceHeight(A); }};
    const std::array<Get, 4> ofTwo = {[](auto& c) { c.getCameraExtrinsics(A, B); },
                                      [](auto& c) { c.getCameraExtrinsics(B, A); },
                                      [](auto& c) { c.getCameraTranslationVector(B, A, false); },
                                      [](auto& c) { c.getCameraRotationMatrix(A, B); }};
    for(const unsigned version : {0u, 3u, 4u, 7u}) {
        for(const auto& [hasA, hasB] : {std::pair{false, false}, {true, false}, {false, true}, {true, true}}) {
            CAPTURE(version, hasA, hasB);
            auto data = twoCameras().getEepromData();
            data.version = version;
            if(!hasA) data.cameraData.erase(A);
            if(!hasB) data.cameraData.erase(B);
            const Calib c(data);
            const bool known = version >= 4;
            CHECK(c.hasCalibrationData() == (known && (hasA || hasB)));
            CHECK(c.hasCameraCalibration(A) == (known && hasA));
            for(const auto& get : intrinsics) {
                CHECK(answers(c, get) == (known && hasA));
                if(!known) CHECK_THROWS_WITH(get(c), ContainsSubstring("old calibration which doesn't include Intrinsic data. Please recalibrate"));
            }
            for(const auto& get : ofOne) CHECK(answers(c, get) == (known && hasA));
            for(const auto& get : ofTwo) CHECK(answers(c, get) == (known && hasA && hasB));
        }
    }
    auto data = twoCameras().getEepromData();
    data.housingExtrinsics = dai::Extrinsics(IDENTITY, {}, A);
    const Calib c(data);
    CHECK_THROWS_WITH(c.getCameraExtrinsics(S::CAM_E, A), ContainsSubstring("requested source"));
    CHECK_THROWS_WITH(c.getCameraExtrinsics(A, S::CAM_E), ContainsSubstring("requested destination"));
    CHECK_THROWS_WITH(c.getHousingCalibration(S::CAM_E, dai::HousingCoordinateSystem::AUTO), ContainsSubstring("requested source"));
}

TEST_CASE("a getter of an optional part answers exactly when the part is there") {
    for(unsigned parts = 0; parts < 32; ++parts) {
        CAPTURE(parts);
        const auto has = [&](unsigned part) { return (parts >> part & 1) != 0; };
        enum { CAMERA, IMU, HOUSING, LEFT, RIGHT };
        dai::EepromData data;
        if(has(CAMERA)) data.cameraData[S::CAM_B];
        if(has(IMU)) data.imuExtrinsics = dai::Extrinsics(IDENTITY, {}, S::CAM_B);
        if(has(HOUSING)) data.housingExtrinsics = dai::Extrinsics(IDENTITY, {}, S::CAM_B);
        const Rows none = has(CAMERA) ? Rows{{0}, {0}, {0}} : Rows{};
        data.stereoRectificationData.rectifiedRotationLeft = has(LEFT) ? IDENTITY : none;
        data.stereoRectificationData.rectifiedRotationRight = has(RIGHT) ? IDENTITY : none;
        const Calib c(data);
        CHECK(answers(c, [](auto& x) { x.getImuToCameraExtrinsics(S::CAM_B); }) == (has(CAMERA) && has(IMU)));
        CHECK(answers(c, [](auto& x) { x.getCameraToImuExtrinsics(S::CAM_B); }) == (has(CAMERA) && has(IMU)));
        CHECK(answers(c, [](auto& x) { x.getHousingCalibration(S::CAM_B, dai::HousingCoordinateSystem::AUTO); }) == (has(CAMERA) && has(HOUSING)));
        CHECK(answers(c, [](auto& x) { x.getStereoLeftRectificationRotation(); }) == has(LEFT));
        CHECK(answers(c, [](auto& x) { x.getStereoRightRectificationRotation(); }) == has(RIGHT));
        CHECK(answers(c, [](auto& x) { x.getCameraWithLowestId(); }) == has(CAMERA));
    }
    for(const auto& order : {std::array{S::CAM_B, S::CAM_D, S::CAM_J}, {S::CAM_J, S::CAM_D, S::CAM_B}, {S::CAM_D, S::CAM_B, S::CAM_J}}) {
        dai::EepromData data;
        for(const S s : order) data.cameraData[s];
        CHECK(Calib(data).getCameraWithLowestId() == S::CAM_B);
    }
}

TEST_CASE("a refused intrinsic matrix changes nothing, and is refused in stored data too") {
    auto bad = malformed(K);
    for(const auto& [row, column, value] : std::vector<std::tuple<size_t, size_t, float>>{
            {0, 0, 0.f}, {0, 0, -1.f}, {1, 1, 0.f}, {1, 1, -1.f}, {1, 0, 1.f}, {2, 0, 1.f}, {2, 1, 1.f}, {2, 2, 2.f}})
        bad.push_back(K), bad.back()[row][column] = value;
    for(const auto& k : bad) {
        CAPTURE(k);
        refuse([&](Calib& c) { c.setCameraIntrinsics(S::CAM_A, k, 1280, 800); });
        auto data = twoCameras().getEepromData();
        data.cameraData[S::CAM_A].intrinsicMatrix = k;
        CHECK_THROWS_AS(Calib(data).getDefaultIntrinsics(S::CAM_A), std::runtime_error);
        CHECK_THROWS_AS(Calib(data).getCameraIntrinsics(S::CAM_A), std::runtime_error);
        CHECK_THROWS_AS(Calib(data).getDistortionCoefficients(S::CAM_A), std::runtime_error);
    }
    CHECK_THROWS_WITH(twoCameras().setCameraIntrinsics(S::CAM_A, {{1, 2}, {3}}, 1280, 800),
                      ContainsSubstring("Invalid Intrinsic Matrix") && ContainsSubstring("[[1.0,2.0],[3.0]]"));
}

TEST_CASE("a calibration size is an integer from 1 to 65535") {
    for(const int n : {1, 65535, 0, -1, 65536, 100000}) {
        for(const auto& [w, h] : {std::pair{n, 800}, {800, n}}) {
            CAPTURE(w, h);
            const std::array<Call, 3> calls = {
                [w = w, h = h](Calib& c) { c.setCameraIntrinsics(S::CAM_A, K, w, h); },
                [w = w, h = h](Calib& c) { c.setCameraIntrinsics(S::CAM_A, K, std::make_tuple(w, h)); },
                [w = w, h = h](Calib& c) { c.setCameraIntrinsics(S::CAM_A, K, dai::Size2f(static_cast<float>(w), static_cast<float>(h))); }};
            for(const auto& call : calls) {
                if(n < 1 || n > 65535) {
                    refuse(call);
                    continue;
                }
                auto c = twoCameras();
                call(c);
                CHECK(c.getDefaultIntrinsics(S::CAM_A) == std::make_tuple(K, w, h));
            }
        }
    }
    for(const float n : {1920.5f, 0.5f, NAN, INFINITY}) {
        refuse([n](Calib& c) { c.setCameraIntrinsics(S::CAM_A, K, dai::Size2f(n, 800)); });
        refuse([n](Calib& c) { c.setCameraIntrinsics(S::CAM_A, K, dai::Size2f(1280, n)); });
    }
    for(const auto side : {&dai::CameraInfo::width, &dai::CameraInfo::height}) {
        auto data = twoCameras().getEepromData();
        data.cameraData[S::CAM_A].*side = 0;
        CHECK_THROWS_AS(Calib(data).getDefaultIntrinsics(S::CAM_A), std::runtime_error);
    }
}

TEST_CASE("a refused pose, IMU value or lens value changes nothing") {
    auto bad = malformed(QUARTER_TURN);
    const Rows mirror = {{0, 1, 0}, {1, 0, 0}, {0, 0, 1}}, larger = {{0, -1.01f, 0}, {1.01f, 0, 0}, {0, 0, 1}}, shear = {{1, 0.01f, 0}, {0, 1, 0}, {0, 0, 1}};
    bad.insert(bad.end(), {mirror, larger, shear});
    for(const auto& turn : bad) {
        CAPTURE(turn);
        refuse([&](Calib& c) { c.setCameraExtrinsics(S::CAM_A, S::CAM_B, turn, STEP, STEP); });
        refuse([&](Calib& c) { c.updateCameraExtrinsics(S::CAM_A, S::CAM_B, turn, STEP); });
        refuse([&](Calib& c) { c.setImuExtrinsics(S::CAM_A, turn, STEP, STEP); });
    }
    for(const std::vector<float>& step : {std::vector<float>{}, {1, 2}, {1, 2, 3, 4}}) {
        refuse([&](Calib& c) { c.setCameraExtrinsics(S::CAM_A, S::CAM_B, IDENTITY, step, STEP); });
        refuse([&](Calib& c) { c.setCameraExtrinsics(S::CAM_A, S::CAM_B, IDENTITY, STEP, step); });
        refuse([&](Calib& c) { c.updateCameraExtrinsics(S::CAM_A, S::CAM_B, IDENTITY, step); });
        refuse([&](Calib& c) { c.setImuExtrinsics(S::CAM_A, IDENTITY, step, STEP); });
        refuse([&](Calib& c) { c.setImuExtrinsics(S::CAM_A, IDENTITY, STEP, step); });
    }
    for(const auto& [from, to] : {std::pair{S::CAM_E, S::CAM_B}, {S::CAM_A, S::CAM_C}, {S::CAM_B, S::AUTO}})
        refuse([from = from, to = to](Calib& c) { c.updateCameraExtrinsics(from, to, IDENTITY, STEP); });
    for(const auto& matrix : wrongShapes(ROWS_OF_4)) {
        refuse([&](Calib& c) { c.setAccelerometerCalibration(matrix); });
        refuse([&](Calib& c) { c.setGyroscopeCalibration(matrix); });
    }
    for(const Rows& turn : {Rows{{1, 0, 0}, {0, 1, 0}}, Rows{{1, 0}, {0, 1}, {0, 0}}}) {
        refuse([&](Calib& c) { c.setStereoLeft(S::CAM_A, turn); });
        refuse([&](Calib& c) { c.setStereoRight(S::CAM_A, turn); });
    }
    CHECK_NOTHROW(twoCameras().setDistortionCoefficients(S::CAM_A, std::vector<float>(14)));
    refuse([](Calib& c) { c.setDistortionCoefficients(S::CAM_A, std::vector<float>(15)); });
}

TEST_CASE("a setter changes its own fields and nothing else, and makes a camera that is not there") {
    const std::vector<float> spec = {10, 11, 12}, coefficients = {1, 2, 3, 4, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    const J point = {{"x", 1.f}, {"y", 2.f}, {"z", 3.f}}, specPoint = {{"x", 10.f}, {"y", 11.f}, {"z", 12.f}};
    dai::ImuCalibrationParams imu;
    imu.accelerometer = ROWS_OF_4, imu.gyroscope = {{12, 11, 10, 9}, {8, 7, 6, 5}, {4, 3, 2, 1}};
    imu.noise.name = "BNO086", imu.noise.gyroscope.y.randomWalk = 0.5f;
    const J newCamera = dai::CameraInfo{};
    const J link = {{"rotationMatrix", QUARTER_TURN}, {"translation", point}, {"specTranslation", specPoint}};
    const auto linkTo = [&](S to) {
        J all = link;
        all["toCameraSocket"] = to;
        return all;
    };
    const J board = {{"productName", "0"},
                     {"boardName", "1"},
                     {"boardRev", "2"},
                     {"boardConf", "3"},
                     {"hardwareConf", "4"},
                     {"batchTime", 5},
                     {"boardOptions", 6},
                     {"boardCustom", "7"},
                     {"version", 7}};
    J boardOfDevice = board;
    boardOfDevice["deviceName"] = "d";
    const auto camera = [](const char* name, const J& fields) { return J{{"cameraData", {{name, fields}}}}; };
    const std::vector<std::pair<Call, J>> rows = {
        {[](Calib& c) { c.setCameraIntrinsics(S::CAM_A, K, 1280, 800); }, camera("A", {{"intrinsicMatrix", K}, {"width", 1280}, {"height", 800}})},
        {[](Calib& c) { c.setDistortionCoefficients(S::CAM_A, {1, 2, 3, 4, 5}); }, camera("A", {{"distortionCoeff", coefficients}})},
        {[](Calib& c) { c.setFov(S::CAM_E, 70); }, camera("E", {{"specHfovDeg", 70.f}})},
        {[](Calib& c) { c.setLensPosition(S::CAM_E, 130); }, camera("E", {{"lensPosition", 130}})},
        {[](Calib& c) { c.setCameraType(S::CAM_E, dai::CameraModel::Fisheye); }, camera("E", {{"cameraType", dai::CameraModel::Fisheye}})},
        {[&](Calib& c) { c.setCameraExtrinsics(S::CAM_E, S::CAM_B, QUARTER_TURN, STEP, spec); }, camera("E", {{"extrinsics", linkTo(S::CAM_B)}})},
        {[](Calib& c) { c.updateCameraExtrinsics(S::CAM_A, S::CAM_B, QUARTER_TURN, {7, 8, 9}); },
         camera("A", {{"extrinsics", {{"rotationMatrix", QUARTER_TURN}, {"translation", {{"x", 7.f}, {"y", 8.f}, {"z", 9.f}}}}}})},
        {[&](Calib& c) { c.setImuExtrinsics(S::CAM_A, QUARTER_TURN, STEP, spec); }, {{"imuExtrinsics", linkTo(S::CAM_A)}}},
        {[](Calib& c) { c.setStereoLeft(S::CAM_B, IDENTITY); },
         {{"stereoRectificationData", {{"rectifiedRotationLeft", IDENTITY}, {"leftCameraSocket", S::CAM_B}}}}},
        {[](Calib& c) { c.setStereoRight(S::CAM_B, IDENTITY); },
         {{"stereoRectificationData", {{"rectifiedRotationRight", IDENTITY}, {"rightCameraSocket", S::CAM_B}}}}},
        {[&](Calib& c) { c.setImuParameters(imu); }, {{"imuCalibrationParams", imu}}},
        {[](Calib& c) { c.setAccelerometerCalibration(ROWS_OF_4); }, {{"imuCalibrationParams", {{"accelerometer", ROWS_OF_4}}}}},
        {[](Calib& c) { c.setGyroscopeCalibration(ROWS_OF_4); }, {{"imuCalibrationParams", {{"gyroscope", ROWS_OF_4}}}}},
        {[](Calib& c) { c.setDeviceName("d"); }, {{"deviceName", "d"}, {"version", 7}}},
        {[](Calib& c) { c.setProductName("p"); }, {{"productName", "p"}, {"version", 7}}},
        {[](Calib& c) { c.setBoardInfo("1", "2"); }, {{"boardName", "1"}, {"boardRev", "2"}}},
        {[](Calib& c) { c.setBoardInfo("0", "1", "2", "3", "4", "", 5, 6, "7"); }, board},
        {[](Calib& c) { c.setBoardInfo("d", "0", "1", "2", "3", "4", "", 5, 6, "7"); }, boardOfDevice}};
    const auto flat = [](const Calib& c) {
        J all = c.eepromToJson(), cameras;
        for(const auto& entry : all["cameraData"]) cameras[std::string(1, static_cast<char>('A' + entry[0].get<int>()))] = entry[1];
        all["cameraData"] = cameras;
        return all;
    };
    for(size_t i = 0; i < rows.size(); ++i) {
        CAPTURE(i);
        const auto& [call, change] = rows[i];
        auto data = twoCameras().getEepromData();
        data.version = 6;
        Calib c(data);
        J expected = flat(c);
        if(change.contains("cameraData") && change["cameraData"].contains("E")) expected["cameraData"]["E"] = newCamera;
        const J before = expected;
        expected.merge_patch(change);
        CHECK(expected != before);
        call(c);
        CHECK(J::diff(expected, flat(c)).dump() == "[]");
    }
}

TEST_CASE("a CBA calibration does the same as a calibration with the socket CBA") {
    Calib base;
    dai::CBACalibrationHandler cba;
    const auto same = [&] { CHECK(J(cba.getEepromData()) == J(base.getEepromData())); };
    const dai::Size2f size(320, 240);
    base.setCameraIntrinsics(S::CBA, K, 640, 480), cba.setCameraIntrinsics(K, 640, 480), same();
    base.setCameraIntrinsics(S::CBA, K, size), cba.setCameraIntrinsics(K, size), same();
    base.setCameraIntrinsics(S::CBA, K, std::make_tuple(800, 600)), cba.setCameraIntrinsics(K, std::make_tuple(800, 600)), same();
    base.setDistortionCoefficients(S::CBA, STEP), cba.setDistortionCoefficients(STEP), same();
    base.setFov(S::CBA, 70), cba.setFov(70), same();
    base.setLensPosition(S::CBA, 130), cba.setLensPosition(130), same();
    CHECK(cba.getCameraIntrinsics(320, 240) == base.getCameraIntrinsics(S::CBA, 320, 240));
    CHECK(cba.getDistortionCoefficients() == base.getDistortionCoefficients(S::CBA));
    CHECK((cba.getFov(true) == base.getFov(S::CBA, true) && cba.getFov(false) == base.getFov(S::CBA, false)));
    base.setCameraType(S::CBA, dai::CameraModel::Fisheye), cba.setCameraType(dai::CameraModel::Fisheye), same();
}
