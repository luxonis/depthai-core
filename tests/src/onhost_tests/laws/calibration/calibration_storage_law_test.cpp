#include <filesystem>
#include <fstream>

#include "rig.hpp"
using Calib = dai::CalibrationHandler;
using J = nlohmann::json;

namespace {
struct Folder {
    std::filesystem::path path = std::filesystem::temp_directory_path() / ("law" + std::to_string(std::random_device{}()));
    Folder() {
        std::filesystem::create_directories(path);
    }
    ~Folder() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
};
void write(const std::filesystem::path& path, const std::string& bytes) {
    std::ofstream(path, std::ios::binary) << bytes;
}
J sorted(const dai::EepromData& data) {
    J j = data;
    for(const auto* name : {"cameraData", "distortionRefinements"}) std::sort(j[name].begin(), j[name].end());
    return j;
}
void newValues(J& j, Rand& r, int& values) {
    const bool mapEntry = j.is_array() && j.size() == 2 && j[1].is_object();
    if(mapEntry) {
        newValues(j[1], r, values);
    } else if(j.is_structured()) {
        for(auto& e : j) newValues(e, r, values);
    } else if(++values; j.is_string()) {
        j = "text " + std::to_string(r.g());
    } else if(j.is_boolean()) {
        j = !j.get<bool>();
    } else if(j.is_number_float()) {
        j = static_cast<float>(r.real(-100, 100));
    } else {
        j = r.integer(20, 250);
    }
}
dai::EepromData filled(Rand& r) {
    dai::EepromData data;
    dai::CameraInfo camera;
    const Rows imu(3, std::vector<float>(4));
    camera.intrinsicMatrix = camera.extrinsics.rotationMatrix = IDENTITY;
    camera.distortionCoeff.resize(14);
    data.cameraData = {{S::CAM_A, camera}, {S::CAM_D, camera}};
    data.stereoRectificationData.rectifiedRotationLeft = data.stereoRectificationData.rectifiedRotationRight = IDENTITY;
    data.imuExtrinsics.rotationMatrix = data.housingExtrinsics.rotationMatrix = IDENTITY;
    data.imuCalibrationParams.accelerometer = data.imuCalibrationParams.gyroscope = imu;
    data.miscellaneousData = {0, 0};
    data.distortionRefinements[S::CAM_D];
    J j = data;
    int values = 0;
    newValues(j, r, values);
    REQUIRE(values > 150);
    return j;
}
}  // namespace

TEST_CASE("a calibration survives each storage path, and each getter gives its own part") {
    Rand r(seeds(20));
    const auto data = filled(r);
    const J expected = sorted(data);
    const Calib calib(data);
    const Folder folder;
    CHECK(sorted(Calib::fromJson(calib.eepromToJson()).getEepromData()) == expected);
    REQUIRE(calib.eepromToJsonFile(folder.path / "a.json"));
    CHECK(sorted(Calib(folder.path / "a.json").getEepromData()) == expected);
    for(const auto type : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON}) {
        Calib back;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(calib, type), back, type));
        CHECK(sorted(back.getEepromData()) == expected);
    }
    CHECK(J(calib.getImuParameters()) == expected["imuCalibrationParams"]);
    CHECK(J(calib.getImuNoiseParameters()) == expected["imuCalibrationParams"]["noise"]);
    const auto& stereo = expected["stereoRectificationData"];
    CHECK(J(calib.getStereoLeftRectificationRotation()) == stereo["rectifiedRotationLeft"]);
    CHECK(J(calib.getStereoRightRectificationRotation()) == stereo["rectifiedRotationRight"]);
    CHECK(J(calib.getStereoLeftCameraId()) == stereo["leftCameraSocket"]);
    CHECK(J(calib.getStereoRightCameraId()) == stereo["rightCameraSocket"]);
    for(const auto& [socket, camera] : data.cameraData) {
        CHECK((calib.getSourceWidth(socket) == camera.width && calib.getSourceHeight(socket) == camera.height));
        CHECK((calib.getFov(socket, true) == camera.specHfovDeg && calib.getLensPosition(socket) == camera.lensPosition));
        CHECK(calib.getDistortionModel(socket) == camera.cameraType);
    }
}

TEST_CASE("a calibration file keeps its names, and a file without a name gives the default and all other values") {
    Rand r(1);
    const auto data = filled(r);
    const J all = data;
    const auto hasNames = [](const J& object, const std::vector<std::string>& names) {
        for(const auto& name : names) {
            CAPTURE(name);
            CHECK(object.contains(name));
        }
    };
    hasNames(all,
             {"version",
              "productName",
              "boardCustom",
              "boardName",
              "boardRev",
              "boardConf",
              "hardwareConf",
              "deviceName",
              "batchName",
              "batchTime",
              "boardOptions",
              "cameraData",
              "stereoRectificationData",
              "imuExtrinsics",
              "housingExtrinsics",
              "miscellaneousData",
              "stereoUseSpecTranslation",
              "stereoEnableDistortionCorrection",
              "verticalCameraSocket"});
    hasNames(all["cameraData"][0][1], {"cameraType", "width", "height", "specHfovDeg", "lensPosition", "intrinsicMatrix", "distortionCoeff", "extrinsics"});
    hasNames(all["imuExtrinsics"], {"rotationMatrix", "translation", "specTranslation", "toCameraSocket"});
    hasNames(all["stereoRectificationData"], {"rectifiedRotationLeft", "rectifiedRotationRight", "leftCameraSocket", "rightCameraSocket"});

    const J defaults = Calib().getEepromData();
    CHECK((defaults["version"] == 7 && defaults["batchTime"] == 0 && defaults["boardOptions"] == 0));
    CHECK((defaults["stereoUseSpecTranslation"] == true && defaults["stereoEnableDistortionCorrection"] == false));
    for(const auto& [name, value] : defaults.items()) {
        CAPTURE(name);
        J file = all, expected = sorted(data);
        file.erase(name);
        expected[name] = value;
        CHECK(sorted(Calib::fromJson(file).getEepromData()) == expected);
    }
}

TEST_CASE("a calibration from data, JSON or a JSON file checks its links and refinements exactly when it is asked to") {
    const Folder folder;
    const auto path = folder.path / "a.json";
    enum { GOOD, LINK_TO_ITSELF, EMPTY_REFINEMENT };
    for(const int kind : {GOOD, LINK_TO_ITSELF, EMPTY_REFINEMENT}) {
        dai::EepromData data;
        data.cameraData[S::CAM_A];
        if(kind == LINK_TO_ITSELF) data.cameraData[S::CAM_A].extrinsics.toCameraSocket = S::CAM_A;
        if(kind == EMPTY_REFINEMENT) data.distortionRefinements[S::CAM_A];
        const J json = Calib(data).eepromToJson();
        write(path, json.dump());
        const std::array<std::function<void(std::optional<bool>)>, 3> loads = {
            [&](auto check) { Calib(data, check); }, [&](auto check) { Calib(path, check); }, [&](auto check) { Calib::fromJson(json, check); }};
        for(size_t i = 0; i < loads.size(); ++i) {
            CAPTURE(kind, i);
            CHECK_NOTHROW(loads[i](std::nullopt));
            CHECK_NOTHROW(loads[i](false));
            if(kind == GOOD)
                CHECK_NOTHROW(loads[i](true));
            else
                CHECK_THROWS_AS(loads[i](true), std::runtime_error);
        }
        CHECK_NOTHROW(Calib(data).validateCalibrationHandler(false));
    }
}

TEST_CASE("the calibration files of version 5 are read") {
    enum { R1 = 0, R2 = 9, M1 = 18, M2 = 27, RIGHT_TURN = 36, RIGHT_STEP = 45, M3 = 48, RGB_TURN = 57, RGB_STEP = 66, D1 = 69, D2 = 83, D3 = 97, COUNT = 111 };
    Rand r(1);
    const Folder folder;
    const auto calib = folder.path / "a.calib", board = folder.path / "a.json";
    J config = {
        {"name", "N"}, {"revision", "V"}, {"left_fov_deg", 72.5}, {"rgb_fov_deg", 69.5}, {"left_to_right_distance_cm", 7.5}, {"left_to_rgb_distance_cm", 3.25}};
    std::vector<float> v(COUNT);
    for(auto& x : v) x = static_cast<float>(r.real(-100, 100));
    const auto save = [&](size_t floats) {
        v.resize(floats);
        write(calib, {reinterpret_cast<const char*>(v.data()), sizeof(float) * floats});
        write(board, J{{"board_config", config}}.dump());
    };
    const auto matrix = [&](size_t at) { return Rows{{v[at], v[at + 1], v[at + 2]}, {v[at + 3], v[at + 4], v[at + 5]}, {v[at + 6], v[at + 7], v[at + 8]}}; };
    for(const bool swapped : {true, false}) {
        config["swap_left_and_right_cameras"] = swapped;
        save(COUNT);
        const S left = swapped ? S::CAM_B : S::CAM_C, right = swapped ? S::CAM_C : S::CAM_B;
        dai::EepromData expected;
        expected.version = 6, expected.boardName = "N", expected.boardRev = "V";
        expected.stereoRectificationData = {matrix(R1), matrix(R2), left, right};
        const auto camera = [&](S socket, uint16_t width, uint16_t height, float fov, size_t k, size_t d) {
            auto& c = expected.cameraData[socket];
            c.width = width, c.height = height, c.specHfovDeg = fov, c.intrinsicMatrix = matrix(k);
            for(size_t i = 0; i < 14; ++i) c.distortionCoeff.push_back(v[d + i]);
        };
        camera(left, 1280, 800, 72.5f, M1, D1);
        camera(right, 1280, 800, 72.5f, M2, D2);
        camera(S::CAM_A, 1920, 1080, 69.5f, M3, D3);
        auto& toRight = expected.cameraData[left].extrinsics;
        toRight = dai::Extrinsics(matrix(RIGHT_TURN), {v[RIGHT_STEP], v[RIGHT_STEP + 1], v[RIGHT_STEP + 2]}, right);
        toRight.specTranslation = {-7.5f, 0, 0};
        Rows turn = matrix(RGB_TURN);
        for(size_t i = 0; i < 3; ++i)
            for(size_t j = 0; j < i; ++j) std::swap(turn[i][j], turn[j][i]);
        auto& toRgb = expected.cameraData[right].extrinsics;
        toRgb = dai::Extrinsics(turn, {-v[RGB_STEP], -v[RGB_STEP + 1], -v[RGB_STEP + 2]}, S::CAM_A);
        toRgb.specTranslation = {4.25f, 0, 0};
        CHECK(J::diff(sorted(expected), sorted(Calib(calib, board).getEepromData())).dump() == "[]");
    }
    for(const size_t floats : {110, 112, 0}) {
        save(floats);
        CHECK_THROWS_WITH(Calib(calib, board), ContainsSubstring("less than version 5"));
    }
    write(board, "{}");
    CHECK_THROWS_WITH(Calib(calib, board), ContainsSubstring("board_config key not found"));
    std::filesystem::remove(board);
    CHECK_THROWS_WITH(Calib(calib, board), ContainsSubstring("BoardConfig file not found"));
    std::filesystem::remove(calib);
    CHECK_THROWS_WITH(Calib(calib, board), ContainsSubstring("Calibration data file not found"));
    CHECK_THROWS_WITH(Calib(calib), ContainsSubstring("doesn't exist at the provided path"));
}
