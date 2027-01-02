#include <catch2/catch_all.hpp>
#include <depthai/common/ImgTransformations.hpp>
#include <depthai/device/CalibrationHandler.hpp>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <vector>

#include "utility/Platform.hpp"

using namespace dai;

namespace {

struct TempDir {
    std::filesystem::path path = dai::platform::getTempPath();
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

void addTestCamera(CalibrationHandler& calibration, CameraBoardSocket socket) {
    calibration.setCameraIntrinsics(socket, {{1000, 0, 640}, {0, 1000, 400}, {0, 0, 1}}, 1280, 800);
}

}  // namespace

static nlohmann::json loadValidCalibJson() {
    nlohmann::json calibJson = {
        {"cameraData",
         {{0,
           {{"cameraType", 0},
            {"distortionCoeff", nlohmann::json::array()},
            {"extrinsics",
             {{"rotationMatrix", {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
              {"specTranslation", {{"x", 0.0}, {"y", -4.9000301361084}, {"z", 0.0}}},
              {"toCameraSocket", 1},
              {"translation", {{"x", 0.0}, {"y", -4.9000301361084}, {"z", 0.0}}}}},
            {"height", 1080},
            {"intrinsicMatrix", {{613.353271484375, 0.0, 863.0769653320312}, {0.0, 612.0604248046875, 535.8486328125}, {0.0, 0.0, 1.0}}},
            {"lensPosition", 0},
            {"specHfovDeg", 0.0},
            {"width", 1920}}},
          {3,
           {{"cameraType", 0},
            {"distortionCoeff", nlohmann::json::array()},
            {"extrinsics",
             {{"rotationMatrix", {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
              {"specTranslation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}},
              {"toCameraSocket", -1},
              {"translation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
            {"height", 1080},
            {"intrinsicMatrix", {{613.353271484375, 0.0, 863.0769653320312}, {0.0, 612.0604248046875, 535.8486328125}, {0.0, 0.0, 1.0}}},
            {"lensPosition", 0},
            {"specHfovDeg", 0.0},
            {"width", 1920}}},
          {2,
           {{"cameraType", 0},
            {"distortionCoeff", {0.0015864927554503083, -0.006391937844455242, 0.0014326359378173947, -0.0006138950702734292}},
            {"extrinsics",
             {{"rotationMatrix",
               {{0.9999265074729919, 0.006867990363389254, -0.009992731735110283},
                {-0.006895299535244703, 0.9999725818634033, -0.00270105991512537},
                {0.00997390691190958, 0.002769764279946685, 0.9999464154243469}}},
              {"specTranslation", {{"x", 6.548969268798828}, {"y", 0.01233222708106041}, {"z", 0.2119242250919342}}},
              {"toCameraSocket", 3},
              {"translation", {{"x", 6.548969268798828}, {"y", 0.01233222708106041}, {"z", 0.2119242250919342}}}}},
            {"height", 1200},
            {"intrinsicMatrix", {{613.353271484375, 0.0, 863.0769653320312}, {0.0, 612.0604248046875, 535.8486328125}, {0.0, 0.0, 1.0}}},
            {"lensPosition", 0},
            {"specHfovDeg", 0.0},
            {"width", 1920}}},
          {1,
           {{"cameraType", 0},
            {"distortionCoeff", {0.005035185255110264, -0.006586757488548756, -0.011081146076321602, 0.007332072593271732}},
            {"extrinsics",
             {{"rotationMatrix", {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}},
              {"specTranslation", {{"x", 0.0}, {"y", -3.2509000301361084}, {"z", 0.0}}},
              {"toCameraSocket", 2},
              {"translation", {{"x", 0.0}, {"y", -3.2509000301361084}, {"z", 0.0}}}}},
            {"height", 1200},
            {"intrinsicMatrix", {{618.7698974609375, 0.0, 927.1336669921875}, {0.0, 617.28955078125, 548.0191040039062}, {0.0, 0.0, 1.0}}},
            {"lensPosition", 0},
            {"specHfovDeg", 0.0},
            {"width", 1920}}}}}};

    return calibJson;
}

static CalibrationHandler loadValidHandler() {
    return CalibrationHandler::fromJson(loadValidCalibJson());
}

TEST_CASE("Loading a JSON file that is not calibration data throws", "[CalibrationHandler][eepromToJsonFile]") {
    const TempDir tempDir;
    const auto path = tempDir.path / "calibration.json";

    std::ofstream(path) << R"({"foo":1})";
    REQUIRE_THROWS_WITH(CalibrationHandler(path), Catch::Matchers::ContainsSubstring("not calibration data"));

    std::ofstream(path) << "[]";
    REQUIRE_THROWS_WITH(CalibrationHandler(path), Catch::Matchers::ContainsSubstring("must contain a JSON object"));

    std::ofstream(path) << R"({"boardName":"DM9098","productName":"OAK-D-W","version":7})";
    REQUIRE(CalibrationHandler(path).getEepromData().boardName == "DM9098");

    CalibrationHandler empty;
    REQUIRE(empty.eepromToJsonFile(path));
    REQUIRE_NOTHROW(CalibrationHandler(path));

    CalibrationHandler calibration;
    addTestCamera(calibration, CameraBoardSocket::CAM_B);
    REQUIRE(calibration.eepromToJsonFile(path));
    const CalibrationHandler loaded(path);
    REQUIRE(loaded.eepromToJson() == calibration.eepromToJson());
}

TEST_CASE("Legacy calibration JSON loads and exports without distortion refinements", "[CalibrationHandler][eepromToJsonFile]") {
    auto legacyJson = loadValidCalibJson();
    legacyJson["version"] = 7;
    const auto fromJson = CalibrationHandler::fromJson(legacyJson, true);
    const TempDir tempDir;
    const auto path = tempDir.path / "legacy_calibration.json";
    std::ofstream(path) << legacyJson;
    const CalibrationHandler fromFile(path, true);

    CHECK(fromFile.getEepromData().distortionRefinements.empty());
    const auto exportedJson = fromJson.eepromToJson();
    CHECK_FALSE(exportedJson.contains("distortionRefinements"));
    CHECK(exportedJson == fromFile.eepromToJson());
    for(const auto& camera : legacyJson.at("cameraData")) {
        const auto socket = camera.at(0).get<CameraBoardSocket>();
        const auto& data = camera.at(1);
        CHECK(fromFile.getDefaultIntrinsics(socket)
              == std::make_tuple(data.at("intrinsicMatrix").get<std::vector<std::vector<float>>>(), data.at("width").get<int>(), data.at("height").get<int>()));
        CHECK(fromFile.getDistortionCoefficients(socket) == data.at("distortionCoeff").get<std::vector<float>>());
    }

    REQUIRE(fromFile.eepromToJsonFile(path));
    std::ifstream saved(path);
    CHECK(nlohmann::json::parse(saved) == exportedJson);
}

TEST_CASE("Distortion coefficients are padded with zeros to 14", "[setDistortionCoefficients][getDistortionCoefficients]") {
    auto handler = loadValidHandler();

    handler.setDistortionCoefficients(CameraBoardSocket::CAM_A, {0.1f, 0.2f, 0.3f, 0.4f, 0.5f});
    const std::vector<float> expected = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    REQUIRE(handler.getDistortionCoefficients(CameraBoardSocket::CAM_A) == expected);

    // The fisheye getter reads the first 4 coefficients, so fewer must not read out of bounds
    handler.setCameraType(CameraBoardSocket::CAM_A, CameraModel::Fisheye);
    handler.setDistortionCoefficients(CameraBoardSocket::CAM_A, {0.1f});
    REQUIRE(handler.getDistortionCoefficients(CameraBoardSocket::CAM_A) == std::vector<float>{0.1f, 0.0f, 0.0f, 0.0f});

    REQUIRE_THROWS_WITH(handler.setDistortionCoefficients(CameraBoardSocket::CAM_A, std::vector<float>(15, 0.0f)),
                        Catch::Matchers::ContainsSubstring("Too many distortion coefficients"));
}

TEST_CASE("Scaled camera intrinsics equal the camera matrix of the scaled frame", "[getCameraIntrinsics]") {
    auto handler = loadValidHandler();
    const auto [native, width, height] = handler.getDefaultIntrinsics(CameraBoardSocket::CAM_B);
    REQUIRE(width == 1920);
    REQUIRE(height == 1200);
    std::array<std::array<float, 3>, 3> intrinsics{};
    for(size_t row = 0; row < 3; ++row)
        for(size_t column = 0; column < 3; ++column) intrinsics[row][column] = native[row][column];
    const auto check = [&](int resizeWidth, int resizeHeight, bool keepAspectRatio, const ImgTransformation& frame) {
        CAPTURE(resizeWidth, resizeHeight, keepAspectRatio);
        const auto scaled = handler.getCameraIntrinsics(CameraBoardSocket::CAM_B, resizeWidth, resizeHeight, {}, {}, keepAspectRatio);
        const auto expected = frame.getIntrinsicMatrix();
        for(size_t row = 0; row < 2; ++row)
            for(size_t column = 0; column < 3; ++column) CHECK(scaled[row][column] == Catch::Approx(expected[row][column]).margin(1e-3));
    };
    check(640, 400, true, ImgTransformation(width, height, intrinsics).addScale(1 / 3.0f, 1 / 3.0f));
    check(640, 480, false, ImgTransformation(width, height, intrinsics).addScale(1 / 3.0f, 0.4f));
    check(640, 480, true, ImgTransformation(width, height, intrinsics).addScale(1 / 3.0f, 1 / 3.0f).addPadding(40, 40, 0, 0));
    check(960, 540, true, ImgTransformation(width, height, intrinsics).addScale(0.5f, 0.5f).addCrop(0, 30, 960, 540));
    const auto third = handler.getCameraIntrinsics(CameraBoardSocket::CAM_B, 640, 400);
    CHECK(third[0][2] == Catch::Approx((native[0][2] + 0.5f) / 3 - 0.5f));
    CHECK(third[1][2] == Catch::Approx((native[1][2] + 0.5f) / 3 - 0.5f));
}

TEST_CASE("CBA calibration handler updates a legacy single camera socket to a CBA socket", "[CBACalibrationHandler]") {
    dai::EepromData data;

    dai::CameraInfo cam;
    cam.width = 640;
    cam.height = 480;
    cam.lensPosition = 42;
    cam.specHfovDeg = 72.0f;

    data.cameraData[CameraBoardSocket::CAM_B] = cam;

    CBACalibrationHandler handler(data);
    const auto loaded = handler.getEepromData();

    REQUIRE(loaded.cameraData.size() == 1);
    auto cbaCameraData = loaded.cameraData.find(CameraBoardSocket::CBA);
    REQUIRE(cbaCameraData != loaded.cameraData.end());

    const auto& loadedCam = cbaCameraData->second;
    REQUIRE(loadedCam.width == cam.width);
    REQUIRE(loadedCam.height == cam.height);
    REQUIRE(loadedCam.lensPosition == cam.lensPosition);
    REQUIRE(loadedCam.specHfovDeg == cam.specHfovDeg);

    REQUIRE_THROWS_WITH(CBACalibrationHandler(dai::EepromData{}), Catch::Matchers::ContainsSubstring("exactly one cameraData entry"));
    data.cameraData[CameraBoardSocket::CAM_C] = cam;
    REQUIRE_THROWS_WITH(CBACalibrationHandler(data), Catch::Matchers::ContainsSubstring("exactly one cameraData entry"));
}
