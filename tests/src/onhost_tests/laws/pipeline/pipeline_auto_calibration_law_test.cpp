#include "pipeline_rig.hpp"
using dai::node::AutoCalibration;
using dai::node::Camera;
using Mode = dai::Pipeline::AutoCalibrationMode;

static dai::EepromData calibrated(int sensors) {  // Cameras B, C, D in a line. Each two of them are a stereo pair
    dai::CalibrationHandler c;
    for(int i = 0; i < sensors; ++i) {
        const auto socket = Socket(1 + i);
        c.setCameraIntrinsics(socket, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, 1280, 800);
        c.setDistortionCoefficients(socket, {0.1f, 0.2f, 0.3f, 0.4f, 0.5f});
        if(i > 0) c.setCameraExtrinsics(Socket(i), socket, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {-7.5, 0, 0}, {-7.5, 0, 0});
    }
    return c.getEepromData();
}
struct Stereo : Rig {
    std::vector<std::array<std::shared_ptr<Camera>, 2>> pairs;  // Left and right
    explicit Stereo(int sensors = 2, bool bothInPipeline = true) : Rig(0) {
        addPair(sensors, bothInPipeline);
    }
    void addPair(int sensors = 2, bool bothInPipeline = true) {
        auto& camera = add();
        std::vector<dai::CameraFeatures> features;
        for(int i = 0; i < sensors; ++i) features.push_back(FakeCamera::sensor(Socket(1 + i), dai::CameraSensorType::MONO, {{1280, 800}}));
        camera.on("getConnectedCameraFeatures", features);
        camera.setCalibration(dai::CalibrationHandler(calibrated(sensors)));
        const auto right = p.create<Camera>(devices.back())->build(Socket::CAM_C);  // Not in the order of the pair
        pairs.push_back({bothInPipeline ? p.create<Camera>(devices.back())->build(Socket::CAM_B) : nullptr, right});
    }
};
static std::vector<std::shared_ptr<AutoCalibration>> calibrators(const dai::Pipeline& p) {
    std::vector<std::shared_ptr<AutoCalibration>> found;
    for(const auto& node : p.getAllNodes())
        if(const auto n = std::dynamic_pointer_cast<AutoCalibration>(node)) found.push_back(n);
    return found;
}

TEST_CASE(
    "a pipeline gets an AutoCalibration exactly for each camera with one calibrated stereo pair that it uses, unless it is off or the program has its own") {
    enum Case { GOOD, NO_CALIBRATION, THREE_PAIRS, ONE_CAMERA_NODE, OWN };
    const auto [kind, mode] = GENERATE(table<Case, std::optional<Mode>>({{GOOD, std::nullopt},
                                                                         {GOOD, Mode::OFF},
                                                                         {GOOD, Mode::ON_START},
                                                                         {GOOD, Mode::CONTINUOUS},
                                                                         {NO_CALIBRATION, Mode::ON_START},
                                                                         {THREE_PAIRS, Mode::ON_START},
                                                                         {ONE_CAMERA_NODE, Mode::ON_START},
                                                                         {OWN, Mode::CONTINUOUS}}));
    CAPTURE(kind, mode);
    Stereo stereo(kind == THREE_PAIRS ? 3 : 2, kind != ONE_CAMERA_NODE);
    auto& p = stereo.p;
    const bool two = kind == GOOD && mode == Mode::CONTINUOUS;
    if(kind == NO_CALIBRATION) stereo.cameras[0]->on("getCalibration", Json::array({false, "none", dai::EepromData()}));
    if(two) stereo.addPair();
    if(kind == OWN) p.create<dai::node::DynamicCalibration>(stereo.devices[0]);
    if(mode) p.setAutoCalibrationMode(*mode);
    dai::WorldConstraints constraints;
    constraints.markerDistances.resize(1);  // Without marker numbers
    CHECK_THROWS(p.setAutoCalibrationWorldConstraints(constraints));
    constraints.markerDistances = {{1, 2, 0.5f}};
    p.setAutoCalibrationWorldConstraints(constraints);
    if(!two) p.clearAutoCalibrationWorldConstraints();
    p.build();
    const auto found = calibrators(p);
    REQUIRE(found.size() == (kind != GOOD || mode == Mode::OFF ? 0 : two ? 2 : 1));
    for(size_t i = 0; i < found.size(); ++i) {
        const auto& [left, right] = stereo.pairs[i];
        CHECK(found[i]->getDevice() == stereo.devices[i]);
        CHECK((found[i]->initialConfig->mode == dai::AutoCalibrationConfig::Mode::CONTINUOUS) == (mode == Mode::CONTINUOUS));
        CHECK(found[i]->initialConfig->flashCalibration);
        CHECK(found[i]->getWorldConstraints().has_value() == two);
        std::map<int64_t, std::string> inputs;
        for(const auto& c : p.getConnections())
            if(c.outputId == left->id || c.outputId == right->id) inputs[c.outputId] = c.inputName;
        CHECK(inputs == std::map<int64_t, std::string>{{left->id, "left"}, {right->id, "right"}});
    }
    CHECK_THROWS(p.setAutoCalibrationMode(Mode::OFF));  // Too late
    CHECK_THROWS(p.setAutoCalibrationWorldConstraints(constraints));
    CHECK_THROWS(p.clearAutoCalibrationWorldConstraints());
    CHECK_THROWS(p.enableDistortionRefinement());
    CHECK_THROWS(p.enablePipelineDebugging(true));
}

TEST_CASE("an automatic AutoCalibration may write to the flash only when the lenses in use have the distortion of the factory calibration") {
    const auto [change, socket] = GENERATE(table<std::string, Socket>({{"nothing", Socket::CAM_B},
                                                                       {"0.0000001", Socket::CAM_B},
                                                                       {"0.00001", Socket::CAM_B},
                                                                       {"0.00001", Socket::CAM_C},
                                                                       {"one more coefficient", Socket::CAM_C},
                                                                       {"another model", Socket::CAM_B},
                                                                       {"no camera", Socket::CAM_C},
                                                                       {"no factory calibration", Socket::CAM_C}}));
    CAPTURE(socket, change);
    Stereo stereo;
    auto& p = stereo.p;
    auto factory = calibrated(2);
    auto& lens = factory.cameraData[socket];
    if(change[0] == '0') lens.distortionCoeff[4] += std::stof(change);
    if(change == "one more coefficient") lens.distortionCoeff.push_back(0);
    if(change == "another model") lens.cameraType = dai::CameraModel::Fisheye;
    if(change == "no camera") factory.cameraData.erase(socket);
    stereo.cameras[0]->on("readFromEepromFactory", Json::array({change != "no factory calibration", "none", factory}));
    p.build();
    const auto found = calibrators(p);
    REQUIRE(found.size() == 1);
    CHECK(found[0]->initialConfig->flashCalibration == (change == "nothing" || change == "0.0000001"));
}

TEST_CASE("a pipeline refuses the distortion refinement exactly when a camera has one and a StereoDepth cannot apply it") {
    const auto [conflict, data] = GENERATE(table<std::string, std::string>({{"none", "no calibration"},
                                                                            {"mesh", "no calibration and no camera node"},
                                                                            {"mesh", "no refinement"},
                                                                            {"none", "refinement"},
                                                                            {"mesh", "refinement"},
                                                                            {"homography", "refinement"}}));
    CAPTURE(conflict, data);
    Stereo stereo;
    auto& p = stereo.p;
    auto eeprom = calibrated(2);
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4;
    refinement.gridBounds = {-0.7, -0.5, 0.7, 0.5};
    refinement.coefficients.assign(32, 0.01);
    if(data == "refinement") eeprom.distortionRefinements[Socket::CAM_C] = refinement;
    stereo.cameras[0]->on("getCalibration", Json::array({data.rfind("no calibration", 0) != 0, "none", eeprom}));
    const auto depth = p.create<dai::node::StereoDepth>(stereo.devices[0]);
    if(conflict == "mesh") depth->setMeshStep(16, 16), depth->loadMeshData(std::vector<uint8_t>(5000), std::vector<uint8_t>(5000));
    if(conflict == "homography") depth->enableDistortionCorrection(false);
    if(data == "no calibration and no camera node") p.remove(stereo.pairs[0][0]), p.remove(stereo.pairs[0][1]);
    p.setAutoCalibrationMode(Mode::OFF);
    p.enableDistortionRefinement();
    if(data == "no calibration") {  // The lens of each camera of the pipeline must be known
        CHECK_THROWS(p.start());
    } else if(data == "refinement" && conflict != "none") {
        CHECK_THROWS_WITH(p.start(), ContainsSubstring(conflict));
    } else {
        CHECK_NOTHROW(p.start());
    }
}

TEST_CASE("one pipeline with the environment", "[.]") {
    Stereo stereo;
    auto& p = stereo.p;
    if(std::getenv("LAW_API_OFF")) p.setAutoCalibrationMode(Mode::OFF);
    p.build();
    const auto found = calibrators(p);
    const std::string got = found.empty() ? "none" : found[0]->initialConfig->mode == dai::AutoCalibrationConfig::Mode::CONTINUOUS ? "continuous" : "on start";
    CHECK(got == mode());
}
TEST_CASE("DEPTHAI_AUTOCALIBRATION sets the mode in upper or lower case, a wrong value gives no AutoCalibration, and the program is stronger") {
    inNewProcesses({{"one pipeline with the environment",
                     {"DEPTHAI_AUTOCALIBRATION=Continuous LAW_MODE=continuous",
                      "DEPTHAI_AUTOCALIBRATION=on_start LAW_MODE='on start'",
                      "DEPTHAI_AUTOCALIBRATION=OFF LAW_MODE=none",
                      "DEPTHAI_AUTOCALIBRATION=always LAW_MODE=none",
                      "DEPTHAI_AUTOCALIBRATION=CONTINUOUS LAW_API_OFF=1 LAW_MODE=none"}}});
}
