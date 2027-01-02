#include "../../../helpers/fake_camera.hpp"
#include "point_cloud_host.hpp"
using namespace dai::node;
using Sensor = dai::CameraSensorType;

namespace {
std::shared_ptr<dai::Device> openCamera(FakeCamera& camera, bool tof = false) {
    const std::vector<std::pair<int, int>> sizes = {{1280, 800}, {640, 400}};
    std::vector<dai::CameraFeatures> sensors;
    for(const auto socket : {Socket::CAM_B, Socket::CAM_C}) sensors.push_back(FakeCamera::sensor(socket, Sensor::MONO, sizes));
    sensors.push_back(FakeCamera::sensor(Socket::CAM_D, Sensor::COLOR, sizes));
    if(tof) sensors.push_back(FakeCamera::sensor(Socket::CAM_E, Sensor::TOF, {{1344, 7244}}));
    camera.on("getConnectedCameraFeatures", sensors);
    dai::EepromData eeprom;
    for(const auto& sensor : sensors) {
        auto& c = eeprom.cameraData[sensor.socket];
        c.width = 1280, c.height = 800, c.intrinsicMatrix = {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}};
        c.extrinsics = dai::Extrinsics(toMat4(Matx44d::eye()), sensor.socket == Socket::CAM_B ? Socket::AUTO : Socket::CAM_B);
    }
    camera.setCalibration(dai::CalibrationHandler(eeprom));
    camera.on("isNeuralDepthSupported", true), camera.on("hasGPU", false);
    camera.on("getSupportedDeviceModels", std::vector<dai::DeviceModelZoo>{});
    return std::make_shared<dai::Device>(camera.info());
}
}  // namespace

TEST_CASE("RGBD gets each depth source aligned to its own colour picture, and no picture goes from the host back to the camera") {
    const bool rvc4 = GENERATE(true, false), hasTof = GENERATE(false, true);
    const std::string source = GENERATE("auto", "stereo", "neural", "tof", "depth");
    const auto fps = rvc4 == hasTof ? std::optional<float>(20) : std::nullopt;
    if(source == "tof" && !hasTof) return;
    CAPTURE(rvc4, source, hasTof, fps.has_value());
    FakeCamera camera(rvc4 ? X_LINK_RVC4 : X_LINK_MYRIAD_X);
    dai::Pipeline p(openCamera(camera, hasTof));
    const auto rgbd = p.create<RGBD>();
    if(source == "neural" && !rvc4) {
        CHECK_THROWS_AS(p.create<NeuralDepth>(), std::runtime_error);
        return;
    }
    if(source == "auto") {
        rgbd->build(true, StereoDepth::PresetMode::DEFAULT, {640, 400}, fps);
    } else {
        const auto color = p.create<Camera>()->build(Socket::CAM_D);
        DepthSource depth;
        if(source == "stereo") depth = p.create<StereoDepth>()->build(true);
        if(source == "neural") depth = std::shared_ptr<NeuralDepth>(p.create<NeuralDepth>());
        if(source == "tof") depth = p.create<ToF>()->build();
        if(source == "depth") depth = p.create<Depth>()->build(hasTof ? Depth::Algorithm::TOF : Depth::Algorithm::STEREO, fps);
        rgbd->build(color, depth, {640, 400}, fps);
    }
    const auto connections = p.getConnections();
    for(const auto& c : connections) CHECK((!p.getNode(c.outputId)->runOnHost() || p.getNode(c.inputId)->runOnHost()));
    const auto linkTo = [&](dai::Node::Id node, const std::string& input) {
        const auto is = [&](const auto& c) { return c.inputId == node && c.inputName == input; };
        REQUIRE(std::count_if(connections.begin(), connections.end(), is) == 1);
        return *std::find_if(connections.begin(), connections.end(), is);
    };
    const auto color = linkTo(rgbd->sync->id, "inColorSync"), depth = linkTo(rgbd->sync->id, "inDepthSync"), target = linkTo(depth.outputId, "inputAlignTo");
    CHECK((target.outputId == color.outputId && target.outputName == color.outputName));
    const auto colorCamera = std::dynamic_pointer_cast<Camera>(p.getNode(color.outputId));
    CHECK(colorCamera->getBoardSocket() == Socket::CAM_D);
    CHECK((colorCamera->getMaxRequestedWidth() == 640 && colorCamera->getMaxRequestedHeight() == 400));
    CHECK(colorCamera->properties.outputRequests.at(0).enableUndistortion == true);
    if(fps) CHECK(colorCamera->getMaxRequestedFps() == *fps);
    std::string from = p.getNode(depth.outputId)->getName();
    if(from == "ImageAlign") from = p.getNode(linkTo(depth.outputId, "input").outputId)->getName();
    const bool tof = source == "tof" || (hasTof && (source == "auto" || source == "depth"));
    CHECK((from == (source == "neural" ? "NeuralDepth" : tof ? "ToF" : "StereoDepth") || (tof && from == "ImageFilters")));
    if(tof) CHECK(rgbd->sync->getSyncThreshold() == std::chrono::milliseconds(fps ? 25 : 16));
}

TEST_CASE("a node that the platform cannot run goes to the host or is refused") {
    const bool rvc4 = GENERATE(true, false);
    FakeCamera camera(rvc4 ? X_LINK_RVC4 : X_LINK_MYRIAD_X);
    dai::Pipeline p(openCamera(camera));
    const auto align = p.create<Align>();
    align->buildStage1();
    CHECK(align->runOnHost() == !rvc4);
    const auto cloud = p.create<PointCloud>();
    cloud->sync->setRunOnHost(true);
    CHECK_NOTHROW(p.getPipelineSchema());
    cloud->setRunOnHost(false), cloud->sync->setRunOnHost(false);
    if(rvc4) {
        CHECK_NOTHROW(p.create<Vpp>());
        CHECK_NOTHROW(p.getPipelineSchema());
    } else {
        CHECK_THROWS_AS(p.create<Vpp>(), std::runtime_error);
        CHECK_THROWS_AS(p.getPipelineSchema(), std::runtime_error);
    }
}

TEST_CASE("the depth of two cameras is synchronized on the host, because only the host knows both clocks") {
    using Source = Sync::TimestampSource;
    const bool onHost = GENERATE(false, true);
    const std::string other = GENERATE("same camera", "other camera", "host");
    const auto source = GENERATE(Source::DEFAULT, Source::SYSTEM);
    if(other != "other camera" && (onHost || source != Source::DEFAULT)) return;
    CAPTURE(onHost, other, source);
    FakeCamera first, second;
    dai::Pipeline p(false);
    const auto a = p.addDevice(openCamera(first)), b = p.addDevice(openCamera(second));
    const auto cloud = p.create<PointCloud>(a);
    cloud->setRunOnHost(onHost);
    cloud->sync->setTimestampSource(source);
    p.create<Camera>(a)->build(Socket::CAM_B)->requestOutput({640, 400})->link(cloud->inputDepth);
    auto& input = cloud->getDepthInput("second");
    if(other == "host")
        input.createInputQueue();
    else
        p.create<Camera>(other == "same camera" ? a : b)->build(Socket::CAM_C)->requestOutput({640, 400})->link(input);
    const auto queue = cloud->outputPointCloud.createOutputQueue();
    p.build();
    CHECK(cloud->sync->runOnHost() == (onHost || (other == "other camera" && source == Source::DEFAULT)));
}

TEST_CASE("the calibration comes from the device of the frame, a frame without a device belongs to the device of the node") {
    Rand r(1);
    FakeCamera cameras[2];
    Matx44d bToA[2];
    dai::DeviceProperties properties;
    const auto calibrate = [&](int d) {
        dai::EepromData eeprom;
        eeprom.cameraData[Socket::CAM_A].extrinsics.toCameraSocket = Socket::AUTO;
        eeprom.cameraData[Socket::CAM_B].extrinsics = dai::Extrinsics(toMat4(scaled(bToA[d] = pose(r, 100), 0.1)), Socket::CAM_A);
        cameras[d].setCalibration(dai::CalibrationHandler(eeprom));
        cameras[d].on("getProperties", properties);
    };
    std::vector<std::shared_ptr<dai::Device>> devices;
    for(int d = 0; d < 2; ++d) calibrate(d), devices.push_back(std::make_shared<dai::Device>(cameras[d].info()));
    Host host(devices);
    host.node->setLogLevel(dai::LogLevel::WARN);
    const Logs logs;
    const bool named = GENERATE(false, true);
    named ? host.node->setTargetCoordinateSystem(cameras[1].id, Socket::CAM_B) : host.node->setTargetCoordinateSystem(Socket::CAM_B);
    const auto T = pose(r, 100);
    const Scene s(r, 9, 7);
    const auto from = [&](const std::string& device) { return std::vector<Input>{{"", s, extrinsicsOf(T, Socket::CAM_A, device)}}; };
    for(const int d : {1, 0, 1}) {
        const auto unnamed = host.cloud(from(""));
        CHECK(wrongPoints(from(""), *unnamed, {bToA[1].inv() * T}, 1, false) == 0);
        CHECK(unnamed->getTransformation().getExtrinsics().toDeviceId == (named ? cameras[1].id : ""));
        if(d == 0 && named) continue;
        const auto check = [&] { CHECK(wrongPoints(from(cameras[d].id), *host.cloud(from(cameras[d].id)), {bToA[d].inv() * T}, 1, false) == 0); };
        check();
        ++properties.eepromId;
        calibrate(1);
        check();
    }
    if(named) return;
    host.send(from("unknown"));
    logs.wait("device 'unknown' is not part of the pipeline");
}
