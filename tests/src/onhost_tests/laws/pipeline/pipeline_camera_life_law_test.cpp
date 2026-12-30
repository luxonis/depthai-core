#include <fstream>

#include "pipeline_rig.hpp"
using Settings = std::map<std::string, Json>;  // Name of the remote call and its arguments

static dai::EepromData board(const std::string& name, const std::vector<Socket>& sockets = {}) {
    dai::EepromData e;
    e.boardName = name;
    for(const auto socket : sockets) e.cameraData[socket].extrinsics.toCameraSocket = Socket::AUTO;
    return e;
}
static void keepCalibration(FakeCamera& camera) {  // The camera gives the last calibration that it got
    camera.on("setCalibration", [&camera](const Json& args) {
        camera.on("getCalibration", Json{!args[0].is_null(), "no calibration", args[0].is_null() ? Json(dai::EepromData()) : args[0]});
        camera.on("isCalibrationAvailable", !args[0].is_null());
        return Json{true, ""};
    });
}

TEST_CASE("each setting of a pipeline reaches its camera with the start, also a setting that was made before there was a camera, and nothing else does") {
    const auto seed = seeds(3);
    Rand r(seed);
    const auto file = std::filesystem::temp_directory_path() / ("tuning-law-" + std::to_string(std::random_device{}()));
    enum { BEFORE, MASTER, SECOND } when = std::array{BEFORE, MASTER, SECOND}[seed % 3];
    const std::set<std::string> names{
        "setCameraTuningBlob", "setCameraSocketTuningBlobs", "setSippBufferSize", "setSippDmaBufferSize", "setXLinkChunkSize", "setCalibration"};
    std::array<FakeCamera, 2> cameras;
    dai::Pipeline p(false);
    std::vector<std::shared_ptr<dai::Device>> devices;
    const auto add = [&](FakeCamera& camera) {
        for(const auto& name : names) camera.on(name, Json());
        keepCalibration(camera);
        devices.push_back(p.addDevice(std::make_shared<dai::Device>(camera.info())));
    };
    if(when != BEFORE) add(cameras[0]);
    if(when == SECOND) add(cameras[1]);
    auto& camera = cameras[when == SECOND];
    const auto device = when == SECOND ? devices[1] : nullptr;
    Settings expected;  // For a tuning file its content
    for(int i = r.integer(12, 20); i > 0; --i) {
        const int kind = i <= 7 ? i - 1 : r.integer(0, 6), v = r.integer(1, 1 << 20);
        const auto data = board("board " + std::to_string(v));
        const auto socket = r.integer(0, 1) ? Socket::CAM_B : Socket::CAM_C;
        std::ofstream(file) << v;
        if(kind == 0) device ? p.setXLinkChunkSize(device, v) : p.setXLinkChunkSize(v), expected["setXLinkChunkSize"] = {v};
        if(kind == 1) device ? p.setSippBufferSize(device, v) : p.setSippBufferSize(v), expected["setSippBufferSize"] = {v};
        if(kind == 2) device ? p.setSippDmaBufferSize(device, v) : p.setSippDmaBufferSize(v), expected["setSippDmaBufferSize"] = {v};
        if(kind == 3) device ? p.setCameraTuningBlobPath(device, file) : p.setCameraTuningBlobPath(file), expected["setCameraTuningBlob"] = std::to_string(v);
        if(kind == 4) device ? p.setCameraTuningBlobPath(device, socket, file) : p.setCameraTuningBlobPath(socket, file);
        if(kind == 4) expected["setCameraTuningBlob " + std::to_string(static_cast<int>(socket))] = std::to_string(v);
        if(kind == 5) device ? p.setEepromData(device, data) : p.setEepromData(data);
        if(kind == 6) device ? p.setCalibrationData(device, dai::CalibrationHandler(data)) : p.setCalibrationData(dai::CalibrationHandler(data));
        if(kind < 5) continue;
        expected["setCalibration"] = {data};
        CHECK(Json((device ? p.getCalibrationData(device) : p.getCalibrationData()).getEepromData()) == Json(data));  // The next one replaces it
    }
    if(when == BEFORE) add(cameras[0]);
    p.create<Script>(devices.back())->setScript("x");
    p.start();
    Settings got;
    const auto assets = camera.assets();
    const auto content = [&](const std::string& uri, size_t size) {
        const auto& bytes = assets.at("/pipeline/" + uri.substr(std::string("asset:").size()));
        CHECK(bytes.size() == size);
        return std::string(bytes.begin(), bytes.end());
    };
    std::map<Socket, std::pair<std::string, size_t>> blobs;
    for(const auto& name : names) {
        if(when == SECOND) CHECK(cameras[0].calls(name).empty());
        for(const auto& call : camera.calls(name)) {
            if(name != "setCameraSocketTuningBlobs") got[name] = call.args;
            if(name == "setCameraSocketTuningBlobs")
                for(const auto& [socket, blob] : call.args[0].get<decltype(blobs)>()) blobs[socket] = blob;
        }
    }
    for(const auto& [socket, blob] : blobs) got["setCameraTuningBlob " + std::to_string(static_cast<int>(socket))] = content(blob.first, blob.second);
    if(auto it = got.find("setCameraTuningBlob"); it != got.end()) it->second = content(it->second[0], it->second[1]);
    CHECK(got == expected);
    std::filesystem::remove(file);
}

TEST_CASE("a pipeline has each camera one time, a node brings its camera, and a call for another camera is refused") {
    Rig all(3);  // Its pipeline is not used
    const auto first = all.devices[0], second = all.devices[1], other = all.devices[2];
    using Devices = std::vector<std::shared_ptr<dai::Device>>;
    dai::Pipeline p(false);
    const auto waiting = p.create<dai::node::ImageManip>();
    CHECK(p.getDevices().empty());
    p.addDevice(first);
    CHECK(waiting->getDevice() == first);
    const auto script = p.create<Script>(second);
    const auto manip = p.create<dai::node::ImageManip>();
    CHECK(manip->getDevice() == first);
    script->outputs["x"].link(manip->inputImage);
    CHECK((manip->inputImage.getSourceDevice() == second && manip->inputConfig.getSourceDevice() == nullptr));
    for(const auto& node : p.create<dai::node::DetectionNetwork>(second)->getAllNodes())
        CHECK(std::dynamic_pointer_cast<dai::DeviceNode>(node)->getDevice() == second);
    CHECK(p.getDevices() == Devices{first, second});
    all.cameras[1]->on("setNodeLogLevel", Json());
    script->setLogLevel(dai::LogLevel::INFO);
    CHECK(all.cameras[1]->lastArgs("setNodeLogLevel") == Json{script->id, dai::LogLevel::INFO});

    for(const auto& device : Devices{other, nullptr}) {
        CHECK_THROWS_AS(p.setXLinkChunkSize(device, 1), std::invalid_argument);
        CHECK_THROWS_AS(p.setBoardConfig(device, {}), std::invalid_argument);
        CHECK_THROWS_AS(p.setCameraTuningBlobPath(device, "/dev/null"), std::invalid_argument);
        CHECK_THROWS_AS(p.setCameraTuningBlobPath(device, Socket::CAM_A, "/dev/null"), std::invalid_argument);
        CHECK_THROWS_AS(p.getDeviceState(device), std::invalid_argument);
    }
    for(const auto& device : {second, first, other}) CHECK(p.addDevice(device) == device);
    CHECK(p.getDevices() == Devices{first, second, other});

    dai::Pipeline running(second);
    running.create<Script>()->setScript("x");
    running.start();
    CHECK_THROWS_WITH(running.addDevice(other), ContainsSubstring("running"));
    CHECK(running.addDevice(second) == second);
    running.stop();
    CHECK_THROWS_WITH(running.addDevice(std::make_shared<dai::Device>(all.cameras[1]->info())), ContainsSubstring("A different Device instance with id '"));
    CHECK(running.getDevices() == Devices{second});
}

TEST_CASE("a graph of calibrations reaches each camera or no camera") {
    // Camera bad refuses the graph, and then camera stuck refuses to go back. Camera 2 is not in the graph
    const auto [bad, stuck, before] = GENERATE(table<int, int, bool>({{-1, -1, true}, {0, 0, true}, {1, 0, false}, {2, -1, true}}));
    CAPTURE(bad, stuck, before);
    Rig rig(3);
    const auto graphOf = [&](float x) {
        dai::Extrinsics e({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {x, 0, 0}, Socket::CAM_A, dai::LengthUnit::METER);
        e.toDeviceId = rig.cameras[1]->id;
        return std::vector<dai::MultiDeviceExtrinsics>{{rig.cameras[0]->id, Socket::CAM_A, e}};
    };
    const auto first = graphOf(1), second = graphOf(2);
    const Json old = before ? Json(first) : Json(), now = second;
    const auto good = board("b", {Socket::CAM_A}), otherSocket = board("b", {Socket::CAM_B});
    for(int i = 0; i < 3; ++i) {
        rig.script(i);
        keepCalibration(*rig.cameras[i]);
        rig.devices[i]->setCalibration(i < 2 ? good : otherSocket);
        rig.cameras[i]->on("setMultiDeviceCalibration", [&now, i, bad = bad, stuck = stuck](const Json& args) {
            const bool refuse = i == (args[0] == now ? bad : stuck);
            return Json{!refuse, refuse ? "no space" : ""};
        });
    }
    if(before) rig.p.setMultiDeviceCalibration(first);
    rig.p.start();
    const auto check = [&](const Json& graph, int last, const std::vector<Json>& expected) {  // The graph now, and the calls to the cameras 0 to last
        CHECK(Json(rig.p.getMultiDeviceCalibration()) == graph);
        for(int i = 0; i < 3; ++i) {
            std::vector<Json> calls;
            for(const auto& call : rig.cameras[i]->calls("setMultiDeviceCalibration")) calls.push_back(call.args[0]);
            CHECK(calls == (i <= last ? expected : std::vector<Json>{}));
        }
    };
    check(old, 2, {});  // The schema has it
    for(const auto& camera : rig.cameras) CHECK(Json(camera->schema().globalProperties.multiDeviceCalibration) == old);
    if(bad >= 0) {
        const auto confirmed = [stuck = stuck, bad = bad](const std::string& e) {
            return (e.find("could not be confirmed") == std::string::npos) == (stuck != bad);
        };
        CHECK_THROWS_WITH(rig.p.setMultiDeviceCalibration(second),
                          ContainsSubstring(rig.cameras[bad]->id) && ContainsSubstring("no space") && Catch::Matchers::Predicate<std::string>(confirmed));
        check(old, bad, {now, old});
        return;
    }
    for(int i = 0; i < 2; ++i)
        for(const auto& wrong : {std::optional(otherSocket), std::optional<dai::EepromData>()}) {  // Not for the socket of the graph
            rig.devices[i]->setCalibration(wrong);
            CHECK_THROWS_WITH(rig.p.setMultiDeviceCalibration(second), ContainsSubstring(rig.cameras[i]->id));
            rig.devices[i]->setCalibration(good);
        }
    rig.p.setMultiDeviceCalibration(second);
    check(now, 2, {now});
    rig.p.clearMultiDeviceCalibration();
    check(Json(), 2, {now, Json()});
}
