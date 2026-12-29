#include <limits>

#include "../../../helpers/fake_helpers.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
using dai::Device;

static void setXLinkRateLimitWithNumbers(Device& device, int maxRateBytesPerSecond, int burstSize, int waitUs) {
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    device.setXLinkRateLimit(maxRateBytesPerSecond, burstSize, waitUs);
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
}

struct Row {
    std::string call;
    Json value;                        // What the camera answers
    std::function<Json(Device&)> get;  // The same value again
    Json args = Json::array();         // What the host must send
};

static std::vector<Row> getters(Rand& r) {
    const auto i = [&] { return static_cast<int>(r.g() >> 1); };
    const auto f = [&] { return static_cast<float>(r.real(-100, 100)); };
    const auto big = [&] { return static_cast<int64_t>(r.g()) << 20; };
    const auto flag = [&] { return r.integer(0, 1) == 1; };
    const auto socket = Socket(r.integer(0, 5));
    const auto level = [&] { return dai::LogLevel(r.integer(0, 6)); };
    const auto memory = [&] { return dai::MemoryInfo{big(), big(), big()}; };
    const auto cpu = [&] { return dai::CpuUsage{f(), i()}; };
    const std::string version = std::to_string(r.integer(0, 99)) + "." + std::to_string(r.integer(0, 99)) + "." + std::to_string(r.integer(0, 99));
    dai::DeviceProperties properties;
    properties.xlinkChunkSize = i(), properties.sippBufferSize = r.g(), properties.cameraTuningBlobUri = text(r);
    const int64_t node = i();
    const bool force = flag();
    const auto drivers = std::vector<std::tuple<std::string, int, int>>{{text(r), i(), i()}, {text(r), i(), i()}};
    return {
        {"getConnectedCameras", std::vector<Socket>{Socket::CAM_C, socket}, [](Device& d) { return Json(d.getConnectedCameras()); }},
        {"getConnectionInterfaces",
         std::vector<dai::ConnectionInterface>{dai::ConnectionInterface(r.integer(0, 2))},
         [](Device& d) { return Json(d.getConnectionInterfaces()); }},
        {"getConnectedCameraFeatures",
         std::vector<dai::CameraFeatures>{FakeCamera::sensor(socket, dai::CameraSensorType(r.integer(0, 3)), {{i(), i()}, {i(), i()}})},
         [](Device& d) { return Json(d.getConnectedCameraFeatures()); }},
        {"getCameraSensorNames",
         std::map<Socket, std::string>{{socket, text(r)}, {Socket::CAM_H, text(r)}},
         [](Device& d) {
             const auto names = d.getCameraSensorNames();
             return Json(std::map<Socket, std::string>(names.begin(), names.end()));
         }},
        {"getConnectedIMU", "BMI" + text(r), [](Device& d) { return Json(d.getConnectedIMU()); }},
        {"getExternalFrameSyncRole", dai::ExternalFrameSyncRole(r.integer(-1, 2)), [](Device& d) { return Json(d.getExternalFrameSyncRole()); }},
        {"getIMUFirmwareVersion", version, [](Device& d) { return Json(d.getIMUFirmwareVersion().toString()); }},
        {"getEmbeddedIMUFirmwareVersion", version, [](Device& d) { return Json(d.getEmbeddedIMUFirmwareVersion().toString()); }},
        {"startIMUFirmwareUpdate", flag(), [=](Device& d) { return Json(d.startIMUFirmwareUpdate(force)); }, Json::array({force})},
        {"getIMUFirmwareUpdateStatus", std::tuple<bool, float>{flag(), f()}, [](Device& d) { return Json(d.getIMUFirmwareUpdateStatus()); }},
        {"getDdrUsage", memory(), [](Device& d) { return Json(d.getDdrMemoryUsage()); }},
        {"getCmxUsage", memory(), [](Device& d) { return Json(d.getCmxMemoryUsage()); }},
        {"getLeonCssHeapUsage", memory(), [](Device& d) { return Json(d.getLeonCssHeapUsage()); }},
        {"getLeonMssHeapUsage", memory(), [](Device& d) { return Json(d.getLeonMssHeapUsage()); }},
        {"getChipTemperature", dai::ChipTemperature{f(), f(), f(), f(), f()}, [](Device& d) { return Json(d.getChipTemperature()); }},
        {"getLeonCssCpuUsage", cpu(), [](Device& d) { return Json(d.getLeonCssCpuUsage()); }},
        {"getLeonMssCpuUsage", cpu(), [](Device& d) { return Json(d.getLeonMssCpuUsage()); }},
        {"getProcessMemoryUsage", big(), [](Device& d) { return Json(d.getProcessMemoryUsage()); }},
        {"getUsbSpeed", dai::UsbSpeed(r.integer(0, 5)), [](Device& d) { return Json(d.getUsbSpeed()); }},
        {"isNeuralDepthSupported", flag(), [](Device& d) { return Json(d.isNeuralDepthSupported()); }},
        {"hasGPU", flag(), [](Device& d) { return Json(d.hasGPU()); }},
        {"hasGPU", flag(), [](Device& d) { return Json(d.isGpuStereoSupported()); }},
        {"getSupportedDeviceModels",
         std::vector<dai::DeviceModelZoo>{dai::DeviceModelZoo(r.integer(0, 5)), dai::DeviceModelZoo::NEURAL_DEPTH_768X480},
         [](Device& d) { return Json(d.getSupportedDeviceModels()); }},
        {"isPipelineRunning", flag(), [](Device& d) { return Json(d.isPipelineRunning()); }},
        {"getLogLevel", level(), [](Device& d) { return Json(d.getLogLevel()); }},
        {"getNodeLogLevel", level(), [=](Device& d) { return Json(d.getNodeLogLevel(node)); }, Json::array({node})},
        {"getProperties", properties, [](Device& d) { return Json(d.getProperties()); }},
        {"getXLinkChunkSize", i(), [](Device& d) { return Json(d.getXLinkChunkSize()); }},
        {"getEthernetLinkSpeed", i(), [](Device& d) { return Json(d.getEthernetLinkSpeed()); }, Json::array({""})},
        {"getEthernetLinkDuplex", i(), [](Device& d) { return Json(d.getEthernetLinkDuplex()); }},
        {"getEmmcMemorySize", big(), [](Device& d) { return Json(d.getEmmcMemorySize()); }},
        {"getFlashMemorySize", static_cast<uint64_t>(big()), [](Device& d) { return Json(d.getFlashMemorySize()); }},
        {"getIrDrivers", drivers, [](Device& d) { return Json(d.getIrDrivers()); }},
        {"hasCrashDump", flag(), [](Device& d) { return Json(d.hasCrashDump()); }},
        {"getSystemInformationLoggingRate", f(), [](Device& d) { return Json(d.getSystemInformationLoggingRate()); }},
        {"isEepromAvailable", flag(), [](Device& d) { return Json(d.isEepromAvailable()); }, Json::array({Socket::AUTO})},
        {"isEepromAvailable", flag(), [=](Device& d) { return Json(d.isCBAEepromAvailable(socket)); }, Json::array({socket})},
        {"isCalibrationAvailable", flag(), [](Device& d) { return Json(d.isCalibrationAvailable()); }},
        {"recordStoreList",
         Json::array({Json::array({text(r), big(), -big(), flag(), text(r)}), Json::array({text(r), 0, 1, flag(), text(r)})}),
         [](Device& d) {
             Json rows = Json::array();
             for(const auto& x : d.listRecordings()) rows.push_back(Json::array({x.name, x.sizeBytes, x.createdMs, x.complete, x.absolutePath}));
             return rows;
         }},
        {"replayCacheInfo",
         Json::array({big(), big(), Json::array({Json::array({text(r), 1, text(r), big(), big(), flag()}), Json::array({"", 0, "", 0, 0, flag()})})}),
         [](Device& d) {
             const auto info = d.getReplayCacheInfo();
             Json rows = Json::array();
             for(const auto& x : info.entries) rows.push_back(Json::array({x.key, static_cast<int>(x.kind), x.sourceHash, x.sizeBytes, x.lastUseMs, x.inUse}));
             return Json::array({info.limitBytes, info.usedBytes, rows});
         }},
    };
}

TEST_CASE("a getter of the device gives the value that the device sent, and an error of the device is an exception with its text") {
    FakeCamera camera;
    Device device(camera.info());
    for(unsigned seed = 0; seed < 3; ++seed) {
        Rand r(seed);
        for(const auto& row : getters(r)) {
            CAPTURE(seed, row.call);
            camera.on(row.call, row.value);
            CHECK(row.get(device) == row.value);
            CHECK(camera.lastArgs(row.call) == row.args);
            const auto why = "why " + text(r);
            camera.on(row.call, [&](const Json&) -> Json { throw std::runtime_error(why); });
            CHECK_THROWS_WITH(row.get(device), Catch::Matchers::ContainsSubstring(why) && Catch::Matchers::ContainsSubstring(row.call));
            camera.on(row.call, [&](const Json&) -> Json { throw FakeCamera::RawError{why}; });
            CHECK_THROWS_WITH(row.get(device), Catch::Matchers::ContainsSubstring(why) && Catch::Matchers::ContainsSubstring(row.call));
        }
    }
    CHECK_FALSE(device.isClosed());
}

TEST_CASE("a setter of the device sends exactly its arguments, and an error of the device is an exception with its text") {
    FakeCamera camera;
    Device device(camera.info());
    struct Setter {
        std::string call;
        Json args;
        std::function<Json()> set;  // Null when the function returns nothing
        Json answer = {};
    };
    for(unsigned seed = 0; seed < 3; ++seed) {
        Rand r(seed);
        const int a = static_cast<int>(r.g() >> 1), b = static_cast<int>(r.g() >> 1), c = static_cast<int>(r.g() >> 1);
        const float f = static_cast<float>(r.real(0, 1)), g = static_cast<float>(r.real(0, 1));
        const bool flag = r.integer(0, 1);
        const auto socket = Socket(r.integer(0, 5));
        const auto level = dai::LogLevel(r.integer(0, 6));
        const auto uri = text(r), name = "recording-" + std::to_string(a);
        const auto good = Json::array({true, ""});
        const auto role = dai::ExternalFrameSyncRole(r.integer(-1, 2));
        const std::unordered_map<Socket, std::pair<std::string, uint32_t>> blobs = {{Socket::CAM_A, {uri, 7}},
                                                                                    {Socket::CAM_B, {"b", static_cast<uint32_t>(a)}}};
        const std::vector<dai::CameraFeatures> features = {FakeCamera::sensor(socket, dai::CameraSensorType::MONO, {{a, b}})};
        const auto calibration = eeprom(r, {Socket::CAM_A, Socket::CAM_B});
        dai::DeviceProperties properties;
        properties.xlinkChunkSize = a;
        const std::vector<Setter> setters = {
            {"setExternalFrameSyncRole", {role}, [&] { return Json(device.setExternalFrameSyncRole(role)); }, good},
            {"setExternalStrobeRelativeLimits", {f, g}, [&] { return Json(device.setExternalStrobeRelativeLimits(f, g)); }, good},
            {"setExternalStrobeEnable", {flag}, [&] { return device.setExternalStrobeEnable(flag), Json(); }},
            {"setExternalStrobeEnableExposureMaster", {socket}, [&] { return device.setExternalStrobeEnable(socket), Json(); }},
            {"setLogLevel", {level}, [&] { return device.setLogLevel(level), Json(); }},
            {"setNodeLogLevel", {a, level}, [&] { return device.setNodeLogLevel(a, level), Json(); }},
            {"setProperties", {properties}, [&] { return device.setProperties(properties), Json(); }},
            {"setCameraTuningBlob", {uri, a}, [&] { return device.setCameraTuningBlob(uri, static_cast<uint32_t>(a)), Json(); }},
            {"setCameraSocketTuningBlobs", {blobs}, [&] { return device.setCameraSocketTuningBlobs(blobs), Json(); }},
            {"setCameraSocketTuningBlobs",
             Json::array({Json::array({Json::array({socket, Json::array({uri, a})})})}),
             [&] { return device.setCameraSocketTuningBlob(socket, uri, static_cast<uint32_t>(a)), Json(); }},
            {"setXLinkChunkSize", {a}, [&] { return device.setXLinkChunkSize(a), Json(); }},
            {"setSippBufferSize", {a}, [&] { return device.setSippBufferSize(a), Json(); }},
            {"setSippDmaBufferSize", {a}, [&] { return device.setSippDmaBufferSize(a), Json(); }},
            {"setXLinkRateLimit", {a, b, c}, [&] { return device.setXLinkRateLimit(a, b, std::chrono::microseconds(c)), Json(); }},
            {"setXLinkRateLimit", {a, b, c}, [&] { return setXLinkRateLimitWithNumbers(device, a, b, c), Json(); }},
            {"setXLinkRateLimit", {a, b, std::numeric_limits<int>::max()}, [&] { return device.setXLinkRateLimit(a, b, std::chrono::hours(1000)), Json(); }},
            {"setIrLaserDotProjectorBrightness", {f, a, true}, [&] { return Json(device.setIrLaserDotProjectorIntensity(f, a)); }, flag},
            {"setIrFloodLightBrightness", {f, a, true}, [&] { return Json(device.setIrFloodLightIntensity(f, a)); }, flag},
            {"setTimesync", {a, b, flag}, [&] { return device.setTimesync(std::chrono::milliseconds(a), b, flag), Json(); }},
            {"setTimesync", {10, b, flag}, [&] { return device.setTimesync(10ms, b, flag), Json(); }},
            {"setTimesync", {5000, 10, true}, [&] { return device.setTimesync(true), Json(); }},  // The documentation of DeviceBase::setTimesync
            {"setTimesync", {1000, 0, false}, [&] { return device.setTimesync(false), Json(); }},
            {"setSystemInformationLoggingRate", {f}, [&] { return device.setSystemInformationLoggingRate(f), Json(); }},
            {"flashBootHeader", Json::array(), [&] { return device.flashBootHeader(), Json(); }},
            {"flashUsbRecoveryBootHeader", Json::array(), [&] { return device.flashUsbRecoveryBootHeader(), Json(); }},
            {"overrideCameraFeatures", {features, uri}, [&] { return device.overrideCameraFeatures(features, uri), Json(); }},
            {"setReplayCacheLimit", {a}, [&] { return device.setReplayCacheLimit(static_cast<uint64_t>(a)), Json(); }},
            {"clearReplayCache", Json::array(), [&] { return device.clearReplayCache(), Json(); }},
            {"deleteRecording", {name}, [&] { return device.deleteRecording(name), Json(); }},
            {"setCalibration", {calibration}, [&] { return device.setCalibration(calibration), Json(); }, good},
            {"setCalibration", {calibration}, [&] { return device.setCalibration(dai::CalibrationHandler(calibration)), Json(); }, good},
        };
        const std::map<std::string, std::string> other = {
            {"setReplayCacheLimit", "replayCacheSetLimit"}, {"clearReplayCache", "replayCacheClear"}, {"deleteRecording", "recordStoreDelete"}};
        for(const auto& s : setters) {
            const auto call = other.count(s.call) ? other.at(s.call) : s.call;
            CAPTURE(seed, call);
            camera.on(call, s.answer);
            const auto result = s.set();
            if(!result.is_null()) CHECK(result == s.answer);
            CHECK(camera.calls().back().name == call);
            CHECK(camera.lastArgs(call) == s.args);
            const auto why = "why " + text(r);
            camera.on(call, [&](const Json&) -> Json { throw std::runtime_error(why); });
            CHECK_THROWS_WITH(s.set(), Catch::Matchers::ContainsSubstring(why));
        }
        CHECK_THROWS_AS(device.setTimesync(9ms, b, flag), std::invalid_argument);
    }
}

TEST_CASE("the flash is read and written in sectors, and holds what was written") {
    constexpr size_t SECTOR = 64 * 1024, SIZE = 5 * SECTOR;
    FakeCamera camera;
    Device device(camera.info());
    Rand r(1);
    auto flash = bytes(r, SIZE), model = flash;
    camera.on("getFlashMemorySize", SIZE);
    camera.on("flashRead", [&](const Json& args) {
        const size_t size = args.at(0), offset = args.at(1);
        if(size > SECTOR || offset + size > SIZE) throw std::runtime_error("bad read");
        return Json(std::vector<uint8_t>(flash.begin() + offset, flash.begin() + offset + size));
    });
    camera.on("flashWrite", [&](const Json& args) {
        const auto data = args.at(0).get<std::vector<uint8_t>>();
        const size_t offset = args.at(1);
        if(data.empty() || offset / SECTOR != (offset + data.size() - 1) / SECTOR) throw std::runtime_error("bad write");
        std::copy(data.begin(), data.end(), flash.begin() + offset);
        return Json();
    });
    for(int n = 0; n < 8; ++n) {
        const size_t offset = n % 3 == 0 ? SECTOR * r.integer(0, 2) : r.integer(0, 3 * SECTOR);
        const size_t size = n == 0 ? 0 : n == 1 ? SIZE - offset : n % 3 == 0 ? SECTOR : r.integer(1, 2 * SECTOR);
        CAPTURE(offset, size);
        const auto data = bytes(r, size);
        device.flashWrite(data, static_cast<uint32_t>(offset));
        std::copy(data.begin(), data.end(), model.begin() + offset);
        CHECK((flash == model));
        const size_t from = r.integer(0, SIZE), count = r.integer(0, static_cast<int>(SIZE - from));
        CHECK((device.flashRead(uint32_t(count), uint32_t(from)) == std::vector<uint8_t>(model.begin() + from, model.begin() + from + count)));
    }
    const auto calls = camera.calls("flashWrite").size();
    CHECK_THROWS(device.flashWrite(bytes(r, 100), SIZE - 99));
    CHECK(camera.calls("flashWrite").size() == calls);
}
