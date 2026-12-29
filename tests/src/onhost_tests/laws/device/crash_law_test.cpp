#include "../../../helpers/fake_bootloader.hpp"
#include "depthai/device/CrashDump.hpp"
using dai::CrashDumpRVC2;

// The archive of each crash goes to this folder and not to the cache of the user
static const auto folder = [] {
    const auto f = std::filesystem::temp_directory_path() / ("crash_law_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(f);
    setenv("DEPTHAI_CRASHDUMP", f.c_str(), 1), setenv("DEPTHAI_WATCHDOG", std::to_string(watchdogLimit()).c_str(), 1);
    setenv("DEPTHAI_RECONNECT_TIMEOUT", "10000", 1);  // CTest gives 0 to all tests: no new connection
    return f;
}();
struct RemoveFolder {
    ~RemoveFolder() {
        std::filesystem::remove_all(folder);
    }
} static const removeFolder;

struct Crash {  // The dump in the memory of an RVC2 camera: it stays there until somebody reads it with "clear"
    std::atomic<bool> stored{false};
    CrashDumpRVC2::CrashReportCollection reports;
    explicit Crash(FakeCamera& camera, unsigned seed = 1) {
        Rand r(seed);
        reports.deviceId = camera.id, reports.depthaiCommitHash = std::to_string(r.g());
        reports.crashReports.resize(2);
        for(auto& c : reports.crashReports) {
            c.errorSource = text(r), c.crashedThreadId = r.g(), c.prints = {text(r), text(r), text(r)}, c.uptimeNs = r.g();
            c.threadCallstack.resize(1);
            c.threadCallstack[0].threadName = text(r), c.threadCallstack[0].callStack.resize(3);
        }
        camera.on("hasCrashDump", [this](const Json&) { return stored.load(); });
        camera.on("isRunning", [this](const Json&) { return !stored; });
        camera.on("getCrashDump", [this](const Json& args) {
            if(args.at(0) == true) stored = false;
            return Json(reports);
        });
        camera.on("getState", [this](const Json&) { return Json(reports); });
        camera.on("clearCrashDump", [this](const Json&) {
            stored = false;
            return Json();
        });
    }
};
static std::set<std::filesystem::path> archives() {
    std::set<std::filesystem::path> found;
    for(const auto& f : std::filesystem::directory_iterator(folder)) found.insert(f.path());
    return found;
}
struct Received {  // What the callback of the user got
    std::mutex mutex;
    std::vector<Json> all;
    std::function<void(std::shared_ptr<dai::CrashDump>)> callback = [this](const std::shared_ptr<dai::CrashDump>& d) {
        std::lock_guard<std::mutex> lock(mutex);
        all.push_back(std::dynamic_pointer_cast<CrashDumpRVC2>(d)->crashReports);
    };
};
static void requireArchive(const Json& reports) {
    const auto files = archives();
    REQUIRE(files.size() == 1);
    const auto loaded = dai::CrashDump::load(*files.begin());
    CHECK(Json(dynamic_cast<CrashDumpRVC2&>(*loaded).crashReports) == reports);
    std::filesystem::remove(*files.begin());
}

TEST_CASE("a crash dump that the camera has at the close comes to the user one time and is in the archive") {
    FakeCamera camera(X_LINK_MYRIAD_X);
    Crash crash(camera);
    Received received;
    const int form = GENERATE(0, 1, 2);  // With a callback, without it, with a callback that throws
    dai::Device device(camera.info());
    if(form == 0) device.registerCrashdumpCallback(received.callback);
    if(form == 1) device.registerCrashdumpCallback(received.callback), device.removeCrashdumpCallback();
    if(form == 2) {
        device.registerCrashdumpCallback([&](const std::shared_ptr<dai::CrashDump>& d) {
            received.callback(d);
            throw std::runtime_error("bad user");
        });
    }
    CHECK_FALSE(device.hasCrashed());
    crash.stored = true;
    device.close();
    CHECK(device.hasCrashed());
    CHECK_FALSE(crash.stored);
    CHECK(received.all == std::vector<Json>(form != 1, Json(crash.reports)));
    if(form != 2) requireArchive(crash.reports);
    CHECK(archives().empty());
}

TEST_CASE("a camera without a crash gives no callback and no archive") {
    FakeCamera camera(X_LINK_MYRIAD_X);
    Crash crash(camera);
    Received received;
    dai::Device device(camera.info());
    device.registerCrashdumpCallback(received.callback);
    CHECK(device.getCrashDump()->getPlatform() == dai::Platform::RVC2);
    CHECK(camera.calls("getCrashDump").empty());
    device.close();
    CHECK_FALSE(device.hasCrashed());
    CHECK(received.all.empty());
    CHECK(archives().empty());
}

TEST_CASE("the user can read the crash dump and the state of the camera, and only a clear removes the dump") {
    FakeCamera camera(X_LINK_MYRIAD_X);
    Crash crash(camera);
    dai::Device device(camera.info());
    crash.stored = true;
    const auto reports = [](const std::unique_ptr<dai::CrashDump>& d) { return Json(dynamic_cast<CrashDumpRVC2&>(*d).crashReports); };
    CHECK(reports(device.getCrashDump(false)) == Json(crash.reports));
    CHECK(crash.stored);
    CHECK(reports(device.getState()) == Json(crash.reports));
    CHECK_FALSE(crash.stored);  // The host clears what this request stored
    crash.stored = true;
    const auto dump = device.getCrashDump(true);
    CHECK(dump->deviceId == camera.id);
    CHECK_FALSE(crash.stored);
    CHECK(reports(device.getCrashDump(true)) == Json(CrashDumpRVC2::CrashReportCollection{}));
    FakeCamera rvc4;
    dai::Device other(rvc4.info());
    CHECK_THROWS(other.getState());
}

TEST_CASE("the crash dump of a camera that crashed and started again comes to the user one time", "[.]") {
    const int attempts = std::stoi(mode());
    if(std::filesystem::exists("/tmp/xlink.sock")) SKIP("/tmp/xlink.sock is on this PC: a search by id then also finds a local device that does not exist");
    FakeBootloader fake({0, 0, 28}, dai::bootloader::Type::NETWORK);
    Crash crash(fake.camera);
    Received received;
    const auto firmware = folder / "firmware.cmd";
    std::ofstream(firmware) << std::string(5000, 'x');
    {
        dai::Device device(fake.camera.info(), firmware);
        std::atomic<bool> again{false};
        device.setMaxReconnectionAttempts(
            attempts, [&](dai::DeviceBase::ReconnectionStatus s) { again = again || s == dai::DeviceBase::ReconnectionStatus::RECONNECTED; });
        device.registerCrashdumpCallback(received.callback);
        CHECK_FALSE(device.isClosed());
        fake.camera.drop();
        crash.stored = true;
        fake.camera.state = X_LINK_BOOTLOADER;
        fake.camera.restore();
        if(attempts) {
            REQUIRE(soon([&] { return again && device.getDeviceState() == dai::DeviceState::RUNNING; }));
            CHECK(device.getDeviceId() == fake.camera.id);
        } else {
            REQUIRE(soon([&] { return device.getDeviceState() == dai::DeviceState::FAILED; }));
        }
        device.close();
        CHECK(device.hasCrashed() == (attempts == 0));  // After a new connection the device works again
    }
    std::filesystem::remove(firmware);
    CHECK_FALSE(crash.stored);
    CHECK(received.all == std::vector<Json>{Json(crash.reports)});
    requireArchive(crash.reports);
}

TEST_CASE("a camera that crashed and started again") {  // Its bootloader has pauses of 1.25 s
    inNewProcesses({{"the crash dump of a camera that crashed and started again comes to the user one time", {"LAW_MODE=0", "LAW_MODE=2"}}});
}
