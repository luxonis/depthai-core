#include <httplib.h>

#include "../../../helpers/fake_helpers.hpp"
#include "depthai/build/version.hpp"

struct FakeGate {  // The service on an RVC4 camera that starts the firmware
    FakeCamera camera{X_LINK_RVC4};
    std::mutex mutex;
    std::vector<std::string> requests;
    Json body;  // Of the last request for a session
    std::string upload, state = "NONE", createError, startError, version = "0.0.30", crash = "a crash";
    bool hasFirmware = true;
    int destroyedPolls = 0;  // For how many polls the session is DESTROYED before it is STOPPED
    int number = 0;

    FakeGate() {
        camera.state = X_LINK_GATE;
        const auto add = [this](const httplib::Request& r) { requests.push_back(r.method + " " + r.path); };
        const std::string sessions = "/api/v1/sessions";
        server.Get("/api/v1/version", [=](const httplib::Request&, httplib::Response& a) {
            std::lock_guard<std::mutex> lock(mutex);
            a.set_content(Json{{"version_gate", version}, {"version_os", "1.50.0"}}.dump(), "application/json");
        });
        server.Post(sessions, [=](const httplib::Request& r, httplib::Response& a) {
            std::lock_guard<std::mutex> lock(mutex);
            add(r);
            body = Json::parse(r.body);
            if(!createError.empty()) return a.status = 500, a.set_content(createError + "\n", "text/plain");
            state = "CREATED";
            a.set_content(Json{{"id", "s" + std::to_string(++number)}, {"fwp_exists", hasFirmware}}.dump(), "application/json");
        });
        server.Post(sessions + "/([^/]+)/(fwp|start|destroy)", [=](const httplib::Request& r, httplib::Response& a) {
            std::lock_guard<std::mutex> lock(mutex);
            add(r);
            if(r.matches[1] != "s" + std::to_string(number)) return a.status = 404, a.set_content("no such session", "text/plain");
            if(r.matches[2] == "fwp") upload = r.get_file_value("file").content;
            if(r.matches[2] == "start" && !startError.empty()) return a.status = 500, a.set_content(startError + " \r\n", "text/plain");
            if(r.matches[2] == "start") state = "RUNNING";
            if(r.matches[2] == "destroy") state = "DESTROYED";
            a.set_content("ok", "text/plain");
        });
        server.Get(sessions + "/([^/]+)", [=](const httplib::Request& r, httplib::Response& a) {
            std::lock_guard<std::mutex> lock(mutex);
            if(r.matches[1] != "s" + std::to_string(number)) return a.status = 404, a.set_content("no such session", "text/plain");
            if(state == "DESTROYED" && destroyedPolls-- <= 0) state = "STOPPED";
            a.set_content(Json{{"state", state}}.dump(), "application/json");
        });
        server.Get(sessions + "/([^/]+)/core_dump", [=](const httplib::Request& r, httplib::Response& a) {
            std::lock_guard<std::mutex> lock(mutex);
            add(r);
            if(crash.empty()) return a.status = 404, a.set_content("no dump", "text/plain");
            a.set_header("X-Filename", "crash.tar.gz");
            a.set_content(crash, "application/octet-stream");
        });
        if(!server.bind_to_port(camera.ip, 11492)) throw std::runtime_error("no port for the gate");
        thread = std::thread([this] { server.listen_after_bind(); });
        server.wait_until_ready();
    }
    ~FakeGate() {
        server.stop();
        thread.join();
    }
    std::vector<std::string> log() {
        std::lock_guard<std::mutex> lock(mutex);
        return requests;
    }

   private:
    httplib::Server server;
    std::thread thread;
};
using Log = std::vector<std::string>;
static const std::string S = "/api/v1/sessions";

TEST_CASE("a device with a gate starts one session, ends it at the close and waits for its end") {
    FakeGate gate;
    gate.destroyedPolls = GENERATE(0, 5);
    for(int n = 1; n <= 3; ++n) {
        const auto session = S + "/s" + std::to_string(n);
        gate.requests.clear();
        dai::Device device(gate.camera.info());
        CHECK(device.getDeviceId() == gate.camera.id);
        CHECK(gate.log() == Log{"POST " + S, "POST " + session + "/start"});
        CHECK(gate.body.at("name") == "depthai_session");
        CHECK(gate.body.at("protected") == true);
        CHECK(gate.body.at("stop_qmmf_server") == true);
        CHECK(gate.body.at("library_version") == dai::build::VERSION);
        CHECK(gate.state == "RUNNING");
        device.close();
        CHECK(gate.state == "STOPPED");
        CHECK(gate.log() == Log{"POST " + S, "POST " + session + "/start", "POST " + session + "/destroy"});
        CHECK_FALSE(device.hasCrashed());
    }
}

TEST_CASE("one upload", "[.]") {
    FakeGate gate;
    gate.hasFirmware = false;
    std::shared_ptr<dai::Device> device;
    try {
        device = std::make_shared<dai::Device>(gate.camera.info());
    } catch(const std::exception& e) {  // A library that is built without the RVC4 firmware
        REQUIRE(std::string(e.what()) == "DepthAI compiled without support for RVC4 Device FW");
        return;
    }
    std::ifstream f(std::getenv("DEPTHAI_DEVICE_RVC4_FWP"), std::ios::binary);
    const std::string firmware{std::istreambuf_iterator<char>(f), {}};
    CHECK(firmware.size() > 300000);
    CHECK((gate.upload == firmware));
    CHECK(gate.log() == Log{"POST " + S, "POST " + S + "/s1/fwp", "POST " + S + "/s1/start"});
}
TEST_CASE("a camera without the firmware of this library gets it") {
    const auto path = std::filesystem::temp_directory_path() / ("gate_law_" + std::to_string(std::random_device{}()));
    Rand r(1);
    const auto data = bytes(r, 400000);
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    inNewProcesses({{"one upload", {"DEPTHAI_DEVICE_RVC4_FWP='" + path.string() + "'"}}});
    std::filesystem::remove(path);
}

TEST_CASE("an error of the gate comes to the user with its text, and a failed session creation alone does not stop a start that works") {
    FakeGate gate;
    gate.startError = "no space on the disk";
    CHECK_THROWS_WITH(dai::Device(gate.camera.info()),
                      Catch::Matchers::ContainsSubstring("status: 500, error: no space on the disk)") && Catch::Matchers::ContainsSubstring(gate.camera.ip));
    gate.createError = "one is open";
    CHECK_THROWS_WITH(dai::Device(gate.camera.info()), Catch::Matchers::ContainsSubstring("one is open;") && Catch::Matchers::ContainsSubstring("404"));
    CHECK(gate.camera.sessions == 0);
    auto used = gate.camera.info();
    used.state = X_LINK_GATE_BOOTED;
    CHECK_THROWS_WITH(dai::Device(used), Catch::Matchers::ContainsSubstring("already used"));
}

TEST_CASE("the gate gives the crash dump of the session when it is new enough and has one") {
    FakeGate gate;
    dai::Device device(gate.camera.info());
    const auto dump = [&] {
        auto d = device.getCrashDump();
        return *dynamic_cast<dai::CrashDumpRVC4*>(d.get());
    };
    Rand r(2);
    const auto data = bytes(r, 100000);
    gate.crash = std::string(data.begin(), data.end());
    CHECK((dump().data == data));
    CHECK(dump().filename == "crash.tar.gz");
    CHECK(dump().deviceId == gate.camera.id);
    CHECK(gate.log().back() == "GET " + S + "/s1/core_dump");
    gate.version = "0.0.13";
    CHECK(dump().data.empty());
    gate.version = "0.0.14";
    CHECK_FALSE(dump().data.empty());
    gate.crash = "";
    CHECK(dump().data.empty());
}
