#include "../../../helpers/fake_bootloader.hpp"
#include "depthai/xlink/XLinkConnection.hpp"
using dai::DeviceBase;
using dai::DeviceInfo;
using dai::XLinkConnection;

static void noFilter() {  // Of the environment of the user
    for(auto name : {"DEPTHAI_DEVICE_ID_LIST", "DEPTHAI_DEVICE_NAME_LIST", "DEPTHAI_DEVICE_MXID_LIST", "DEPTHAI_PLATFORM", "DEPTHAI_PROTOCOL"}) unsetenv(name);
}

struct Lab {  // One camera in each state
    std::array<FakeCamera, 6> cameras{FakeCamera(X_LINK_MYRIAD_X),
                                      FakeCamera(X_LINK_MYRIAD_X),
                                      FakeCamera(X_LINK_RVC4),
                                      FakeCamera(X_LINK_RVC4),
                                      FakeCamera(X_LINK_RVC4),
                                      FakeCamera(X_LINK_RVC4)};
    std::set<std::string> permitted, available;  // The environment permits the cameras 0 to 4. A host can take them when they are not booted

    Lab() {
        const std::array<XLinkDeviceState_t, 6> states = {
            X_LINK_BOOTLOADER, X_LINK_FLASH_BOOTED, X_LINK_GATE, X_LINK_GATE_SETUP, X_LINK_GATE_BOOTED, X_LINK_BOOTED};
        noFilter();
        std::string list;
        for(size_t n = 0; n < 6; ++n) {
            auto& c = cameras[n];
            c.state = states[n], c.visible = true;
            if(mode() == "PROTOCOL" || (mode() == "PLATFORM" ? n < 2 : n == 5)) continue;
            list += (list.empty() ? "" : ",") + (mode() == "NAME" ? c.ip : c.id);
            permitted.insert(c.id);
            if(c.state != X_LINK_BOOTED) available.insert(c.id);
        }
        if(alone()) setenv(("DEPTHAI_DEVICE_" + mode() + "_LIST").c_str(), list.c_str(), 1);
        if(mode() == "PLATFORM") setenv("DEPTHAI_PLATFORM", "RVC4", 1);
        if(mode() == "PROTOCOL") setenv("DEPTHAI_PROTOCOL", "usb", 1);
    }
    static bool alone() {  // With a list, no camera of another program can come into the result
        return mode() == "ID" || mode() == "NAME";
    }
    // One search can miss a camera on a busy PC: it ends after 500 ms, or after 64 answers, also of other programs. So search again until all are there
    std::vector<DeviceInfo> finds(const std::set<std::string>& wanted, const std::function<std::vector<DeviceInfo>()>& search) {
        std::vector<DeviceInfo> mine;
        const bool complete = soon([&] {
            mine.clear();
            std::set<std::string> found;
            for(const auto& d : search()) {
                const bool ours = std::any_of(cameras.begin(), cameras.end(), [&](const auto& c) { return c.id == d.getDeviceId(); });
                if(ours || alone()) mine.push_back(d), found.insert(d.getDeviceId());
            }
            CHECK(std::includes(wanted.begin(), wanted.end(), found.begin(), found.end()));  // Never a camera that is not permitted
            return found == wanted;
        });
        CHECK(complete);
        CHECK(mine.size() == wanted.size());
        return mine;
    }
};

TEST_CASE("a search finds exactly the cameras that the environment permits, with their data", "[.]") {
    Lab lab;
    CAPTURE(mode());
    for(const auto& d : lab.finds(lab.permitted, [] { return DeviceBase::getAllConnectedDevices(); })) {
        const auto& c = *std::find_if(lab.cameras.begin(), lab.cameras.end(), [&](const auto& x) { return x.id == d.getDeviceId(); });
        CHECK(d.name == c.ip);
        CHECK(d.state == c.state);
        CHECK(d.platform == c.platform);
        CHECK(d.protocol == X_LINK_TCP_IP);
        CHECK(d.status == X_LINK_SUCCESS);
        CHECK(d.toString().find(c.id) != std::string::npos);
    }
}
TEST_CASE("a search for free cameras finds no camera that a host cannot take", "[.]") {
    Lab lab;
    CAPTURE(mode());
    lab.finds(lab.available, [] { return DeviceBase::getAllAvailableDevices(); });
}

TEST_CASE("a search for a bootloader finds the free cameras, and takes one with a bootloader first", "[.]") {
    Lab lab;
    lab.finds(lab.available, [] { return dai::DeviceBootloader::getAllAvailableDevices(); });
    CHECK(soon([&] { return std::get<1>(dai::DeviceBootloader::getFirstAvailableDevice()).getDeviceId() == lab.cameras[0].id; }));
}
TEST_CASE("a host takes a camera with a bootloader first, then a camera that started from its flash", "[.]") {
    Lab lab;
    for(size_t n : {0, 1}) {  // Then the camera is in use
        CAPTURE(n);
        CHECK(soon([&] { return std::get<1>(DeviceBase::getFirstAvailableDevice()).getDeviceId() == lab.cameras[n].id; }));
        lab.cameras[n].state = X_LINK_GATE_BOOTED;
    }
    const auto [found, info] = DeviceBase::getAnyAvailableDevice(20s);
    CHECK(found);
    CHECK((info.getDeviceId() == lab.cameras[2].id || info.getDeviceId() == lab.cameras[3].id));  // The others are in use
}

TEST_CASE("a camera is found by its id in the state that the host wants", "[.]") {
    if(std::filesystem::exists("/tmp/xlink.sock")) SKIP("/tmp/xlink.sock is on this PC: a search by id then also finds a local device that does not exist");
    Lab lab;
    for(size_t n = 0; n < 6; ++n) {
        CAPTURE(n);
        const auto& c = lab.cameras[n];
        CHECK(soon([&] {
            const auto [found, info] = XLinkConnection::getDeviceById(c.id, c.state);
            return found && info.name == c.ip;
        }));
    }
    CHECK_FALSE(std::get<0>(XLinkConnection::getDeviceById(lab.cameras[2].id, X_LINK_UNBOOTED)));
}
TEST_CASE("a camera is found by its id or its address, and tells if it is in the setup mode", "[.]") {
    if(std::filesystem::exists("/tmp/xlink.sock")) SKIP("/tmp/xlink.sock is on this PC: a search by id then also finds a local device that does not exist");
    Lab lab;
    for(const auto& [n, name] : std::map<size_t, std::string>{{0, lab.cameras[0].id}, {2, lab.cameras[2].ip}}) {
        CAPTURE(n);
        CHECK(soon([&, n = n, name = name] {
            const auto [got, device] = DeviceBase::getDeviceByIdOrName(name);
            return got && device.getDeviceId() == lab.cameras[n].id;
        }));
    }
    CHECK(soon([&] { return DeviceBase::isInSetupMode(lab.cameras[0].ip) == std::optional<bool>(false); }));
    CHECK(soon([&] { return DeviceBase::isInSetupMode(lab.cameras[3].id) == std::optional<bool>(true); }));
}

TEST_CASE("a search finds each camera also when the cameras answer on more than one network", "[.]") {
    noFilter();
    std::array<FakeCamera, 30> cameras;
    std::set<std::string> wanted, found;
    for(auto& c : cameras) c.visible = true, c.interfaces = 3, wanted.insert(c.id);
    CHECK(soon([&] {
        for(const auto& d : DeviceBase::getAllConnectedDevices()) found.insert(d.getDeviceId());
        return std::includes(found.begin(), found.end(), wanted.begin(), wanted.end());
    }));
}

TEST_CASE("a host waits for a camera that is in use until it is free, but not longer than the search time", "[.]") {
    FakeBootloader fake({0, 0, 28}, dai::bootloader::Type::NETWORK);
    const auto firmware = std::filesystem::temp_directory_path() / ("connection_law_" + fake.camera.id);
    std::ofstream(firmware) << std::string(5000, 'x');
    fake.camera.state = X_LINK_BOOTED;
    Joined other;
    if(mode() == "released") {
        other.t = std::thread([&] {
            soon([&] { return fake.camera.searches > 1; });  // The host saw that it is in use
            fake.camera.state = X_LINK_BOOTLOADER;
        });
    }
    const auto start = std::chrono::steady_clock::now();
    dai::Device device(dai::DeviceInfo(fake.camera.ip), firmware);
    const auto time = std::chrono::steady_clock::now() - start;
    std::filesystem::remove(firmware);
    CHECK(device.getDeviceId() == fake.camera.id);
    CHECK(device.getDeviceInfo().getDeviceId() == fake.camera.id);
    CHECK(device.getPlatform() == dai::Platform::RVC2);
    CHECK(fake.booted.empty() == (mode() == "held"));
    if(mode() == "held") CHECK(time >= 300ms);  // DEPTHAI_SEARCH_TIMEOUT. Then the host tries it
}

TEST_CASE("the search time comes from the environment, and a bad value gives 10 seconds", "[.]") {
    CHECK(DeviceBase::getDefaultSearchTime() == std::chrono::milliseconds(std::stoi(mode())));
}

TEST_CASE("a connection to a camera that is away ends after the boot time", "[.]") {
    FakeCamera camera;
    camera.drop();
    const auto start = std::chrono::steady_clock::now();
    CHECK_THROWS_WITH(XLinkConnection(camera.info()), Catch::Matchers::ContainsSubstring("Failed to find device"));
    const auto time = std::chrono::steady_clock::now() - start;
    CHECK(time >= 300ms);
    CHECK(time < 10s);  // The default is 15 s
}

TEST_CASE("the watchdog can be off", "[.]") {
    FakeCamera camera;
    dai::Device device(camera.info());
    CHECK_FALSE(soon([&] { return camera.pings > 0; }, 100ms));  // With a watchdog, the first ping comes at once
    CHECK_FALSE(device.isClosed());
    CHECK(device.getDeviceId() == camera.id);
}

TEST_CASE("a connection resets the camera at its end, unless the user does not want it, and tells that it is closed", "[.]") {
    FakeCamera camera;
    const bool reset = mode() == "reset";
    XLinkConnection connection(camera.info());
    REQUIRE(connection.getLinkId() >= 0);
    REQUIRE(connection.getRebootOnDestruction());
    connection.setRebootOnDestruction(reset);
    REQUIRE(connection.getRebootOnDestruction() == reset);
    REQUIRE_FALSE(connection.isClosed());
    REQUIRE(connection.getDeviceInfo().getDeviceId() == camera.id);
    REQUIRE(camera.resets == 0);
    connection.close();
    connection.close();
    REQUIRE(connection.isClosed());
    REQUIRE(soon([&] { return camera.resets == int(reset); }));
    if(!reset) _exit(0);  // The threads of XLink still run, and the end of the program would destroy their data
}

TEST_CASE("the host asks a camera to start its bootloader and waits for it", "[.]") {
    FakeBootloader fake({0, 0, 28}, dai::bootloader::Type::USB);
    fake.camera.state = X_LINK_FLASH_BOOTED;
    dai::DeviceBootloader bl(fake.camera.info());
    CHECK(fake.camera.state == X_LINK_BOOTLOADER);
    CHECK(bl.getVersion().toString() == "0.0.28+0123abcd");
}

TEST_CASE("the search for a camera and the connection to it") {  // Each search has a pause of 0.5 s
    inNewProcesses(
        {{"a search finds exactly the cameras that the environment permits, with their data",
          {"LAW_MODE=ID", "LAW_MODE=NAME", "LAW_MODE=PLATFORM", "LAW_MODE=PROTOCOL"}},
         {"a search for free cameras finds no camera that a host cannot take", {"LAW_MODE=ID", "LAW_MODE=NAME", "LAW_MODE=PLATFORM"}},
         {"a search for a bootloader finds the free cameras, and takes one with a bootloader first", {"LAW_MODE=ID", "LAW_MODE=NAME"}},
         {"a host takes a camera with a bootloader first, then a camera that started from its flash", {"LAW_MODE=ID", "LAW_MODE=NAME"}},
         {"a camera is found by its id in the state that the host wants", {""}},
         {"a camera is found by its id or its address, and tells if it is in the setup mode", {""}},
         {"a search finds each camera also when the cameras answer on more than one network", {""}},
         {"a host waits for a camera that is in use until it is free, but not longer than the search time",
          {"DEPTHAI_SEARCH_TIMEOUT=20000 LAW_MODE=released", "DEPTHAI_SEARCH_TIMEOUT=300 LAW_MODE=held"}},
         {"the search time comes from the environment, and a bad value gives 10 seconds",
          {"DEPTHAI_SEARCH_TIMEOUT=1234 LAW_MODE=1234", "DEPTHAI_SEARCH_TIMEOUT=abc LAW_MODE=10000", "DEPTHAI_SEARCH_TIMEOUT= LAW_MODE=10000"}},
         {"a connection to a camera that is away ends after the boot time", {"DEPTHAI_BOOTUP_TIMEOUT=300"}},
         {"the watchdog can be off", {"DEPTHAI_WATCHDOG=0", "DEPTHAI_DEBUGGER=1"}},
         {"a connection resets the camera at its end, unless the user does not want it, and tells that it is closed", {"LAW_MODE=reset", "LAW_MODE=keep"}},
         {"the host asks a camera to start its bootloader and waits for it", {""}}});
}
