#include "pipeline_rig.hpp"
using dai::DeviceState;
static const int fastWatchdog = setenv("DEPTHAI_WATCHDOG", std::to_string(watchdogLimit()).c_str(), 1);  // A loss is seen after two times this value

TEST_CASE("the cameras that give the frame sync start before the others, and a start that fails closes each camera that it started") {
    using Role = dai::ExternalFrameSyncRole;
    // The roles of the RVC4 cameras, and the camera that fails. The last camera is an RVC2, it has no role
    const auto [roles, bad] = GENERATE(table<std::vector<Role>, int>({{{Role::MASTER, Role::ISOLATED, Role::SLAVE}, -1},
                                                                      {{Role::ISOLATED, Role::SLAVE}, 1},
                                                                      {{Role::SLAVE, Role::AUTO_DETECT}, 1},
                                                                      {{Role::ISOLATED, Role::AUTO_DETECT}, 2},
                                                                      {{Role::SLAVE, Role::MASTER}, 2}}));
    CAPTURE(roles, bad);
    const int rvc2 = static_cast<int>(roles.size()), count = rvc2 + 1;
    Rig rig(rvc2);
    rig.add(X_LINK_MYRIAD_X);
    std::mutex mtx;
    std::vector<int> started;
    std::set<int> late, expected;
    std::atomic<bool> tooEarly{false};
    for(int i = 0; i < count; ++i) {
        const bool slave = i < rvc2 && roles[i] == Role::SLAVE;
        auto& camera = *rig.cameras[i];
        rig.script(i);
        (slave ? late : expected).insert(i);
        if(i < rvc2) camera.on("getExternalFrameSyncRole", roles[i]);
        if(i == bad) camera.on("buildPipeline", Json{false, "no memory"});
        camera.on("startPipeline", [&, i, slave](const Json&) {
            for(int k = 0; k < count && !slave; ++k) tooEarly = tooEarly || (late.count(k) && !rig.cameras[k]->calls("setPipelineSchema").empty());
            std::lock_guard<std::mutex> lock(mtx);
            started.push_back(i);
            rig.cameras[i]->pipelineRunning = true;
            return Json();
        });
    }
    if(bad < 0) CHECK_NOTHROW(rig.p.start());
    if(bad >= 0) CHECK_THROWS_WITH(rig.p.start(), ContainsSubstring(rig.cameras[bad]->id) && ContainsSubstring("no memory"));
    CHECK(rig.p.isRunning() == (bad < 0));
    if(expected.erase(bad) == 0) expected.insert(late.begin(), late.end());  // No other camera starts after an error of the first group
    expected.erase(bad);
    CHECK_FALSE(tooEarly);
    CHECK(rig.cameras[rvc2]->calls("getExternalFrameSyncRole").empty());
    CHECK(std::is_partitioned(started.begin(), started.end(), [&](int i) { return late.count(i) == 0; }));
    CHECK(std::multiset<int>(started.begin(), started.end()) == std::multiset<int>(expected.begin(), expected.end()));
    for(int i = 0; i < count; ++i) CHECK(rig.devices[i]->isClosed() == (bad >= 0 && expected.count(i) > 0));
}

using Events = std::vector<std::pair<int, DeviceState>>;
struct WatchedRig : Rig {
    std::mutex mtx;
    Events events;
    explicit WatchedRig(int count) : Rig(count) {
        for(const auto& device : devices) device->setMaxReconnectionAttempts(0);
        p.setDeviceStateCallback([this](const std::shared_ptr<dai::Device>& device, DeviceState state) {
            std::lock_guard<std::mutex> lock(mtx);
            events.emplace_back(std::find(devices.begin(), devices.end(), device) - devices.begin(), state);
            throw std::runtime_error("the callback fails on purpose");
        });
    }
    ~WatchedRig() {  // The callback uses the members
        p.stop();
        p.wait();
    }
    Events take(size_t count) {  // Waits for count events
        soon([&] {
            std::lock_guard<std::mutex> lock(mtx);
            return events.size() >= count;
        });
        std::lock_guard<std::mutex> lock(mtx);
        return std::exchange(events, {});
    }
    bool stops(bool expected) {  // A wrong stop has the time to begin
        return soon([&] { return !p.isRunning(); }, expected ? 20s : 50ms);
    }
};

TEST_CASE("the loss of a camera stops the pipeline if it receives from another camera, or if it is the last one with nodes, or with stopOnDeviceLoss") {
    struct Row {
        bool strict, relay;                          // With relay, camera 1 receives from camera 0
        std::vector<int> order;                      // Of the losses. Camera 2 has no node
        std::vector<bool> stops = {}, stopped = {};  // At each loss: expected, and what happens
        std::vector<Events> events = {};
        std::unique_ptr<WatchedRig> rig = std::make_unique<WatchedRig>(3);
    };
    std::vector<Row> rows;
    for(const auto& [strict, relay, order] :
        std::vector<std::tuple<bool, bool, std::vector<int>>>{{false, false, {1, 0}}, {false, true, {2, 1}}, {false, true, {0, 1}}, {true, false, {2, 0}}}) {
        auto& rig = *rows.emplace_back(Row{strict, relay, order}).rig;
        const auto a = rig.script(0), b = rig.script(1);
        if(relay) a->outputs["relay"].link(b->inputs["relay"]);
        rig.p.setStopOnDeviceLoss(strict);
        rig.p.start();
    }
    std::vector<std::future<void>> done;  // All rows at the same time: each loss needs 0.5 s
    for(auto& row : rows)
        done.push_back(std::async(std::launch::async, [&row] {
            auto& rig = *row.rig;
            std::set<int> alive{0, 1};
            for(const int lost : row.order) {
                alive.erase(lost);
                row.stops.push_back((row.relay && lost == 1) || (lost < 2 && (row.strict || alive.empty())));
                rig.cameras[lost]->drop();
                row.events.push_back(rig.take(2));
                row.stopped.push_back(rig.stops(row.stops.back()));
            }
        }));
    for(size_t i = 0; i < rows.size(); ++i) {
        done[i].get();
        auto& row = rows[i];
        CAPTURE(row.strict, row.relay, row.order);
        CHECK(row.stopped == row.stops);
        for(size_t k = 0; k < row.events.size(); ++k)
            CHECK(row.events[k] == Events{{row.order[k], DeviceState::DISCONNECTED}, {row.order[k], DeviceState::FAILED}});
        row.rig->p.stop();
        row.rig->p.wait();
        for(const auto& device : row.rig->devices) CHECK(device->isClosed());
    }
}

TEST_CASE("a camera that is lost while another camera starts counts as lost after the start") {
    std::array<WatchedRig, 2> rigs{WatchedRig(2), WatchedRig(2)};  // Without and with stopOnDeviceLoss, at the same time
    std::vector<std::future<void>> starts;
    for(auto& rig : rigs) {
        rig.script(0), rig.script(1);
        rig.p.setStopOnDeviceLoss(&rig == &rigs[1]);
        rig.cameras[1]->on("getExternalFrameSyncRole", dai::ExternalFrameSyncRole::SLAVE);  // Starts last
        rig.cameras[1]->on("startPipeline", [&](const Json&) {
            rig.cameras[1]->pipelineRunning = true;
            rig.cameras[0]->drop();
            soon([&] { return rig.devices[0]->getDeviceState() == DeviceState::FAILED; });
            return Json();
        });
        starts.push_back(std::async(std::launch::async, [&] { rig.p.start(); }));
    }
    for(auto& start : starts) start.get();
    for(auto& rig : rigs) {
        CHECK(rig.p.getDeviceState(rig.devices[0]) == DeviceState::FAILED);
        CHECK(rig.take(1) == Events{{0, DeviceState::FAILED}});
        CHECK(rig.stops(&rig == &rigs[1]) == (&rig == &rigs[1]));
    }
}

TEST_CASE("devices open and close in different threads without a hang") {
    std::array<FakeCamera, 4> cameras;
    std::vector<std::future<void>> threads;
    for(auto& camera : cameras)
        threads.push_back(std::async(std::launch::async, [&] {
            for(int i = 0; i < 8; ++i) dai::Device device(camera.info());
        }));
    for(auto& thread : threads) CHECK_NOTHROW(thread.get());
    for(const auto& camera : cameras) CHECK(camera.sessions == 8);
}
