#include "../../../helpers/fake_helpers.hpp"
using Status = dai::DeviceBase::ReconnectionStatus;
using State = dai::DeviceState;

static const int environment = [] {
    const char* limit = std::getenv("LAW_RECONNECT");  // Short for a camera that does not come back. CTest gives 0 to all tests: no new connection
    setenv("DEPTHAI_RECONNECT_TIMEOUT", limit ? limit : "10000", 1), setenv("DEPTHAI_WATCHDOG", std::to_string(watchdogLimit()).c_str(), 1);
    return setenv("DEPTHAI_CRASHDUMP_TIMEOUT", "50", 1);  // No camera crashes here: no wait for the dump
}();

template <typename T>
struct Seen {
    mutable std::mutex mutex;
    std::vector<T> all;
    void add(T value) {
        std::lock_guard<std::mutex> lock(mutex);
        all.push_back(value);
    }
    std::vector<T> get() const {
        std::lock_guard<std::mutex> lock(mutex);
        return all;
    }
    // Each loss may need more than one attempt: equal values that follow each other count one time
    std::vector<T> changes() const {
        auto v = get();
        v.erase(std::unique(v.begin(), v.end()), v.end());
        return v;
    }
};

struct Echo {  // A pipeline with one device node that sends back what it gets, also after a new connection
    FakeCamera& camera;
    std::thread thread;
    std::shared_ptr<dai::node::Script> script;
    std::shared_ptr<dai::InputQueue> in;
    std::shared_ptr<dai::MessageQueue> out;

    Echo(FakeCamera& camera, dai::Pipeline& p) : camera(camera), script(p.create<dai::node::Script>()) {
        script->setScript("while True: node.io['out'].send(node.io['in'].get())");
        in = script->inputs["in"].createInputQueue(16, true);
        out = script->outputs["out"].createOutputQueue(16, true);
        thread = std::thread([this, from = FakeCamera::streamOf(script->inputs["in"]), to = FakeCamera::streamOf(script->outputs["out"])] {
            while(this->camera.waitForHost())
                while(auto m = this->camera.receiveMessage(from)) this->camera.send(to, m);
        });
    }
    ~Echo() {
        camera.end();
        thread.join();
    }
    bool works(int64_t n) {  // Messages that were on the way at a loss of the link can be lost
        return soon([&] {
            in->send(numbered(n));
            bool timedOut = false;
            while(auto m = out->get<dai::Buffer>(50ms, timedOut))
                if(m->getSequenceNum() == n) return true;
            return false;
        });
    }
};

TEST_CASE("after each loss of the link the device connects again, and the pipeline carries messages again", "[.]") {
    FakeCamera camera(mode() == "rvc2" ? X_LINK_MYRIAD_X : X_LINK_RVC4);
    auto device = std::make_shared<dai::Device>(camera.info());
    Seen<Status> statuses;
    Seen<State> states;
    device->setMaxReconnectionAttempts(3, [&](Status s) { statuses.add(s); });
    dai::Pipeline p(device);
    p.setDeviceStateCallback([&](const std::shared_ptr<dai::Device>& d, State s) {
        if(d == device) states.add(s);
    });
    Echo echo(camera, p);
    p.start();
    REQUIRE(echo.works(0));
    const auto schema = camera.lastArgs("setPipelineSchema");
    std::vector<Status> expectedStatuses;
    std::vector<State> expectedStates;
    for(int loss = 1; loss <= 2; ++loss) {
        CAPTURE(loss);
        camera.drop();
        if(loss == 1) REQUIRE(soon([&] { return device->getDeviceState() == State::RECONNECTING; }));  // The other time it is back before the host looks
        camera.restore();
        for(auto s : {Status::RECONNECTING, Status::RECONNECTED}) expectedStatuses.push_back(s);
        for(auto s : {State::DISCONNECTED, State::RECONNECTING, State::RUNNING}) expectedStates.push_back(s);
        REQUIRE(soon([&] { return states.changes().size() == expectedStates.size(); }));
        CHECK(device->getDeviceState() == State::RUNNING);
        CHECK(echo.works(loss));
        CHECK(camera.lastArgs("setPipelineSchema") == schema);
        CHECK(int(camera.calls("startPipeline").size()) == loss + 1);
        CHECK_FALSE(device->isClosed());
        CHECK(p.isRunning());
    }
    CHECK(statuses.changes() == expectedStatuses);
    CHECK(states.changes() == expectedStates);
    p.stop();
    CHECK(device->isClosed());
    CHECK(states.changes() == expectedStates);  // The user closed the device: no loss
    CHECK(statuses.changes() == expectedStatuses);
}

TEST_CASE("a device that does not come back fails one time and stops the pipeline", "[.]") {
    const int attempts = std::stoi(mode());
    FakeCamera camera;
    auto device = std::make_shared<dai::Device>(camera.info());
    Seen<Status> statuses;
    Seen<State> states;
    device->setMaxReconnectionAttempts(attempts, [&](Status s) { statuses.add(s); });
    dai::Pipeline p(device);
    p.setDeviceStateCallback([&](const std::shared_ptr<dai::Device>&, State s) { states.add(s); });
    Echo echo(camera, p);
    p.start();
    REQUIRE(echo.works(0));
    camera.drop();
    p.wait();
    CHECK_FALSE(p.isRunning());
    CHECK(device->isClosed());
    CHECK(device->getDeviceState() == State::FAILED);
    std::vector<Status> expectedStatuses(static_cast<size_t>(attempts), Status::RECONNECTING);
    expectedStatuses.push_back(Status::RECONNECT_FAILED);
    std::vector<State> expectedStates(static_cast<size_t>(attempts), State::RECONNECTING);
    expectedStates.insert(expectedStates.begin(), State::DISCONNECTED);
    expectedStates.push_back(State::FAILED);
    CHECK(statuses.get() == expectedStatuses);
    CHECK(states.get() == expectedStates);
    CHECK_THROWS_AS(device->getUsbSpeed(), std::system_error);
}

namespace {
struct Source : dai::node::CustomThreadedNode<Source> {  // One host node that sends to the nodes of the two devices
    Output out{*this, {"out", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, true}}}}};
    void run() override {
        for(int64_t n = 0; mainLoop(); ++n) out.send(numbered(n));
    }
};
}  // namespace
TEST_CASE("the loss of one device does not disturb the other device, unless the user wants a stop", "[.]") {
    const bool stop = mode() == "stop";
    std::array<FakeCamera, 2> cameras;
    std::array<std::shared_ptr<dai::Device>, 2> devices;
    std::array<std::atomic<int64_t>, 2> last{{{-1}, {-1}}};
    std::atomic<bool> inOrder{true};
    std::array<Joined, 2> readers;
    dai::Pipeline p(false);
    p.setStopOnDeviceLoss(stop);
    const auto source = p.create<Source>();
    std::array<std::shared_ptr<dai::node::Script>, 2> scripts;
    for(int d = 0; d < 2; ++d) {
        devices[d] = std::make_shared<dai::Device>(cameras[d].info());
        devices[d]->setMaxReconnectionAttempts(0);
        scripts[d] = p.create<dai::node::Script>(devices[d]);
        scripts[d]->setScript("pass");
        scripts[d]->inputs["in"].setBlocking(true);
        source->out.link(scripts[d]->inputs["in"]);
    }
    p.start();
    for(int d = 0; d < 2; ++d) {
        readers[d].t = std::thread([&, d, stream = FakeCamera::streamOf(scripts[d]->inputs["in"])] {
            while(const auto m = cameras[d].receiveMessage(stream)) {
                const auto n = std::dynamic_pointer_cast<dai::Buffer>(m)->getSequenceNum();
                if(n <= last[d]) inOrder = false;
                last[d] = n;
            }
        });
    }
    const auto checkOrder = [&] {  // Of all messages: first the readers end
        for(int d = 0; d < 2; ++d) cameras[d].end(), readers[d].t.join();
        CHECK(inOrder);
    };
    REQUIRE(soon([&] { return last[0] > 50 && last[1] > 50; }));
    cameras[1].drop();
    REQUIRE(soon([&] { return p.getDeviceState(devices[1]) == State::FAILED; }));
    if(stop) {
        CHECK(soon([&] { return !p.isRunning(); }));
        CHECK(devices[0]->isClosed());
        return checkOrder();
    }
    const auto before = last[0].load();
    CHECK(soon([&] { return last[0] > before + 300; }));  // More than all queues hold: the lost device does not block the source
    CHECK(p.isRunning());
    CHECK(p.getDeviceState(devices[0]) == State::RUNNING);
    p.stop();
    CHECK(devices[0]->isClosed());
    checkOrder();
}

TEST_CASE("a camera that is silent is a lost camera", "[.]") {
    FakeCamera camera;
    dai::Device device(camera.info());
    device.setMaxReconnectionAttempts(0);
    REQUIRE(soon([&] { return camera.pings >= 10; }));  // A ping each quarter of the watchdog time: longer than the limit
    CHECK_FALSE(device.isClosed());
    const auto start = std::chrono::steady_clock::now();
    camera.setSilent(true);
    REQUIRE(soon([&] { return device.isClosed(); }));
    const auto time = std::chrono::steady_clock::now() - start;
    CHECK(time >= 1.75 * watchdogLimit() * 1ms);  // The last ping is at most a quarter old, and the limit is two times the watchdog time
    CHECK(time < 20 * watchdogLimit() * 1ms);
    camera.setSilent(false);
}

TEST_CASE("close and the loss of the link at any time end the device without a hang", "[.]") {
    const auto seed = static_cast<unsigned>(std::stoi(mode()));
    Rand r(seed);
    const int dropAt = r.integer(0, 12), closeAt = r.integer(0, 3);  // The remote call that the loss interrupts, and the messages before the close
    CAPTURE(seed, dropAt, closeAt);
    const auto start = std::chrono::steady_clock::now();
    {
        FakeCamera camera(seed % 2 ? X_LINK_RVC4 : X_LINK_MYRIAD_X);
        Joined trouble;
        const auto device = std::make_shared<dai::Device>(camera.info());
        const auto calls = camera.calls().size();
        trouble.t = std::thread([&, calls] {
            soon([&] { return camera.calls().size() >= calls + static_cast<size_t>(dropAt); }, 1s);
            camera.drop();
            camera.restore();
        });
        try {
            dai::Pipeline p(device);
            Echo echo(camera, p);
            p.start();
            for(int k = 0; k < closeAt; ++k) echo.in->send(numbered(k));
            p.stop();
            CHECK(device->isClosed());
        } catch(const std::exception& e) {  // The loss came during the start
            INFO(e.what());
            CHECK_NOTHROW(device->close());
        }
        CHECK(device->isClosed());
    }
    CHECK(std::chrono::steady_clock::now() - start < 15s);
}

TEST_CASE("a device that loses its link") {  // The host waits between its searches
    inNewProcesses({{"after each loss of the link the device connects again, and the pipeline carries messages again", {"LAW_MODE=rvc2", "LAW_MODE=rvc4"}},
                    {"a device that does not come back fails one time and stops the pipeline", {"LAW_RECONNECT=50 LAW_MODE=0", "LAW_RECONNECT=50 LAW_MODE=2"}},
                    {"close and the loss of the link at any time end the device without a hang", {"LAW_MODE=0", "LAW_MODE=1", "LAW_MODE=2", "LAW_MODE=3"}},
                    {"the loss of one device does not disturb the other device, unless the user wants a stop", {"LAW_MODE=stop", "LAW_MODE=continue"}},
                    {"a camera that is silent is a lost camera", {""}}});
}

TEST_CASE("an error of the device or a loss of the link in the constructor of the device is an exception") {
    const std::string call = GENERATE("setLogLevel", "setSystemInformationLoggingRate", "setTimesync", "onInit", "getOSVersion");
    const bool drop = call != "getOSVersion" && GENERATE(false, true);
    CAPTURE(call, drop);
    FakeCamera camera;
    camera.on(call, [&](const Json&) -> Json {
        if(drop) camera.drop();
        throw std::runtime_error("bad board");
    });
    const auto open = [&] { dai::Device device(camera.info()); };
    if(call == "getOSVersion") CHECK_NOTHROW(open());  // The device works also without the version
    if(call != "getOSVersion" && drop) CHECK_THROWS(open());
    if(call != "getOSVersion" && !drop) CHECK_THROWS_WITH(open(), Catch::Matchers::ContainsSubstring("bad board"));
}
