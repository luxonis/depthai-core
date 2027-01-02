#include "../../../helpers/fake_helpers.hpp"
using Source = dai::node::Sync::TimestampSource;

namespace {
const int environment = [] {
    setenv("DEPTHAI_RECONNECT_TIMEOUT", "10000", 1);
    setenv("DEPTHAI_CRASHDUMP_TIMEOUT", "50", 1);
    return setenv("DEPTHAI_WATCHDOG", "800", 1);
}();
}  // namespace

TEST_CASE("Sync refuses to compare the device clocks of two cameras") {
    FakeCamera one, two;
    dai::Pipeline p(false);
    const auto first = std::make_shared<dai::Device>(one.info()), second = std::make_shared<dai::Device>(two.info());
    for(const bool same : {true, false}) {
        const auto sync = p.create<dai::node::Sync>();
        sync->inputs["host"];
        p.create<dai::node::Script>(first)->outputs["a"].link(sync->inputs["a"]);
        p.create<dai::node::Script>(same ? first : second)->outputs["b"].link(sync->inputs["b"]);
        for(const bool onHost : {true, false})
            for(const auto source : {Source::DEFAULT, Source::DEVICE, Source::HOST, Source::SYSTEM}) {
                CAPTURE(same, onHost, static_cast<int>(source));
                sync->setRunOnHost(onHost);
                sync->setTimestampSource(source);
                if(!same && (source == Source::DEVICE || (source == Source::DEFAULT && !onHost))) {
                    CHECK_THROWS_AS(sync->buildStage1(), std::runtime_error);
                } else {
                    CHECK_NOTHROW(sync->buildStage1());
                }
            }
    }
}

TEST_CASE("while a camera is away Sync drops the messages of all inputs, and after its return it makes groups of new messages only") {
    std::atomic<int> arrived{0};
    FakeCamera camera;
    const auto device = std::make_shared<dai::Device>(camera.info());
    dai::Pipeline p(device);
    const auto script = p.create<dai::node::Script>();
    script->setScript("pass");
    const auto sync = p.create<dai::node::Sync>();
    sync->setRunOnHost(true);
    sync->setSyncAttempts(-1);
    const std::vector<std::string> fromHost = {"a", "b", "c", "d"}, fromCamera = {"w", "x", "y", "z"};
    for(const auto& name : fromCamera) {
        sync->inputs[name].addCallback([&arrived] { ++arrived; });
        script->outputs["out"].link(sync->inputs[name]);
    }
    std::vector<std::shared_ptr<dai::InputQueue>> hostQueues;
    for(const auto& name : fromHost) hostQueues.push_back(sync->inputs[name].createInputQueue());
    const auto out = sync->out.createOutputQueue();
    p.start();

    const auto message = [](int second) {
        const auto m = numbered(second);
        m->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(second)));
        return m;
    };
    const auto sendFromHost = [&](int second) {
        for(const auto& name : fromHost) sync->inputs[name].send(message(second));
    };
    const auto isEmpty = [&] { return std::all_of(sync->inputs.begin(), sync->inputs.end(), [](auto& in) { return in.second.getSize() == 0; }); };
    const auto stream = "__x_" + std::to_string(script->id) + "_io_out";
    const auto checkGroup = [&](const std::shared_ptr<dai::MessageGroup>& group, int oldest) {
        REQUIRE(group != nullptr);
        REQUIRE(group->getNumMessages() == 8);
        const auto number = group->get<dai::Buffer>("a")->getSequenceNum();
        CHECK(number >= oldest);
        for(const auto& entry : *group) CHECK(std::dynamic_pointer_cast<dai::Buffer>(entry.second)->getSequenceNum() == number);
    };

    camera.send(stream, message(1));
    sendFromHost(1);
    bool timedOut = false;
    checkGroup(out->get<dai::MessageGroup>(20s, timedOut), 1);
    camera.send(stream, message(2));
    sendFromHost(3);
    REQUIRE(soon([&] { return arrived == 8 && isEmpty(); }));
    camera.drop();
    REQUIRE(soon([&] { return device->getDeviceState() != dai::DeviceState::RUNNING; }));
    for(int second = 4; second < 6; ++second) {
        sendFromHost(second);
        REQUIRE(soon(isEmpty));
    }
    camera.restore();
    REQUIRE(soon([&] { return device->getDeviceState() == dai::DeviceState::RUNNING; }));
    std::shared_ptr<dai::MessageGroup> group;
    int second = 7;
    const auto groupArrives = [&] {
        camera.send(stream, message(second));
        sendFromHost(second);
        ++second;
        group = out->get<dai::MessageGroup>(200ms, timedOut);
        return group != nullptr;
    };
    CHECK(soon(groupArrives));
    checkGroup(group, 7);
}
