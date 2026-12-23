#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "pipeline/DropGroups.hpp"

using namespace std::chrono_literals;

namespace {

constexpr auto FRAME = 33ms;

std::shared_ptr<dai::Buffer> frame(int index, std::chrono::microseconds jitter = 0us) {
    auto buffer = std::make_shared<dai::Buffer>();
    buffer->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(100) + index * FRAME + jitter));
    return buffer;
}

int indexOf(const std::shared_ptr<dai::Buffer>& buffer) {
    return static_cast<int>((buffer->getTimestamp().time_since_epoch() - std::chrono::seconds(100) + FRAME / 2) / FRAME);
}

std::vector<int> drain(dai::MessageQueue& queue) {
    std::vector<int> indices;
    while(auto buffer = queue.tryGet<dai::Buffer>()) indices.push_back(indexOf(buffer));
    return indices;
}

dai::DropGroupConfig group(int32_t id, std::chrono::nanoseconds timeout = 1s, bool spread = false) {
    dai::DropGroupConfig g;
    g.id = id;
    g.toleranceNs = std::chrono::nanoseconds(1ms).count();
    g.timeoutNs = timeout.count();
    g.spread = spread;
    return g;
}

// Two places of one spread group, linked in this process the way the host and a device are linked over the RPC
struct TwoPlaces {
    dai::MessageQueue a0{"a0", 4, false}, b0{"b0", 4, false}, a1{"a1", 4, false}, b1{"b1", 4, false};
    std::shared_ptr<dai::DropGroups> places[2];
    std::shared_ptr<dai::DropCollector> collector;

    explicit TwoPlaces(std::chrono::nanoseconds timeout = 1s) {
        const auto g = group(7, timeout, true);
        collector = std::make_shared<dai::DropCollector>(
            std::vector<dai::DropCollector::Group>{{g, {0, 1}}},
            [this](size_t place, uint16_t method, int32_t id, int64_t slotNs) { places[place]->receive(method, id, slotNs, 0); });
        for(size_t place = 0; place < 2; place++) {
            auto toCollector = [this, place](uint16_t method, int64_t id, int64_t slotNs, int64_t) {
                if(method == dai::drop_rpc::READY) {
                    collector->ready(place, static_cast<int32_t>(id), slotNs);
                } else {
                    collector->skip(static_cast<int32_t>(id), slotNs);
                }
            };
            places[place] =
                place == 0 ? dai::DropGroups::attach({{&a0, g}, {&b0, g}}, {}, toCollector) : dai::DropGroups::attach({{&a1, g}, {&b1, g}}, {}, toCollector);
        }
    }
    ~TwoPlaces() {
        collector->stop();
    }
};

}  // namespace

TEST_CASE("A drop group hands out a frame only when every input has one of its instant") {
    dai::MessageQueue a("a", 4, false), b("b", 4, false);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    a.send(frame(0));
    REQUIRE(a.tryGet() == nullptr);
    b.send(frame(0, 500us));
    REQUIRE(drain(a) == std::vector<int>{0});
    REQUIRE(drain(b) == std::vector<int>{0});
}

TEST_CASE("A frame that one input of a drop group loses is dropped on all of them") {
    dai::MessageQueue a("a", 4, false), b("b", 4, false);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    for(int i = 0; i < 5; i++) {
        a.send(frame(i));
        if(i != 2) b.send(frame(i));
    }
    REQUIRE(drain(a) == std::vector<int>{0, 1, 3, 4});
    REQUIRE(drain(b) == std::vector<int>{0, 1, 3, 4});
}

TEST_CASE("A full non-blocking input drops the new frame on every input of its drop group") {
    dai::MessageQueue a("a", 2, false), b("b", 2, false);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    for(int i = 0; i < 2; i++) {
        a.send(frame(i));
        b.send(frame(i));
    }
    a.send(frame(2));  // a holds two frames nobody read
    b.send(frame(2));
    REQUIRE(a.tryGet<dai::Buffer>() != nullptr);
    REQUIRE(b.tryGet<dai::Buffer>() != nullptr);
    a.send(frame(3));
    b.send(frame(3));
    REQUIRE(drain(a) == std::vector<int>{1, 3});
    REQUIRE(drain(b) == std::vector<int>{1, 3});
}

TEST_CASE("A non-blocking input of a drop group makes room by dropping its oldest incomplete set") {
    dai::MessageQueue a("a", 2, false), b("b", 2, false);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    for(int i = 0; i < 4; i++) a.send(frame(i));  // b is late: a keeps the newest two
    for(int i = 0; i < 4; i++) b.send(frame(i));
    REQUIRE(drain(a) == std::vector<int>{2, 3});
    REQUIRE(drain(b) == std::vector<int>{2, 3});
}

TEST_CASE("A drop group drops a set that misses a frame longer than the timeout") {
    dai::MessageQueue a("a", 4, false), b("b", 4, false);
    dai::DropGroups::attach({{&a, group(0, 50ms)}, {&b, group(0, 50ms)}}, {}, nullptr);
    a.send(frame(0));
    std::this_thread::sleep_for(80ms);
    a.send(frame(1));
    b.send(frame(0));  // too late: its set was dropped
    b.send(frame(1));
    REQUIRE(drain(a) == std::vector<int>{1});
    REQUIRE(drain(b) == std::vector<int>{1});
}

TEST_CASE("A blocking input of a drop group waits for room") {
    dai::MessageQueue a("a", 1, true), b("b", 1, true);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    a.send(frame(0));
    b.send(frame(0));
    std::atomic<bool> sent{false};
    std::thread producer([&]() {
        a.send(frame(1));
        sent = true;
    });
    std::this_thread::sleep_for(50ms);
    REQUIRE_FALSE(sent);
    REQUIRE(indexOf(a.get<dai::Buffer>()) == 0);
    producer.join();
    REQUIRE(sent);
    REQUIRE(indexOf(b.get<dai::Buffer>()) == 0);
    b.send(frame(1));
    REQUIRE(drain(a) == std::vector<int>{1});
    REQUIRE(drain(b) == std::vector<int>{1});
}

TEST_CASE("A drop group drops the set of a frame that a blocking input did not take in time") {
    dai::MessageQueue a("a", 1, true), b("b", 1, true);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    a.send(frame(0));
    b.send(frame(0));
    REQUIRE_FALSE(a.send(frame(1), 20ms));
    REQUIRE(drain(a) == std::vector<int>{0});
    REQUIRE(drain(b) == std::vector<int>{0});
    b.send(frame(1));  // its set was dropped
    a.send(frame(2));
    b.send(frame(2));
    REQUIRE(drain(a) == std::vector<int>{2});
    REQUIRE(drain(b) == std::vector<int>{2});
}

TEST_CASE("Closing an input of a drop group wakes a blocked sender") {
    dai::MessageQueue a("a", 1, true), b("b", 1, true);
    dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    a.send(frame(0));
    b.send(frame(0));
    std::atomic<bool> threw{false};
    std::thread producer([&]() {
        try {
            a.send(frame(1));
        } catch(const dai::MessageQueue::QueueException&) {
            threw = true;
        }
    });
    std::this_thread::sleep_for(20ms);
    a.close();
    producer.join();
    REQUIRE(threw);
}

TEST_CASE("A drop group matches frames with the tolerance it gets while it runs") {
    dai::MessageQueue a("a", 4, false), b("b", 4, false);
    const auto groups = dai::DropGroups::attach({{&a, group(0)}, {&b, group(0)}}, {}, nullptr);
    a.send(frame(0));
    b.send(frame(0, 3ms));  // not one instant at the 1 ms tolerance
    REQUIRE(drain(a).empty());
    REQUIRE(drain(b).empty());
    groups->receive(dai::drop_rpc::TOLERANCE, 0, 0, std::chrono::nanoseconds(5ms).count());
    a.send(frame(1));
    b.send(frame(1, 3ms));
    REQUIRE(drain(a) == std::vector<int>{1});
    REQUIRE(drain(b) == std::vector<int>{1});
}

TEST_CASE("A spread drop group hands out a set only when every place has it") {
    TwoPlaces p;
    p.a0.send(frame(0));
    p.b0.send(frame(0));
    REQUIRE(p.a0.tryGet() == nullptr);
    p.a1.send(frame(0));
    p.b1.send(frame(0));
    for(auto* q : {&p.a0, &p.b0, &p.a1, &p.b1}) REQUIRE(drain(*q) == std::vector<int>{0});
}

TEST_CASE("A set that one place of a spread drop group loses is dropped in every place") {
    TwoPlaces p;
    for(int i = 0; i < 4; i++) {
        p.a0.send(frame(i));
        p.b0.send(frame(i));
        p.a1.send(frame(i));
        if(i != 1) p.b1.send(frame(i));
    }
    for(auto* q : {&p.a0, &p.b0, &p.a1, &p.b1}) REQUIRE(drain(*q) == std::vector<int>{0, 2, 3});
}

TEST_CASE("The collector drops a set that a place does not report in time") {
    TwoPlaces p(50ms);
    p.a0.send(frame(0));
    p.b0.send(frame(0));
    std::this_thread::sleep_for(100ms);
    p.a1.send(frame(0));  // too late: the set was dropped
    p.b1.send(frame(0));
    for(int i = 1; i < 3; i++) {
        p.a0.send(frame(i));
        p.b0.send(frame(i));
        p.a1.send(frame(i));
        p.b1.send(frame(i));
    }
    for(auto* q : {&p.a0, &p.b0, &p.a1, &p.b1}) REQUIRE(drain(*q) == std::vector<int>{1, 2});
}

TEST_CASE("The collector matches the places' sets with the tolerance it gets while it runs") {
    std::vector<std::pair<uint16_t, int64_t>> toPlace1;
    dai::DropCollector collector({{group(7, 10s, true), {0, 1}}}, [&](size_t place, uint16_t method, int32_t, int64_t slotNs) {
        if(place == 1) toPlace1.emplace_back(method, slotNs);
    });
    const int64_t first = std::chrono::nanoseconds(100s).count();
    const int64_t second = first + std::chrono::nanoseconds(FRAME).count();
    const int64_t apart = std::chrono::nanoseconds(3ms).count();  // not one instant at the 1 ms tolerance
    collector.ready(0, 7, first);
    collector.ready(1, 7, first + apart);
    collector.setTolerance(7, std::chrono::nanoseconds(5ms).count());
    collector.ready(0, 7, second);
    collector.ready(1, 7, second + apart);
    collector.stop();
    REQUIRE(toPlace1
            == std::vector<std::pair<uint16_t, int64_t>>{{dai::drop_rpc::DROP, first}, {dai::drop_rpc::DROP, first + apart}, {dai::drop_rpc::GO, second}});
}

namespace {

// Camera A -> qA -> node A -> gA and camera B -> qB -> node B -> gB, where gA and gB are the inputs of one drop group
struct Branches {
    dai::MessageQueue qA{"qA", 4, false}, qB{"qB", 1, false}, gA{"gA", 4, false}, gB{"gB", 4, false}, user{"user", 4, false};
    std::shared_ptr<dai::DropGroups> groups;

    explicit Branches(bool userWantsA) {
        std::vector<dai::DropGroups::Node> nodes(5);
        nodes[0].consumers = {&qA};
        nodes[1].consumers = {&qB};
        nodes[2].inputs = {&qA};
        nodes[2].consumers = {&gA};
        if(userWantsA) nodes[2].consumers.push_back(&user);
        nodes[3].inputs = {&qB};
        nodes[3].consumers = {&gB};
        nodes[4].inputs = {&gA, &gB};
        groups = dai::DropGroups::attach({{&gA, group(0)}, {&gB, group(0)}}, nodes, nullptr);
    }
};

// The same with branch B on a device, where camera B -> dIn -> XLinkOut, and the host's XLinkInHost -> gB
struct Bridged {
    dai::MessageQueue dIn{"dIn", 1, false}, qA{"qA", 4, false}, gA{"gA", 4, false}, gB{"gB", 4, false};
    std::shared_ptr<dai::DropGroups> device, host;
    std::vector<uint16_t> calls;

    Bridged() {
        std::vector<dai::DropGroups::Node> onDevice(2);
        onDevice[0].consumers = {&dIn};
        onDevice[1].inputs = {&dIn};
        onDevice[1].bridge = 9;
        onDevice[1].sends = true;
        std::vector<dai::DropGroups::Node> onHost(4);
        onHost[0].consumers = {&gB};
        onHost[0].bridge = 9;
        onHost[1].consumers = {&qA};
        onHost[2].inputs = {&qA};
        onHost[2].consumers = {&gA};
        onHost[3].inputs = {&gA, &gB};
        device = dai::DropGroups::attach({}, onDevice, [this](uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs) {
            calls.push_back(method);
            host->receive(method, id, slotNs, toleranceNs);
        });
        host = dai::DropGroups::attach({{&gA, group(0)}, {&gB, group(0)}}, onHost, [this](uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs) {
            calls.push_back(method);
            device->receive(method, id, slotNs, toleranceNs);
        });
    }
};

}  // namespace

TEST_CASE("A frame that a queue evicts drops its set and the frames that only fed that set") {
    Branches b(false);
    b.qA.send(frame(0));
    b.qB.send(frame(0));
    b.qB.send(frame(1));  // qB holds one frame: it evicts frame 0, so set 0 is lost
    REQUIRE(drain(b.qA).empty());
    REQUIRE(drain(b.qB) == std::vector<int>{1});
    b.qA.send(frame(0));  // a late copy
    REQUIRE(drain(b.qA).empty());
}

TEST_CASE("A frame that someone else still wants is not dropped") {
    Branches b(true);
    b.qA.send(frame(0));
    b.qB.send(frame(0));
    b.qB.send(frame(1));
    REQUIRE(drain(b.qA) == std::vector<int>{0});
}

TEST_CASE("A frame lost on a device drops its set on the host and the frames that only fed it") {
    Bridged p;
    p.qA.send(frame(0));
    p.dIn.send(frame(0));
    p.dIn.send(frame(1));  // evicts frame 0 on the device
    REQUIRE(p.calls == std::vector<uint16_t>{dai::drop_rpc::DOWN});
    REQUIRE(drain(p.qA).empty());
    p.gA.send(frame(1));
    p.gB.send(frame(1));
    REQUIRE(drain(p.gA) == std::vector<int>{1});
    REQUIRE(drain(p.gB) == std::vector<int>{1});
}

TEST_CASE("A set dropped on the host drops the frames on a device that only fed it") {
    Bridged p;
    p.dIn.send(frame(0));  // waits on the device
    p.gA.send(frame(0));
    p.gA.send(frame(1));
    p.gB.send(frame(1));  // gB never got frame 0: set 0 is lost
    REQUIRE(p.calls == std::vector<uint16_t>{dai::drop_rpc::UP});
    REQUIRE(drain(p.dIn).empty());
    REQUIRE(drain(p.gA) == std::vector<int>{1});
}

TEST_CASE("An input can be in one drop group only") {
    dai::Pipeline pipeline(false);
    auto sync = pipeline.create<dai::node::Sync>();
    const auto first = pipeline.createDropGroup(1ms);
    const auto second = pipeline.createDropGroup(1ms);
    REQUIRE(first.getId() != second.getId());
    auto& input = sync->inputs["a"];
    input.setDropGroup(first);
    input.setDropGroup(first);
    REQUIRE_THROWS(input.setDropGroup(second));
    REQUIRE(input.getDropGroup().getId() == first.getId());
    REQUIRE_THROWS(pipeline.createDropGroup(-1ms));
}

TEST_CASE("An input can only join a drop group of its own pipeline") {
    dai::Pipeline pipeline(false);
    dai::Pipeline other(false);
    auto sync = pipeline.create<dai::node::Sync>();
    REQUIRE_THROWS(sync->inputs["a"].setDropGroup(other.createDropGroup(1ms)));
    REQUIRE_THROWS(sync->inputs["a"].setDropGroup(dai::DropGroup()));
    REQUIRE(sync->inputs["a"].getDropGroup().getId() == -1);
}

TEST_CASE("Every copy of a drop group, its inputs and the schema get its new tolerance") {
    dai::Pipeline pipeline(false);
    auto sync = pipeline.create<dai::node::Sync>();
    sync->setRunOnHost(true);  // the schema has no device for it
    auto g = pipeline.createDropGroup(1ms);
    const auto copy = g;
    sync->inputs["a"].setDropGroup(g);
    sync->inputs["b"].setDropGroup(copy);
    g.setTolerance(5ms);
    REQUIRE(copy.getTolerance() == 5ms);
    REQUIRE(sync->inputs["a"].getDropGroup().getTolerance() == 5ms);
    REQUIRE(sync->inputs["b"].getDropGroup().getTolerance() == 5ms);
    REQUIRE_THROWS(g.setTolerance(-1ms));
    REQUIRE(g.getTolerance() == 5ms);
    int members = 0;
    const auto schema = pipeline.getPipelineSchema();
    for(const auto& [key, io] : schema.nodes.at(sync->id).ioInfo) {
        if(io.dropGroup.id != g.getId()) continue;
        members++;
        REQUIRE(io.dropGroup.toleranceNs == std::chrono::nanoseconds(5ms).count());
    }
    REQUIRE(members == 2);
}

TEST_CASE("A drop group can't change once its pipeline is gone") {
    dai::DropGroup g;
    REQUIRE_THROWS(g.setTolerance(1ms));
    {
        dai::Pipeline pipeline(false);
        g = pipeline.createDropGroup(1ms);
        REQUIRE(g.getTolerance() == 1ms);
    }
    REQUIRE_THROWS(g.getTolerance());
    REQUIRE_THROWS(g.setTolerance(2ms));
}

namespace {

class Source : public dai::NodeCRTP<dai::node::ThreadedHostNode, Source> {
   public:
    constexpr static const char* NAME = "Source";
    Output a{*this, {"a", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, true}}}}};
    Output b{*this, {"b", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, true}}}}};
    void run() override {
        for(int i = 0; i < 6 && mainLoop(); i++) {
            a.send(frame(i));
            if(i != 3) b.send(frame(i));
        }
        while(mainLoop()) std::this_thread::sleep_for(1ms);
    }
};

class Sink : public dai::NodeCRTP<dai::node::ThreadedHostNode, Sink> {
   public:
    constexpr static const char* NAME = "Sink";
    Input a{*this, {"a", DEFAULT_GROUP, true, 8, {{{dai::DatatypeEnum::Buffer, true}}}, true}};
    Input b{*this, {"b", DEFAULT_GROUP, true, 8, {{{dai::DatatypeEnum::Buffer, true}}}, true}};
    std::mutex mtx;
    std::vector<std::pair<int, int>> sets;
    void run() override {
        while(mainLoop()) {
            auto first = a.tryGet<dai::Buffer>();
            if(!first) {
                std::this_thread::sleep_for(1ms);
                continue;
            }
            auto second = b.get<dai::Buffer>();
            std::lock_guard<std::mutex> lock(mtx);
            sets.emplace_back(indexOf(first), indexOf(second));
        }
    }
};

}  // namespace

TEST_CASE("Node inputs in a drop group get the same frames") {
    dai::Pipeline pipeline(false);
    auto source = pipeline.create<Source>();
    auto sink = pipeline.create<Sink>();
    source->a.link(sink->a);
    source->b.link(sink->b);
    const auto g = pipeline.createDropGroup(1ms);
    sink->a.setDropGroup(g);
    sink->b.setDropGroup(g);
    pipeline.start();
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while(std::chrono::steady_clock::now() < deadline) {
        {
            std::lock_guard<std::mutex> lock(sink->mtx);
            if(sink->sets.size() >= 5) break;
        }
        std::this_thread::sleep_for(5ms);
    }
    pipeline.stop();
    std::lock_guard<std::mutex> lock(sink->mtx);
    REQUIRE(sink->sets == std::vector<std::pair<int, int>>{{0, 0}, {1, 1}, {2, 2}, {4, 4}, {5, 5}});
}

namespace {

class ShiftedSource : public dai::NodeCRTP<dai::node::ThreadedHostNode, ShiftedSource> {  // b's frames come 3 ms after a's
   public:
    constexpr static const char* NAME = "ShiftedSource";
    Output a{*this, {"a", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, true}}}}};
    Output b{*this, {"b", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, true}}}}};
    void run() override {
        for(int i = 0; mainLoop(); i++) {
            a.send(frame(i));
            b.send(frame(i, 3ms));
            std::this_thread::sleep_for(2ms);
        }
    }
};

}  // namespace

TEST_CASE("A running pipeline matches the frames of a drop group with the tolerance set while it runs") {
    dai::Pipeline pipeline(false);
    auto source = pipeline.create<ShiftedSource>();
    auto sink = pipeline.create<Sink>();
    source->a.link(sink->a);
    source->b.link(sink->b);
    auto g = pipeline.createDropGroup(1ms);
    sink->a.setDropGroup(g);
    sink->b.setDropGroup(g);
    pipeline.start();
    std::this_thread::sleep_for(200ms);
    {
        std::lock_guard<std::mutex> lock(sink->mtx);
        REQUIRE(sink->sets.empty());
    }
    g.setTolerance(5ms);
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    size_t sets = 0;
    while(sets < 5 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
        std::lock_guard<std::mutex> lock(sink->mtx);
        sets = sink->sets.size();
    }
    pipeline.stop();
    std::lock_guard<std::mutex> lock(sink->mtx);
    REQUIRE(sink->sets.size() >= 5);
    for(const auto& [first, second] : sink->sets) REQUIRE(first == second);
}
