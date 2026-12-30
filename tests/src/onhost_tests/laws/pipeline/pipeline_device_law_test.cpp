#include "pipeline_rig.hpp"

static int64_t numberOf(const std::shared_ptr<dai::ADatatype>& message) {
    return std::dynamic_pointer_cast<dai::Buffer>(message)->getSequenceNum();
}
static std::vector<int64_t> receive(dai::MessageQueue& q, size_t count) {  // Waits for count messages, and then takes all that are there
    std::vector<int64_t> ids;
    for(bool timedOut = false; ids.size() < count && !timedOut;)
        if(const auto m = q.get<dai::Buffer>(20s, timedOut)) ids.push_back(m->getSequenceNum());
    for(const auto id : drain(q)) ids.push_back(id);
    std::sort(ids.begin(), ids.end());
    return ids;
}

template <typename Done>
static std::vector<int64_t> receive(FakeCamera& camera, const std::string& stream, Done done) {  // Until done(numbers)
    std::vector<int64_t> ids;
    auto reader = std::async(std::launch::async, [&] {
        while(!done(ids)) {
            const auto m = camera.receiveMessage(stream);
            if(!m) return;
            ids.push_back(numberOf(m));
        }
    });
    if(reader.wait_for(20s) != std::future_status::ready) camera.end();  // Ends the reader
    reader.get();
    return ids;
}

static std::string onlyStream(const FakeCamera& camera) {
    const auto schema = camera.schema();
    std::string found;
    for(const auto& [_, node] : schema.nodes) found += streamOf(node);
    return found;
}

TEST_CASE("a message reaches each linked input and each queue one time, over each border between cameras and host, and an input knows its camera") {
    const auto seed = seeds(6);
    Rand r(seed);
    const int cameras = static_cast<int>(seed) % 3 + 1, count = r.integer(cameras, 6);
    Rig rig(cameras);
    using Port = std::pair<int, int>;  // Number of the node, and of its input or output
    std::vector<int> home;             // The camera of each node, or -1 for the host
    std::vector<std::shared_ptr<dai::Node>> nodes;
    for(int i = 0; i < count; ++i) {
        home.push_back(i < cameras ? i : r.integer(-1, cameras - 1));
        nodes.push_back(home[i] < 0 ? std::shared_ptr<dai::Node>(rig.p.create<HostNode>()) : rig.script(home[i]));
    }
    const auto name = [](int port, bool isOutput) { return std::string(1, static_cast<char>((isOutput ? 'x' : 'a') + port)); };
    const auto output = [&](Port x) -> dai::Node::Output& { return (*nodes[x.first]->getOutputMapRefs()[0])[name(x.second, true)]; };
    const auto input = [&](Port x) -> dai::Node::Input& { return (*nodes[x.first]->getInputMapRefs()[0])[name(x.second, false)]; };
    std::set<std::pair<Port, Port>> links;
    std::map<Port, std::vector<std::shared_ptr<dai::MessageQueue>>> queues;
    std::vector<std::pair<std::shared_ptr<dai::InputQueue>, Port>> feeders;
    const auto any = [&] { return Port{r.integer(0, count - 1), r.integer(0, 1)}; };
    for(int i = r.integer(3, 9); i > 0; --i) {
        const auto from = any(), to = any();
        if(links.insert({from, to}).second) output(from).link(input(to));
        if(i % 3 == 0) queues[from].push_back(output(from).createOutputQueue(100, true));
        if(i % 4 == 0) feeders.emplace_back(input(to).createInputQueue(100, true), to);
    }
    for(int n = 0; n < count; ++n)
        for(int i = 0; i < 2; ++i) {
            std::set<int> from;
            for(const auto& [a, b] : links)
                if(b == Port{n, i} && home[a.first] >= 0) from.insert(home[a.first]);
            if(from.size() > 1) CHECK_THROWS_WITH(input({n, i}).getSourceDevice(), ContainsSubstring("more than one device"));
            if(from.size() > 1) continue;
            const auto expected = from.empty() ? nullptr : rig.devices[*from.begin()];
            CHECK(input({n, i}).getSourceDevice() == expected);
            int copies = 0;
            for(const auto& copy : nodes[n]->getInputs())
                if(copy.getName() == name(i, false)) copies += copy.getSourceDevice() == expected;
            CHECK(copies == 1);
        }
    rig.p.enablePipelineDebugging(cameras == 1);  // Changes nothing for the messages
    rig.p.start();

    const auto streams = [&](Port x, bool isOutput) {  // Of a port of a camera
        const auto schema = rig.cameras[home[x.first]]->schema();
        std::vector<std::string> found;
        for(const auto& c : schema.connections) {
            if((isOutput ? c.node1Id : c.node2Id) != nodes[x.first]->id || (isOutput ? c.node1Output : c.node2Input) != name(x.second, isOutput)) continue;
            const auto stream = streamOf(schema.nodes.at(isOutput ? c.node2Id : c.node1Id));
            if(!stream.empty()) found.push_back(stream);
        }
        return found;
    };
    for(int round = 0; round < 2; ++round) {  // A message that comes two times takes the place of a message of the second round
        std::map<Port, std::vector<int64_t>> expected;
        int64_t id = 100 * round;
        for(int n = 0; n < count; ++n)
            for(int o = 0; o < 2; ++o) {
                const Port from{n, o};
                bool leaves = queues.count(from) > 0;
                ++id;
                for(const auto& [a, b] : links) {
                    if(a != from || (home[n] >= 0 && home[n] == home[b.first])) continue;  // The firmware does the links inside of a camera
                    expected[b].push_back(id), leaves = true;
                }
                if(home[n] < 0) {
                    output(from).send(numbered(id));
                    continue;
                }
                const auto found = streams(from, true);
                REQUIRE(found.size() == size_t(leaves));
                if(leaves) CHECK(rig.cameras[home[n]]->send(found[0], numbered(id)));
            }
        for(const auto& [feeder, to] : feeders) {
            feeder->send(numbered(++id));
            expected[to].push_back(id);
        }
        for(int n = 0; n < count; ++n)
            for(int i = 0; i < 2; ++i) {
                const Port to{n, i};
                if(home[n] < 0) {
                    CHECK(receive(input(to), expected[to].size()) == expected[to]);
                    continue;
                }
                const auto found = streams(to, false);
                REQUIRE(found.size() == size_t(!expected[to].empty()));
                if(found.empty()) continue;
                auto got = receive(*rig.cameras[home[n]], found[0], [&](const auto& ids) { return ids.size() == expected[to].size(); });
                std::sort(got.begin(), got.end());
                CHECK(got == expected[to]);
            }
        for(const auto& [from, all] : queues)
            for(const auto& q : all) CHECK(receive(*q, 1) == std::vector<int64_t>{100 * round + 2 * from.first + from.second + 1});
    }
}

TEST_CASE("a camera that reads nothing does not hold up the camera that sends to it, and then gets the newest messages") {
    Rig rig(2);
    const auto a = rig.script(0), b = rig.script(1);
    a->outputs["out"].link(b->inputs["in"]);
    const auto host = a->outputs["out"].createOutputQueue(100, true);
    rig.p.start();
    const auto out = onlyStream(*rig.cameras[0]), in = onlyStream(*rig.cameras[1]);
    std::vector<int64_t> all;
    for(int i = 0; i < 40; ++i) {
        const auto message = numbered(i);
        message->setData(std::vector<uint8_t>(1 << 20));
        REQUIRE(rig.cameras[0]->send(out, message));
        all.push_back(i);
    }
    CHECK(receive(*host, all.size()) == all);
    const auto got = receive(*rig.cameras[1], in, [&](const auto& ids) { return !ids.empty() && ids.back() == all.back(); });
    REQUIRE_FALSE(got.empty());
    CHECK((std::is_sorted(got.begin(), got.end()) && got.back() == all.back() && got.size() < all.size()));
}
