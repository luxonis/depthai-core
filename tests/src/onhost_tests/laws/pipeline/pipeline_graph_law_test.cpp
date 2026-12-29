#include "../../../helpers/law_test.hpp"
using Catch::Matchers::ContainsSubstring;
using dai::DatatypeEnum;

namespace {
struct GraphNode : dai::node::CustomThreadedNode<GraphNode> {
    // The ports without a name get their name from the node. The last output does not fit to the last input
    Input in0{*this, {"in", DEFAULT_GROUP, false, 100}}, in1{*this, {"", DEFAULT_GROUP, false, 100}},
        in2{*this, {"", DEFAULT_GROUP, false, 100, {{DatatypeEnum::NNData, false}}}};
    Output out0{*this, {"out"}}, out1{*this, {""}}, out2{*this, {"", DEFAULT_GROUP, {{DatatypeEnum::ImgFrame, false}}}};
    std::array<Input*, 3> ins{&in0, &in1, &in2};
    std::array<Output*, 3> outs{&out0, &out1, &out2};
    void run() override {}
};
}  // namespace
using Link = std::array<int64_t, 4>;  // Node id and port number of the output, node id and port number of the input

TEST_CASE("the pipeline contains exactly the nodes and the links that were added and not removed") {
    Rand r(seeds(25));
    dai::Pipeline p(false), other(false);
    const auto foreign = other.create<GraphNode>();
    std::vector<std::shared_ptr<GraphNode>> nodes, removed;
    std::set<Link> links;
    std::set<dai::Node::Input*> stale;  // isConnected() stays true when the node at the other end was removed
    auto any = [&] { return nodes[static_cast<size_t>(r.integer(0, static_cast<int>(nodes.size()) - 1))]; };
    for(int step = 0; step < 60; ++step) {
        const int action = step == 29 ? 0 : step == 30 ? 1 : r.integer(0, 9);  // Step 30 removes the new node of step 29, which has a link
        if(nodes.empty() || action == 0) {
            const auto node = std::make_shared<GraphNode>(), peer = nodes.empty() ? node : any();
            node->out0.link(peer->in1);  // A link is also permitted before the node is in the pipeline
            p.add(node);
            nodes.push_back(node);
            links.insert({node->id, 0, peer->id, 1});
        } else if(action == 1) {
            const auto node = step == 30 ? nodes.back() : any();
            for(const auto& [from, o, to, i] : links)
                if(from == node->id) stale.insert(std::static_pointer_cast<GraphNode>(p.getNode(to))->ins[static_cast<size_t>(i)]);
            p.remove(node);
            nodes.erase(std::find(nodes.begin(), nodes.end(), node));
            removed.push_back(node);
            for(auto it = links.begin(); it != links.end();) {
                const bool gone = (*it)[0] == node->id || (*it)[2] == node->id;
                it = gone ? links.erase(it) : std::next(it);
            }
        } else {
            const auto from = any(), to = any();
            const int o = r.integer(0, 2), i = r.integer(0, 2);
            const Link link{from->id, o, to->id, i};
            auto& out = *from->outs[static_cast<size_t>(o)];
            auto& in = *to->ins[static_cast<size_t>(i)];
            if(action < 4) {
                if(links.erase(link)) {
                    out.unlink(in);
                } else {
                    REQUIRE_THROWS_AS(out.unlink(in), std::logic_error);
                }
            } else if(o == 2 && i == 2) {
                REQUIRE_THROWS_AS(out.link(in), std::runtime_error);
            } else if(links.insert(link).second) {
                out.link(in);
            } else {
                REQUIRE_THROWS_AS(out.link(in), std::logic_error);
            }
            REQUIRE_THROWS_AS(out.link(foreign->in0), std::runtime_error);
            REQUIRE_THROWS_AS(foreign->out0.link(in), std::runtime_error);
            REQUIRE_THROWS_AS(p.add(from), std::invalid_argument);
            REQUIRE_THROWS_AS(p.add(foreign), std::invalid_argument);
            REQUIRE_THROWS(p.remove(foreign));
            REQUIRE_THROWS(p.remove(std::make_shared<GraphNode>()));
            REQUIRE_THROWS_AS(p.addDevice(std::shared_ptr<dai::Device>()), std::invalid_argument);
        }

        using Named = std::tuple<int64_t, std::string, int64_t, std::string>;
        std::multiset<Named> expected, connections, schemaConnections;
        for(const auto& [from, o, to, i] : links) {
            const auto a = std::static_pointer_cast<GraphNode>(p.getNode(from)), b = std::static_pointer_cast<GraphNode>(p.getNode(to));
            expected.emplace(from, a->outs[static_cast<size_t>(o)]->getName(), to, b->ins[static_cast<size_t>(i)]->getName());
        }
        for(const auto& c : p.getConnections()) connections.emplace(c.outputId, c.outputName, c.inputId, c.inputName);
        REQUIRE(connections == expected);
        const auto schema = p.getPipelineSchema(dai::SerializationType::JSON, false);
        for(const auto& c : schema.connections) schemaConnections.emplace(c.node1Id, c.node1Output, c.node2Id, c.node2Input);
        REQUIRE(schemaConnections == expected);
        const auto all = p.getAllNodes();
        REQUIRE(std::vector<std::shared_ptr<dai::Node>>(nodes.begin(), nodes.end()) == all);
        REQUIRE(schema.nodes.size() == nodes.size());
        for(const auto& node : nodes) {
            REQUIRE(schema.nodes.at(node->id).ioInfo.size() == 6);  // No two ports of a node have the same name
            for(size_t i = 0; i < 3; ++i) {
                const bool linked = std::any_of(links.begin(), links.end(), [&](const Link& l) { return l[2] == node->id && l[3] == static_cast<int64_t>(i); });
                if(stale.count(node->ins[i]) == 0) REQUIRE(node->ins[i]->isConnected() == linked);
                const auto fromOutput =
                    std::count_if(links.begin(), links.end(), [&](const Link& l) { return l[0] == node->id && l[1] == static_cast<int64_t>(i); });
                REQUIRE(node->outs[i]->getConnections().size() == size_t(fromOutput));
            }
        }
    }

    std::map<dai::Node::Input*, std::multiset<int64_t>> expected;
    for(const auto& node : nodes) {
        node->out0.send(numbered(10 * node->id));
        for(size_t o = 1; o < 3; ++o) CHECK(node->outs[o]->trySend(numbered(10 * node->id + int64_t(o))));
    }
    for(const auto& [from, o, to, i] : links) expected[std::static_pointer_cast<GraphNode>(p.getNode(to))->ins[static_cast<size_t>(i)]].insert(10 * from + o);
    for(const auto& node : nodes)
        for(auto* in : node->ins) {
            const auto got = drain(*in);
            CHECK(std::multiset<int64_t>(got.begin(), got.end()) == expected[in]);
        }
}

TEST_CASE("a port without a name gets the name of its node and a number") {
    dai::Pipeline p(false);
    const auto node = p.create<GraphNode>();
    CHECK(node->in1.getName() == "_HostNode_input_0");
    CHECK(node->in2.getName() == "_HostNode_input_1");
    CHECK(node->out1.getName() == "_HostNode_output_0");
    CHECK(node->out2.getName() == "_HostNode_output_1");
}

namespace {
struct Asking : dai::node::CustomThreadedNode<Asking> {  // Says which messages each input needs, for a link from node to node
    Input a{*this, {"a"}}, b{*this, {"b", DEFAULT_GROUP, false, 4, {{DatatypeEnum::NNData, false}}}};
    Output image{*this, {"image", DEFAULT_GROUP, {{DatatypeEnum::ImgFrame, false}}}};
    bool offers = true;
    std::vector<std::pair<Input&, std::shared_ptr<dai::Capability>>> getRequiredInputs() override {
        const auto any = std::make_shared<dai::ImgFrameCapability>();
        return {{a, any}, {b, any}};
    }
    Output* requestOutput(const dai::Capability&, bool) override {
        return std::exchange(offers, false) ? &image : nullptr;
    }
    void run() override {}
};
}  // namespace
TEST_CASE("a link to a node links each input that fits, and a link from a node only what the node offers") {
    dai::Pipeline p(false);
    const auto from = p.create<Asking>(), to = p.create<Asking>(), other = p.create<Asking>();
    from->image.link(to);
    from->dai::Node::link(other);
    CHECK((to->a.isConnected() && other->a.isConnected() && p.getConnections().size() == 2));
    CHECK_THROWS(from->image.link(std::shared_ptr<dai::Node>()));
    CHECK_THROWS(from->dai::Node::link(std::shared_ptr<dai::Node>()));
    CHECK_THROWS(from->image.link(std::static_pointer_cast<dai::Node>(p.create<GraphNode>())));  // Does not say what it needs
}

TEST_CASE("trySend is true if and only if each linked input got the message") {
    dai::Pipeline p(false);
    const auto a = p.create<GraphNode>(), b = p.create<GraphNode>();
    const bool full0 = GENERATE(false, true), full1 = GENERATE(false, true);
    std::vector<std::pair<dai::Node::Input*, bool>> inputs{{&b->in0, full0}, {&b->in1, full1}};
    for(const auto& [in, full] : inputs) {
        a->out0.link(*in);
        in->setBlocking(true);
        in->setMaxSize(1);
        if(full) in->send(numbered(0));
    }
    CHECK(a->out0.trySend(numbered(1)) == (!full0 && !full1));
    for(const auto& [in, full] : inputs) CHECK(drain(*in) == std::vector<int64_t>{full ? 0 : 1});
}

TEST_CASE("an output can be linked to an input if and only if a message type exists that fits both") {
    dai::Pipeline p(false);
    const auto a = p.create<GraphNode>(), b = p.create<GraphNode>();
    const int count = static_cast<int>(DatatypeEnum::COUNT);
    const auto accepts = [](int declared, int type) {  // Each declared type is there without and with its descendants
        return declared / 2 == type || (declared % 2 == 1 && dai::isDatatypeSubclassOf(DatatypeEnum(declared / 2), DatatypeEnum(type)));
    };
    int possible = 0;
    for(int i = 0; i < 2 * count; ++i)
        for(int j = 0; j < 2 * count; ++j) {
            a->out0.setPossibleDatatypes({{DatatypeEnum(i / 2), i % 2 == 1}});
            b->in0.setPossibleDatatypes({{DatatypeEnum(j / 2), j % 2 == 1}});
            bool common = false;
            for(int t = 0; t < count; ++t) common |= accepts(i, t) && accepts(j, t);
            CAPTURE(i, j);
            REQUIRE(a->out0.canConnect(b->in0) == common);
            possible += common;
        }
    CHECK(possible > 2 * count);
}

namespace {
struct MapNode : dai::node::CustomThreadedNode<MapNode> {
    Input in{*this, {"in"}};
    Output out{*this, {"out"}};
    InputMap inputs{*this, "map", {}};
    OutputMap outputs{*this, "map", {}};
    void run() override {}
};
struct Quiet : dai::Node {  // Without a thread
    const bool host;
    explicit Quiet(bool host) : host(host) {}
    const char* getName() const override {
        return "Quiet";
    }
    bool runOnHost() const override {
        return host;
    }
};
}  // namespace

TEST_CASE("a port of a map exists one time for each group and name, and a pipeline refuses two ports with one name") {
    using Key = std::pair<std::string, std::string>;
    dai::Pipeline p(false);
    const auto from = p.create<MapNode>(), to = p.create<MapNode>();
    const std::vector<Key> keys{{"", "a"}, {"", "b"}, {"g", "a"}, {"h", "a"}};
    for(const auto& key : keys) from->outputs[key].link(to->inputs[key]);
    for(size_t i = 0; i < keys.size(); ++i) from->outputs[keys[i]].send(numbered(static_cast<int64_t>(i)));
    for(size_t i = 0; i < keys.size(); ++i) CHECK(drain(to->inputs[keys[i]]) == std::vector<int64_t>{int64_t(i)});
    CHECK(to->getInputs().size() == 1 + keys.size());
    CHECK_NOTHROW(p.getPipelineSchema());
    to->in.setName("out");
    CHECK_THROWS_WITH(p.getPipelineSchema(), ContainsSubstring("redefined"));
}

TEST_CASE("a node that runs on a camera must be a DeviceNode") {
    dai::Pipeline p(false);
    p.add(std::make_shared<Quiet>(false));
    CHECK_THROWS_AS(p.getPipelineSchema(), std::invalid_argument);
    p.enablePipelineDebugging(true);
    CHECK_THROWS_WITH(p.start(), ContainsSubstring("no assigned device"));
}

TEST_CASE("the schema describes each node, port and link completely, and pipeline debugging adds only its own nodes to it") {
    const auto seed = seeds(10);
    const bool debugging = GENERATE(false, true);
    Rand r(seed);
    dai::Pipeline p(false);
    std::vector<std::shared_ptr<dai::Node>> nodes;
    std::vector<int> parents;
    for(int i = 0; i < 5; ++i) {
        const auto node = std::make_shared<MapNode>();
        const auto from = i == 0 ? node : std::static_pointer_cast<MapNode>(nodes[static_cast<size_t>(r.integer(0, i - 1))]);
        nodes.push_back(node);
        parents.push_back(i == 0 ? -1 : r.integer(-1, i - 1));
        if(i > 0) parents.back() < 0 ? p.add(node) : nodes[static_cast<size_t>(parents.back())]->add(node);
        node->setAlias("alias " + std::to_string(i));
        node->in.setBlocking(r.integer(0, 1) == 1), node->in.setMaxSize(static_cast<unsigned>(r.integer(0, 9))),
            node->in.setWaitForMessage(r.integer(0, 1) == 1);
        if(from->out.getConnections().empty()) from->out.link(node->inputs[std::pair<std::string, std::string>("g", "x")]);
    }
    p.add(nodes[0]);  // With the nodes that it got before
    std::static_pointer_cast<MapNode>(nodes[2])->in.createInputQueue(3, true);
    nodes.push_back(p.getAllNodes().back()), parents.push_back(-1);
    // Without debugging, the start of a node without a thread is a crash
    if(debugging) nodes.push_back(std::make_shared<Quiet>(true)), parents.push_back(-1), p.add(nodes.back());

    std::map<int64_t, dai::NodeObjInfo> expected;
    for(size_t i = 0; i < nodes.size(); ++i) {
        auto& info = expected[nodes[i]->id];
        info.id = nodes[i]->id, info.parentId = parents[i] < 0 ? -1 : nodes[static_cast<size_t>(parents[i])]->id;
        info.name = nodes[i]->getName(), info.alias = nodes[i]->getAlias(), info.deviceNode = false, info.builtInNode = i == 5;
        for(const auto* in : nodes[i]->getInputRefs())
            info.ioInfo[{in->getGroup(), in->getName()}] = {in->getGroup(),
                                                            in->getName(),
                                                            dai::NodeIoInfo::Type::SReceiver,
                                                            in->getBlocking(),
                                                            static_cast<int>(in->getMaxSize()),
                                                            in->getWaitForMessage(),
                                                            0};
        for(const auto* out : nodes[i]->getOutputRefs())
            if(out->getName() != "pipelineEventOutput") {
                auto& io = info.ioInfo[{out->getGroup(), out->getName()}];
                io.group = out->getGroup(), io.name = out->getName(), io.type = dai::NodeIoInfo::Type::MSender, io.blocking = false;
            }
    }
    const auto connections = p.getConnections();
    p.enablePipelineDebugging(debugging);
    p.build();
    if(debugging) CHECK_NOTHROW(p.getPipelineState());
    if(!debugging) CHECK_THROWS_WITH(p.getPipelineState(), ContainsSubstring("debugging disabled"));
    const auto schema = p.getPipelineSchema(dai::SerializationType::JSON, false), all = p.getPipelineSchema(dai::SerializationType::JSON, true);
    std::set<uint32_t> ids;  // Free, but different for each port and without a gap
    size_t ports = 0;
    for(auto& [id, node] : expected)
        for(auto& [key, port] : node.ioInfo) ids.insert(port.id = schema.nodes.at(id).ioInfo.at(key).id), ++ports;
    CHECK((ids.size() == ports && *ids.begin() == 0 && *ids.rbegin() == ports - 1));
    CHECK(nlohmann::json(std::map<int64_t, dai::NodeObjInfo>(schema.nodes.begin(), schema.nodes.end())) == nlohmann::json(expected));
    using Named = std::tuple<int64_t, std::string, std::string, int64_t, std::string, std::string>;
    std::multiset<Named> links, gotLinks;
    for(const auto& c : connections) links.emplace(c.outputId, c.outputGroup, c.outputName, c.inputId, c.inputGroup, c.inputName);
    for(const auto& c : schema.connections) gotLinks.emplace(c.node1Id, c.node1OutputGroup, c.node1Output, c.node2Id, c.node2InputGroup, c.node2Input);
    CHECK((gotLinks == links && !links.empty()));

    std::multiset<std::string> added;
    std::set<int64_t> events, threaded;  // Nodes that have a link to the collector of events, and that must have it
    for(const auto& [id, node] : all.nodes) {
        if(expected.count(id) == 0) added.insert(node.name);
        if(expected.count(id) == 1 && node.name != "Quiet") threaded.insert(id);
    }
    for(const auto& c : all.connections)
        if(c.node1Output == "pipelineEventOutput" && all.nodes.at(c.node2Id).name == "PipelineEventAggregation") events.insert(c.node1Id);
    CHECK((added.empty() == !debugging && added.count("PipelineEventAggregation") == size_t(debugging)));
    CHECK(events == (debugging ? threaded : std::set<int64_t>{}));
}
