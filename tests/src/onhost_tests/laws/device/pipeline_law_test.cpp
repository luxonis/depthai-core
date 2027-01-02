#include "../../../helpers/fake_helpers.hpp"
#include "depthai/properties/internal/XLinkInProperties.hpp"
#include "depthai/properties/internal/XLinkOutProperties.hpp"
#include "pipeline/datatype/PacketizedData.hpp"
using Script = dai::node::Script;
using Edge = std::pair<std::string, std::string>;

static std::string port(int64_t node, const std::string& group, const std::string& name) {
    return std::to_string(node) + "_" + group + "_" + name;
}
template <typename Properties>
static std::string streamOf(const dai::NodeObjInfo& node) {
    Properties p;
    dai::utility::deserialize(node.properties, p);
    return p.streamName;
}

struct Sent {
    std::set<int64_t> nodes;
    std::multiset<Edge> edges;
    explicit Sent(const FakeCamera& camera) {
        const auto schema = camera.schema();
        std::map<int64_t, std::string> stream;
        for(const auto& [id, n] : schema.nodes) {
            CHECK(n.id == id);
            CHECK(n.deviceId == camera.id);
            CHECK(n.deviceNode);
            if(n.name == "XLinkIn") stream[id] = streamOf<dai::internal::XLinkInProperties>(n);
            if(n.name == "XLinkOut") stream[id] = streamOf<dai::internal::XLinkOutProperties>(n);
            if(!stream.count(id)) nodes.insert(id);
        }
        for(const auto& c : schema.connections) {
            const bool out = stream.count(c.node1Id), in = stream.count(c.node2Id);
            edges.insert({out ? stream[c.node1Id] : port(c.node1Id, c.node1OutputGroup, c.node1Output),
                          in ? stream[c.node2Id] : port(c.node2Id, c.node2InputGroup, c.node2Input)});
        }
    }
};

TEST_CASE("each camera gets exactly its nodes, links, scripts and streams of the pipeline", "[.]") {
    for(unsigned seed = 0; seed < 4; ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        std::array<FakeCamera, 2> cameras{FakeCamera(X_LINK_RVC4), FakeCamera(seed % 2 ? X_LINK_RVC4 : X_LINK_MYRIAD_X)};
        std::array<std::shared_ptr<dai::Device>, 2> devices;
        for(int d = 0; d < 2; ++d) devices[d] = std::make_shared<dai::Device>(cameras[d].info());
        dai::Pipeline p(devices[0]);
        std::vector<std::shared_ptr<Script>> scripts;
        std::vector<int> home;
        std::array<std::map<std::string, std::string>, 2> assets;
        std::array<std::set<int64_t>, 2> nodes;
        for(int n = 0; n < 5; ++n) {
            home.push_back(n < 2 ? n : r.integer(0, 1));
            const auto code = "a = '" + std::to_string(r.g()) + "'";
            scripts.push_back(p.create<Script>(devices[home[n]]));
            scripts[n]->setScript(code, "name" + std::to_string(n));
            scripts[n]->setAlias("alias" + std::to_string(n));
            nodes[home[n]].insert(scripts[n]->id);
            assets[home[n]]["/node/" + std::to_string(scripts[n]->id) + "/__script"] = code;
        }
        std::array<std::multiset<Edge>, 2> edges;
        std::array<std::set<Edge>, 2> bridges;
        std::set<Edge> links;
        for(int n = 0; n < 9; ++n) {
            const int a = n < 2 ? 0 : r.integer(0, 4), b = n < 2 ? n : r.integer(0, 4);
            const std::string o = r.integer(0, 1) ? "x" : "y", i = r.integer(0, 1) ? "u" : "v";
            const auto from = port(scripts[a]->id, "io", o), to = port(scripts[b]->id, "io", i);
            if(!links.insert({from, to}).second) continue;
            scripts[a]->outputs[o].link(scripts[b]->inputs[i]);
            if(home[a] == home[b]) {
                edges[home[a]].insert({from, to});
            } else {
                bridges[home[a]].insert({from, "__x_" + from}), bridges[home[b]].insert({"__x_" + to, to});
            }
        }
        const auto queue = scripts[0]->outputs["queue"].createOutputQueue();
        const auto input = scripts[1]->inputs["input"].createInputQueue();
        const auto hostIn = port(scripts[1]->id, "io", "input");
        bridges[home[0]].insert({port(scripts[0]->id, "io", "queue"), "__x_" + std::to_string(scripts[0]->id) + "_queue"});
        bridges[home[1]].insert({"__x_" + hostIn, hostIn});

        p.start();
        for(int d = 0; d < 2; ++d) {
            CAPTURE(d);
            edges[d].insert(bridges[d].begin(), bridges[d].end());
            const Sent sent(cameras[d]);
            CHECK(sent.nodes == nodes[d]);
            CHECK(sent.edges == edges[d]);
            std::map<std::string, std::string> got;
            for(const auto& [name, data] : cameras[d].assets()) got[name] = std::string(data.begin(), data.end());
            CHECK(got == assets[d]);
            std::vector<std::string> order;
            for(const auto& c : cameras[d].calls())
                for(auto name : {"setPipelineSchema", "setAssets", "readAssetStorageFromXLink", "waitForDeviceReady", "buildPipeline", "startPipeline"})
                    if(c.name == name) order.push_back(name);
            CHECK(order
                  == std::vector<std::string>{
                      "setPipelineSchema", "setAssets", "readAssetStorageFromXLink", "waitForDeviceReady", "buildPipeline", "startPipeline"});
        }
        for(size_t n = 0; n < scripts.size(); ++n) {
            const auto info = cameras[home[n]].schema().nodes.at(scripts[n]->id);
            CHECK(info.name == "Script");
            CHECK(info.alias == "alias" + std::to_string(n));
            dai::ScriptProperties properties;
            dai::utility::deserialize(info.properties, properties);
            CHECK(properties.scriptName == "name" + std::to_string(n));
        }
        CHECK(devices[0]->isPipelineRunning());
        CHECK_THROWS(devices[0]->startPipeline(p));
        p.stop();
        for(const auto& d : devices) CHECK(d->isClosed());
    }
}

static std::shared_ptr<dai::Buffer> randomMessage(Rand& r, int n) {
    std::shared_ptr<dai::Buffer> m;
    const int form = r.integer(0, 5);
    if(form == 0) m = std::make_shared<dai::Buffer>();
    if(form == 1) m = frameOf(randomImage(r, r.integer(1, 300), r.integer(1, 200)));
    if(form == 2) {
        const auto detections = std::make_shared<dai::ImgDetections>();
        for(int k = r.integer(0, 9); k > 0; --k)
            detections->detections.emplace_back(
                dai::RotatedRect({static_cast<float>(r.real(0, 1)), 0.5f}, {0.1f, 0.2f}, 3), static_cast<float>(r.real(0, 1)), static_cast<uint32_t>(k));
        m = detections;
    }
    if(form == 3) {
        const auto imu = std::make_shared<dai::IMUData>();
        imu->packets.resize(static_cast<size_t>(r.integer(1, 50)));
        for(auto& packet : imu->packets) packet.acceleroMeter.x = static_cast<float>(r.real(-9, 9));
        m = imu;
    }
    if(form == 4) m = std::make_shared<dai::Buffer>(), m->setData(bytes(r, static_cast<size_t>(r.integer(1, 60000))));
    if(form == 5) {
        const auto group = std::make_shared<dai::MessageGroup>();
        group->add("image", frameOf(randomImage(r, 30, 20)));
        group->add("empty", numbered(r.integer(0, 99)));
        m = group;
    }
    m->setSequenceNum(n);
    m->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(static_cast<int64_t>(r.g()) << 20)));
    m->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(static_cast<int64_t>(r.g()) << 20)));
    return m;
}
static void requireEqual(const std::shared_ptr<dai::ADatatype>& a, const std::shared_ptr<dai::ADatatype>& b) {
    REQUIRE(b != nullptr);
    const auto x = std::dynamic_pointer_cast<dai::MessageGroup>(a), y = std::dynamic_pointer_cast<dai::MessageGroup>(b);
    REQUIRE((x == nullptr) == (y == nullptr));
    if(x) {
        CHECK(x->getSequenceNum() == y->getSequenceNum());
        CHECK((x->getTimestamp() == y->getTimestamp() && x->getTimestampDevice() == y->getTimestampDevice()));
        REQUIRE(x->getMessageNames().size() == y->getMessageNames().size());
        for(const auto& name : x->getMessageNames()) requireEqual(x->get(name), y->get(name));
        return;
    }
    const auto p = a->data->getData(), q = b->data->getData();
    CHECK(std::equal(p.begin(), p.end(), q.begin(), q.end()));
    CHECK((dai::StreamMessageParser::serializeMetadata(a) == dai::StreamMessageParser::serializeMetadata(b)));
}

TEST_CASE("each message that goes through the device comes back one time, in order, with the same data and metadata", "[.]") {
    FakeCamera camera(mode() == "rvc2" ? X_LINK_MYRIAD_X : X_LINK_RVC4);
    Joined echo, sender;
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    const auto script = p.create<Script>();
    script->setScript("while True: node.io['out'].send(node.io['in'].get())");
    const auto in = script->inputs["in"].createInputQueue(4, true);
    const auto out = script->outputs["out"].createOutputQueue(4, true);
    p.start();
    echo.t = std::thread([&camera, from = FakeCamera::streamOf(script->inputs["in"]), to = FakeCamera::streamOf(script->outputs["out"])] {
        while(const auto packet = camera.receive(from))
            if(!camera.send(to, *packet)) break;
    });
    Rand r(3);
    std::vector<std::shared_ptr<dai::Buffer>> sent;
    for(int n = 0; n < 150; ++n) sent.push_back(randomMessage(r, n));
    sent.push_back(std::make_shared<dai::Buffer>());
    sent.back()->setData(bytes(r, 12 << 20));
    sent.push_back(numbered(7));
    sender.t = std::thread([in, sent] {
        try {
            for(const auto& m : sent) in->send(m);
        } catch(const dai::MessageQueue::QueueException&) {
        }
    });
    for(const auto& m : sent) {
        bool timedOut = false;
        requireEqual(m, out->get(5s, timedOut));
    }
    CHECK(out->tryGet() == nullptr);
    p.stop();
}

TEST_CASE("a message that the device sends in parts is one message on the host") {
    FakeCamera camera;
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    const auto script = p.create<Script>();
    script->setScript("pass");
    const auto stream = FakeCamera::streamOf(script->outputs["out"]);
    const auto out = script->outputs["out"].createOutputQueue(4, true);
    p.start();
    Rand r(4);
    for(size_t part : {1000, 5000, 100000}) {
        CAPTURE(part);
        const auto frame = frameOf(randomImage(r, 100, 40));
        const auto metadata = dai::StreamMessageParser::serializeMetadata(frame);
        std::vector<uint8_t> all(frame->getData().begin(), frame->getData().end());
        all.insert(all.end(), metadata.begin(), metadata.end());
        const auto packets = static_cast<uint32_t>((all.size() + part - 1) / part);
        camera.send(stream, std::make_shared<dai::PacketizedData>(packets, static_cast<uint32_t>(all.size())));
        for(size_t at = 0; at < all.size(); at += part) camera.send(stream, {all.begin() + at, all.begin() + std::min(all.size(), at + part)});
        bool timedOut = false;
        requireEqual(frame, out->get(5s, timedOut));
    }
    p.stop();
}

TEST_CASE("an error of a device at the start comes to the user with its text, and closes the devices that started") {
    const std::string call = GENERATE("setPipelineSchema", "setAssets", "readAssetStorageFromXLink", "waitForDeviceReady", "buildPipeline", "startPipeline");
    CAPTURE(call);
    std::array<FakeCamera, 2> cameras;
    std::array<std::shared_ptr<dai::Device>, 2> devices;
    dai::Pipeline p(false);
    for(int d = 0; d < 2; ++d) {
        devices[d] = std::make_shared<dai::Device>(cameras[d].info());
        p.create<Script>(devices[d])->setScript("pass");
    }
    const bool result = call == "waitForDeviceReady" || call == "buildPipeline";
    if(result) cameras[1].on(call, Json::array({false, "no memory for node 7"}));
    if(!result) {
        const auto read = [&](const Json& args) {
            if(call == "readAssetStorageFromXLink") cameras[1].receive(args.at(0));  // The firmware reads all bytes also after an error
            throw std::runtime_error("no memory for node 7");
            return Json();
        };
        cameras[1].on(call, read);
    }
    CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("no memory for node 7"));
    CHECK_FALSE(p.isRunning());
    CHECK(devices[0]->isClosed());
    CHECK(cameras[1].calls("startPipeline").size() == (call == "startPipeline"));
}

TEST_CASE("a loss of the link during the transfer of the assets is an error that says it") {
    FakeCamera camera;
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    p.create<Script>()->setScript(std::string(3 << 20, ' '));
    camera.on("readAssetStorageFromXLink", [&](const Json&) {
        camera.drop();
        return Json();
    });
    CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("lost during the asset storage transfer") && Catch::Matchers::ContainsSubstring(camera.id));
}

TEST_CASE("the end of the pipeline on the device ends the pipeline on the host") {
    FakeCamera camera;
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    p.create<Script>()->setScript("pass");
    p.start();
    REQUIRE(soon([&] { return !camera.calls("isPipelineRunning").empty(); }));
    CHECK(p.isRunning());
    camera.pipelineRunning = false;
    REQUIRE(soon([&] { return !p.isRunning(); }));  // The host asks each second. wait() has no limit
    p.wait();
}

TEST_CASE("stop() in a device log callback stops the pipeline") {
    FakeCamera camera;
    const auto device = std::make_shared<dai::Device>(camera.info());
    dai::Pipeline p(device);
    p.create<Script>()->setScript("pass");
    std::atomic<bool> stopped{false};
    device->addLogCallback([&](const dai::LogMessage&) {
        if(!stopped.exchange(true)) p.stop();
    });
    p.start();
    camera.sendLogs({dai::LogMessage{}});
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
    CHECK(stopped);
    CHECK(device->isClosed());
}

TEST_CASE("stop() in a device state callback stops the pipeline") {
    std::array<FakeCamera, 2> cameras;
    std::array<std::shared_ptr<dai::Device>, 2> devices;
    dai::Pipeline p(false);
    for(int d = 0; d < 2; ++d) {
        devices[d] = std::make_shared<dai::Device>(cameras[d].info());
        devices[d]->setMaxReconnectionAttempts(0);
        p.create<Script>(devices[d])->setScript("pass");
    }
    std::atomic<bool> stopped{false};
    p.setDeviceStateCallback([&](const std::shared_ptr<dai::Device>&, dai::DeviceState) {
        if(!stopped.exchange(true)) p.stop();
    });
    p.start();
    cameras[1].drop();
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
    CHECK(stopped);
    CHECK(devices[0]->isClosed());
}

TEST_CASE("a pipeline that needs more than the device has does not start", "[.]") {
    FakeCamera camera(X_LINK_MYRIAD_X);
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    const int nodes = GENERATE(1, 2, 3), queues = GENERATE(5, 32, 33);  // At most 32 inputs and outputs for each node of RVC2
    std::vector<std::shared_ptr<dai::MessageQueue>> all;
    for(int n = 0; n < nodes; ++n) {
        const auto script = p.create<Script>();
        script->setScript("pass");
        for(int q = 0; q < queues; ++q) all.push_back(script->outputs[std::to_string(q)].createOutputQueue());
    }
    const bool good = queues <= 32 && nodes * queues <= XLINK_MAX_STREAMS - 6;  // 6 streams are for the library: XLinkConstants.hpp
    CAPTURE(nodes, queues);
    if(good) CHECK_NOTHROW(p.start());
    if(!good) CHECK_THROWS(p.start());
    CHECK((camera.lastArgs("setPipelineSchema").is_null()) == !good);
}

TEST_CASE("a pipeline on cameras") {
    inNewProcesses(
        {{"each camera gets exactly its nodes, links, scripts and streams of the pipeline", {""}},
         {"each message that goes through the device comes back one time, in order, with the same data and metadata", {"LAW_MODE=rvc2", "LAW_MODE=rvc4"}},
         {"a pipeline that needs more than the device has does not start", {""}}});
}
