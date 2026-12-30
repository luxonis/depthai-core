#include <depthai/properties/GateProperties.hpp>
#include <depthai/properties/internal/XLinkOutProperties.hpp>

#include "../../../helpers/fake_helpers.hpp"
using Control = dai::DynamicCalibrationControl;
using C = Control::Commands;

namespace {
dai::CalibrationHandler named(const std::string& name) {
    dai::EepromData e;
    e.boardName = name;
    return dai::CalibrationHandler(e);
}
std::string text(const Control& c) {
    if(const auto* x = std::get_if<C::ApplyCalibration>(&c.command)) return "apply " + x->calibration.getEepromData().boardName + (x->flash ? " flash" : "");
    if(const auto* x = std::get_if<C::ComputeCalibrationMetrics>(&c.command)) return "metrics " + x->calibration.getEepromData().boardName;
    if(std::holds_alternative<C::StartCalibration>(c.command)) return "start";
    if(std::holds_alternative<C::StopCalibration>(c.command)) return "stop";
    if(std::holds_alternative<C::LoadImage>(c.command)) return "load";
    return std::holds_alternative<C::ResetData>(c.command) ? "reset" : "other";
}
}  // namespace

namespace dai::node {
struct AutoCalibrationTestAccess {  // The node with its real queues. The test answers in place of its DynamicCalibration and its Gate
    struct Node : AutoCalibration {
        std::exception_ptr error;
        std::promise<void> ended;
        Node() = default;
        explicit Node(const std::shared_ptr<Device>& device) : AutoCalibration(device) {}
        void run() override;
    };
    Pipeline pipeline{false};
    std::shared_ptr<Node> node;
    std::shared_ptr<MessageQueue> commands, gate, outputs;
    explicit AutoCalibrationTestAccess(const std::shared_ptr<Device>& device = nullptr)
        : node(device ? std::make_shared<Node>(device) : std::make_shared<Node>()) {
        pipeline.add(node);
        node->buildInternal();
        node->gate->initialConfig->fps = 7;
        node->dynamicCalibrationQueue.setMaxSize(100), node->coverageQueue.setMaxSize(100);  // The answers of the test come at once
        node->dynamicCalibration->calibrationOutput.link(node->dynamicCalibrationQueue);
        node->dynamicCalibration->coverageOutput.link(node->coverageQueue);
        node->dynamicCalibration->metricsOutput.link(node->metricsQueue);
        commands = node->dynamicCalibrationCommandQueue.createOutputQueue(100, true);
        gate = node->gateControlQueue.createOutputQueue(1000, true);
        outputs = node->output.createOutputQueue();
    }
    ~AutoCalibrationTestAccess() {
        node->stop();
        node->wait();
    }
    void finish() {  // The node ends by itself. When it does not, the test is red and ~AutoCalibrationTestAccess() stops the node
        REQUIRE(node->ended.get_future().wait_for(20s) == std::future_status::ready);
        node->wait();
    }
    void expect(const std::string& command) {
        bool timedOut = false;
        const auto c = commands->get<Control>(20s, timedOut);
        REQUIRE(c);
        REQUIRE(text(*c) == command);
    }
    void expectGate(bool open) {  // It opens before the command that needs images, and closes after them
        bool timedOut = false;
        const auto m = open ? gate->tryGet<GateControl>() : gate->get<GateControl>(20s, timedOut);
        REQUIRE(m);
        REQUIRE(m->open == open);
        if(open) CHECK((m->numMessages == -1 && m->fps == 7));
    }
    void coverage() {
        node->dynamicCalibration->coverageOutput.send(std::make_shared<CoverageData>());
    }
    void metrics(double data, double calibration) {
        auto m = std::make_shared<CalibrationMetrics>();
        m->dataConfidence = data, m->calibrationConfidence = calibration;
        node->dynamicCalibration->metricsOutput.send(m);
    }
    void result(const std::shared_ptr<DynamicCalibrationResult>& r) {
        node->dynamicCalibration->calibrationOutput.send(r);
        coverage();
    }
    void frame() {  // The gate is open: the next frame comes while the node waits
        node->dynamicCalibration->syncInput.send(std::make_shared<MessageGroup>());
    }
    bool hasAnswer() {
        return node->dynamicCalibrationQueue.has() || node->coverageQueue.has();
    }
    bool hasFrame() {
        return node->dynamicCalibration->syncInput.has();
    }
    void firstFrames(const std::vector<std::pair<int, int>>& sizes) {
        auto group = std::make_shared<MessageGroup>();
        for(size_t i = 0; i < sizes.size(); ++i) {
            auto f = std::make_shared<ImgFrame>();
            f->setWidth(static_cast<unsigned>(sizes[i].first)), f->setHeight(static_cast<unsigned>(sizes[i].second));
            group->add(i ? "right" : "left", f);
        }
        node->gateOutput.send(group);
    }
};
void AutoCalibrationTestAccess::Node::run() {
    try {
        if(device)
            AutoCalibration::run();
        else
            runOnStartMode(std::make_shared<CalibrationHandler>(named("0")));
    } catch(...) {
        error = std::current_exception();
    }
    ended.set_value();
}
}  // namespace dai::node
using Access = dai::node::AutoCalibrationTestAccess;

TEST_CASE("AutoCalibration follows the protocol of its documentation for each sequence of answers") {
    std::map<std::string, int> seen;
    const auto rare = [&] {
        int least = 100;
        for(const auto* name : {"passed", "passed flash", "failed", "new calibration to validate", "failed recalibration"}) least = std::min(least, seen[name]);
        return least < 3;
    };
    for(unsigned seed = 0; seed < 60 || (rare() && seed < 1000); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        Access t;
        auto& config = *t.node->initialConfig;
        config.maxIterations = static_cast<unsigned>(r.integer(0, 3));
        config.validationSetSize = r.integer(0, 3);
        config.maxImagesPerRecalibration = static_cast<unsigned>(r.integer(1, 3));
        config.flashCalibration = r.integer(0, 1) != 0;
        config.dataConfidenceThreshold = r.real(0.1, 0.9);
        config.calibrationConfidenceThreshold = r.real(0.1, 0.9);
        const auto confidence = [&](double threshold, bool good) {  // The answer at the threshold itself is not documented
            const double worse[] = {0, std::nextafter(threshold, 0)}, better[] = {std::nextafter(threshold, 1), 1};
            return (good ? better : worse)[r.integer(0, 1)];
        };
        std::string current = "0";
        const std::string flash = config.flashCalibration ? " flash" : "";
        const auto solution = [&](const std::string& name, double confidence) {
            dai::DynamicCalibrationResult::Data data;
            data.newCalibration = named(name);
            data.currentCalibration = named("old");
            data.dataConfidence = confidence;
            return std::make_shared<dai::DynamicCalibrationResult>(data, "");
        };
        const auto recalibrate = [&] {  // 5 tries
            for(int i = 0; i < 5; ++i) {
                t.expect("start");
                if(i == 0) t.expectGate(true);
                t.frame();
                for(unsigned image = 0; image < config.maxImagesPerRecalibration; ++image) {
                    const int answer = r.integer(0, 9);  // 0: a good calibration, 1: one from weak data, else no calibration yet
                    if(answer > 1) {
                        t.result(std::make_shared<dai::DynamicCalibrationResult>("Not enough data"));
                        continue;
                    }
                    const auto name = std::to_string(r.integer(1, 1000));
                    t.result(solution(name, confidence(config.dataConfidenceThreshold, answer == 0)));
                    t.expect("reset");
                    CHECK_FALSE(t.hasAnswer());  // Also no coverage from before the recalibration
                    if(answer == 1) break;
                    t.expectGate(false);
                    current = name;
                    return true;
                }
            }
            t.expect("stop");
            t.expectGate(false);
            CHECK_FALSE(t.hasAnswer());
            return false;
        };
        double data = 0, calibration = 0;
        const auto update = [&] {
            for(unsigned i = 0; i < config.maxIterations; ++i) {
                t.expect("reset");
                if(config.validationSetSize == 0) {
                    if(!recalibrate()) continue;
                    t.expect("apply " + current + flash);
                    return true;
                }
                for(int n = 0; n < config.validationSetSize; ++n) {
                    t.expect("load");
                    if(n == 0) t.expectGate(true);
                    t.frame();
                    t.coverage();
                }
                t.expect("metrics " + current);
                t.expectGate(false);
                const bool enough = r.integer(0, 3) != 0, good = r.integer(0, 3) == 0;
                data = confidence(config.dataConfidenceThreshold, enough);
                calibration = confidence(config.calibrationConfidenceThreshold, good);
                if(r.integer(0, 1)) t.result(solution("stale", 1));  // An answer from before the recalibration is not its result
                t.metrics(data, calibration);
                if(enough && good) {
                    t.expect("apply " + current + flash);
                    t.expect("reset");
                    return true;
                }
                if(enough) ++seen[recalibrate() ? "new calibration to validate" : "failed recalibration"];
            }
            t.expect("reset");
            data = calibration = 0;
            return false;
        };
        t.node->start();
        const bool passed = update();
        ++seen[passed ? "passed" + flash : "failed"];
        t.finish();
        const auto out = t.outputs->tryGet<dai::AutoCalibrationResult>();
        REQUIRE(out);
        CHECK((out->passed == passed && out->dataConfidence == data && out->calibrationConfidence == calibration));
        CHECK(out->calibration.getEepromData().boardName == current);
        CHECK_FALSE((t.commands->has() || t.outputs->has() || t.gate->has()));
        CHECK_FALSE(t.hasFrame());  // A frame from before the gate closed does not go to the next update
    }
    CAPTURE(seen);
    CHECK_FALSE(rare());
}

TEST_CASE("AutoCalibration refuses a negative validation set") {
    Access t;
    t.node->initialConfig->validationSetSize = -1;
    t.node->start();
    t.finish();
    REQUIRE(t.node->error);
    CHECK_THROWS_AS(std::rethrow_exception(t.node->error), std::invalid_argument);
    CHECK_FALSE(t.commands->has());
}

TEST_CASE("a stop ends an update without an error, and an applied calibration is told") {
    for(const auto& [validation, stopAt] : {std::pair{0, "start"}, {0, "stop"}, {1, "apply 0"}}) {
        CAPTURE(stopAt);
        Access t;
        t.node->initialConfig->validationSetSize = validation, t.node->initialConfig->maxImagesPerRecalibration = 1;
        t.node->initialConfig->flashCalibration = false;
        std::string last;
        t.commands->addCallback([&, stop = std::string(stopAt)](const std::shared_ptr<dai::ADatatype>& m) {  // In the thread of the node
            last = text(*std::static_pointer_cast<Control>(m));
            if(last == stop) return t.node->stop();
            if(last == "load") t.coverage();
            if(last == "metrics 0") t.metrics(1, 1);
            if(last == "start") t.result(std::make_shared<dai::DynamicCalibrationResult>("No data"));
        });
        t.node->start();
        t.finish();
        CHECK_FALSE(t.node->error);
        CHECK(last == stopAt);
        const auto out = t.outputs->tryGet<dai::AutoCalibrationResult>();
        CHECK((out && out->passed) == (validation == 1));
    }
}

namespace {
struct Oak {  // A camera with two sensors; its calibration is named "camera"
    FakeCamera camera;
    std::shared_ptr<dai::Device> device;
    explicit Oak(XLinkPlatform_t platform = X_LINK_RVC4) : camera(platform) {
        std::vector<dai::CameraFeatures> sensors;
        for(auto s : {Socket::CAM_B, Socket::CAM_C}) sensors.push_back(FakeCamera::sensor(s, dai::CameraSensorType::MONO, {{1280, 800}, {640, 400}}));
        camera.on("getConnectedCameraFeatures", sensors);
        setLenses("");
        device = std::make_shared<dai::Device>(camera.info());
    }
    void setLenses(const std::string& lenses) {
        dai::EepromData e;
        e.boardName = "camera", e.hardwareConf = lenses;
        dai::CalibrationHandler c(e);
        for(auto s : {Socket::CAM_B, Socket::CAM_C}) c.setCameraIntrinsics(s, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, 1280, 800);
        c.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {-7.5, 0, 0}, {-7.5, 0, 0});
        camera.setCalibration(c);
    }
};
}  // namespace

TEST_CASE("AutoCalibration lets only gated pairs through, without a load on the cameras and on the link") {
    const auto [platform, host] = GENERATE(table<XLinkPlatform_t, bool>({{X_LINK_RVC4, false}, {X_LINK_RVC4, true}, {X_LINK_MYRIAD_X, true}}));
    Oak oak(platform);
    dai::Pipeline p(oak.device);
    auto left = p.create<dai::node::Camera>()->build(Socket::CAM_B), right = p.create<dai::node::Camera>()->build(Socket::CAM_C);
    left->setIspNumFramesPool(0), right->setIspNumFramesPool(1);  // 0: the camera decides
    const auto node = p.create<dai::node::AutoCalibration>();
    CHECK_THROWS_AS(node->build(nullptr, right), std::invalid_argument);
    CHECK_THROWS_AS(node->build(left, nullptr), std::invalid_argument);
    node->build(left, right);
    const bool rvc2 = platform == X_LINK_MYRIAD_X;
    CHECK(((left->getIspNumFramesPool() > 0) == rvc2 && (right->getIspNumFramesPool() > 1) == rvc2));  // Only RVC2 needs more frames
    if(rvc2) CHECK_THROWS(node->setRunOnHost(false));
    node->setRunOnHost(host);
    p.start();
    const auto schema = oak.camera.schema();
    std::map<int64_t, std::string> names = {{left->id, "left"}, {right->id, "right"}, {node->id, "auto"}};
    std::map<std::string, dai::NodeObjInfo> nodes;
    for(const auto& [id, n] : schema.nodes) {
        if(!names.count(id)) names[id] = n.alias.empty() ? n.name : (n.parentId == node->id ? "" : "inner ") + n.alias;
        nodes[names[id]] = n;
    }
    std::set<std::pair<int64_t, std::string>> fed;
    std::map<std::string, int> links;
    for(const auto& c : schema.connections) {
        const auto from = names[c.node1Id], to = names[c.node2Id];
        CAPTURE(from, to, c.node2Input);
        fed.insert({c.node2Id, c.node2Input});
        ++links[from + " > " + to];
        if(from == "left" || from == "right") CHECK((to == "sync" && c.node2Input == from));
        if(from == "sync") CHECK(to == "gate");
    }
    for(const std::string link : {"left > sync", "right > sync", "sync > gate", host ? "gate > XLinkOut" : "gate > dynamicCalibration"})
        CHECK(links[link] == 1);
    for(const auto& [id, n] : schema.nodes) {  // Nothing waits for a message that nobody sends
        if(id != node->id && names[id] != "gate" && names[id] != "dynamicCalibration") continue;
        for(const auto& [key, io] : n.ioInfo) {
            CAPTURE(names[id], io.name);
            if(io.type == dai::NodeIoInfo::Type::SReceiver || io.type == dai::NodeIoInfo::Type::MReceiver) CHECK(fed.count({id, io.name}) == 1);
        }
    }
    for(const auto* side : {"left", "right"}) CHECK(nodes.at("sync").ioInfo.at({"inputs", side}).queueSize == 1);
    dai::GateProperties gate;
    REQUIRE(dai::utility::deserialize(nodes.at("gate").properties, gate));
    CHECK_FALSE(gate.initialConfig.open);
    if(host) {
        dai::internal::XLinkOutProperties out;
        REQUIRE(dai::utility::deserialize(nodes.at("XLinkOut").properties, out));
        const int pair = 2 * 1280 * 800;  // Bytes. The link takes what the gate lets through, and less than the 30 pairs in a second of the cameras
        CHECK((out.bytesPerSecondLimit >= gate.initialConfig.fps * pair && out.bytesPerSecondLimit < 30 * pair));
        const auto& in = nodes.at("XLinkOut").ioInfo.at({"", "in"});
        CHECK((in.queueSize == 1 && !in.blocking));
    }
    p.stop();
}

TEST_CASE("AutoCalibration starts from the calibration of the camera when two frames of the same supported size arrive") {
    Oak oak;
    using Sizes = std::vector<std::pair<int, int>>;
    for(const auto& [sizes, starts] : std::vector<std::pair<Sizes, bool>>{{{{1280, 800}, {1280, 800}}, true},
                                                                          {{{640, 400}, {640, 400}}, true},
                                                                          {{{640, 400}, {1280, 800}}, false},
                                                                          {{{640, 400}, {640, 800}}, false},
                                                                          {{{640, 400}, {1280, 400}}, false},
                                                                          {{{1280, 400}, {1280, 400}}, false},
                                                                          {{{640, 800}, {640, 800}}, false},
                                                                          {{{800, 1280}, {800, 1280}}, false},
                                                                          {{{640, 400}}, false}}) {
        CAPTURE(sizes);
        Access t(oak.device);
        t.node->initialConfig->maxIterations = 0;  // Only the result
        t.firstFrames(sizes);
        t.node->start();
        t.finish();
        const auto gate = t.gate->tryGet<dai::GateControl>();
        REQUIRE(gate);
        CHECK((gate->open && gate->numMessages == 1 && gate->fps == 7));
        const auto out = t.outputs->tryGet<dai::AutoCalibrationResult>();
        REQUIRE((out != nullptr) == starts);
        if(starts) CHECK((!out->passed && out->calibration.getEepromData().boardName == "camera"));
    }
}

TEST_CASE("a continuous AutoCalibration reads the calibration again for each update and sleeps between the updates") {
    Oak oak;
    std::atomic<int> reads{0};
    oak.camera.on("getCalibration",
                  FakeCamera::Answer([&](const nlohmann::json&) { return nlohmann::json::array({true, "", named(std::to_string(++reads)).getEepromData()}); }));
    Access t(oak.device);
    auto& config = *t.node->initialConfig;
    config.mode = dai::AutoCalibrationConfig::CONTINUOUS, config.maxIterations = 0, config.sleepingTime = 1;
    std::vector<std::chrono::steady_clock::time_point> times;
    std::vector<int> names;
    t.outputs->addCallback([&](const std::shared_ptr<dai::ADatatype>& m) {  // In the thread of the node: the first sleep takes 1 s, the second one nothing
        times.push_back(std::chrono::steady_clock::now());
        names.push_back(std::stoi(std::static_pointer_cast<dai::AutoCalibrationResult>(m)->calibration.getEepromData().boardName));
        if(names.size() == 2) config.sleepingTime = 0;
        if(names.size() == 3) t.node->stop();
    });
    t.firstFrames({{640, 400}, {640, 400}});
    t.node->start();
    t.finish();
    REQUIRE(names == std::vector<int>{names.at(0), names[0] + 1, names[0] + 2});
    CHECK(times[1] - times[0] >= 1s);
    for(size_t i = 0; i < names.size(); ++i) t.expect("reset");  // Each update frees its images
}

TEST_CASE("AutoCalibration asks for less data when the lenses are wide") {
    Oak oak;
    std::map<bool, std::set<double>> limits;
    for(const auto& [lenses, wide] : std::map<std::string, bool>{{"", false},
                                                                 {"FV01", true},
                                                                 {"R0-FV05-IR", true},
                                                                 {"FV01-R0", true},
                                                                 {"FV02-FV01", false},
                                                                 {"R0-XFV01", false},
                                                                 {"FV010", false},
                                                                 {"R0-", false}}) {
        CAPTURE(lenses);
        oak.setLenses(lenses);
        dai::Pipeline p(oak.device);
        limits[wide].insert(p.create<dai::node::AutoCalibration>()->initialConfig->dataConfidenceThreshold);
    }
    REQUIRE((limits[true].size() == 1 && limits[false].size() == 1));
    CHECK((0 < *limits[true].begin() && *limits[true].begin() < *limits[false].begin() && *limits[false].begin() < 1));
}
