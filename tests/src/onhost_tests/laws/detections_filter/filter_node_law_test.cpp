#include "filter_model.hpp"

namespace {

using Detections = std::shared_ptr<dai::ImgDetections>;
using Catch::Matchers::ContainsSubstring;
using Setting = std::pair<std::string, std::function<void(Config&)>>;

View view(int crop = 0) {
    Mat4 identity{{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    View v(64, 32, {{{32, 0, 32}, {0, 32, 16}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, dai::Extrinsics(identity, dai::CameraBoardSocket::CAM_A));
    return crop ? v.addCrop(crop, 0, 32, 16) : v;
}
Detections message(int label, int count = 2, const View& v = view()) {
    auto m = std::make_shared<dai::ImgDetections>();
    m->setTransformation(v);
    for(int i = 0; i < count; ++i) {
        dai::ImgDetection d;
        d.label = label;
        d.confidence = 1 - i / 8.f;
        d.setBoundingBox({dai::Point2f(4 + 5.f * i, 8, false), dai::Size2f(4, 4, false), 0});
        d.setBoundingBox(d.boundingBox->normalize(v.getSize().first, v.getSize().second));
        m->detections.push_back(d);
    }
    return m;
}
std::vector<std::uint8_t> bytes(const Detections& m) {
    return dai::utility::serialize(*m);
}
Detections receive(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto m = queue->get<dai::ImgDetections>(std::chrono::seconds(20), timedOut);
    REQUIRE(m != nullptr);
    return m;
}

std::vector<Setting> invalidSettings() {
    std::vector<Setting> rows;
    using Set = Config& (Config::*)(float, float);
    for(const Set set : {&Config::setConfidenceRange, &Config::setSizeRange, &Config::setWidthRange, &Config::setHeightRange})
        for(const auto& range : std::vector<std::pair<float, float>>{{.5f, .5f}, {.5f, .25f}, {NAN, .5f}, {.5f, NAN}})
            rows.emplace_back("range " + std::to_string(range.first) + " " + std::to_string(range.second),
                              [set, range](Config& c) { (c.*set)(range.first, range.second); });
    for(const float iou : {-1e-6f, NAN, INFINITY, -INFINITY})
        rows.emplace_back("IoU " + std::to_string(iou), [iou](Config& c) { c.overlapIouThreshold = iou; });
    rows.emplace_back("normalized ROI", [](Config& c) { c.regionOfInterest = dai::Rect(0, 0, 1, 1); });
    rows.emplace_back("large normalized ROI", [](Config& c) { c.regionOfInterest = dai::Rect(0, 0, 9, 9, true); });
    return rows;
}

}  // namespace

TEST_CASE("output n joins message n of each linked key in the text order of the keys and has the stamps of the newest one") {
    const bool sync = GENERATE(false, true);
    const auto linked = GENERATE(values<std::vector<std::string>>({{"cam"}, {"cam10", "cam2"}, {"cam2", "B", "cam10", "a", "b"}}));
    auto keys = linked;
    std::sort(keys.begin(), keys.end());
    CAPTURE(sync, keys);
    Rand r(static_cast<unsigned>(keys.size()));
    HostPipeline p;
    auto node = p.create<dai::node::ImgDetectionsFilter>();
    node->initialConfig->overlapMode = Mode::OFF;
    node->initialConfig->reference = view();
    node->inputs["not linked"];
    auto synchronizer = sync ? p.create<dai::node::Sync>() : nullptr;
    auto demux = sync ? p.create<dai::node::MessageDemux>() : nullptr;
    if(sync) {
        synchronizer->setRunOnHost(true);
        demux->setRunOnHost(true);
        synchronizer->out.link(demux->input);
    }
    std::map<std::string, std::shared_ptr<dai::InputQueue>> queues;
    for(const auto& k : linked) {
        auto& input = sync ? synchronizer->inputs[k] : node->inputs[k];
        input.setMaxSize(32);
        queues[k] = input.createInputQueue(32);
        if(sync) demux->outputs[k].setPossibleDatatypes({{dai::DatatypeEnum::ImgDetections, false}});
        if(sync) demux->outputs[k].link(node->inputs[k]);
    }
    auto out = node->out.createOutputQueue(32, true);
    REQUIRE(node->runOnHost());
    p.start();

    const int rounds = 20;
    std::vector<std::vector<Detections>> sent(keys.size());
    while(true) {
        std::vector<std::size_t> open;
        for(std::size_t k = 0; k < keys.size(); ++k)
            if(static_cast<int>(sent[k].size()) < rounds) open.push_back(k);
        if(open.empty()) break;
        const auto k = open[r.integer(0, static_cast<int>(open.size()) - 1)];
        const int n = static_cast<int>(sent[k].size());
        auto m = message(static_cast<int>(100 * k) + n, r.integer(0, 2));
        m->setSequenceNum(static_cast<int>(1000 * k) + n);
        m->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(sync ? n : r.integer(0, 2))));
        m->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::seconds(r.integer(0, 1000))));
        m->setTimestampSystem(std::chrono::system_clock::time_point(std::chrono::seconds(r.integer(0, 1000))));
        sent[k].push_back(m);
        queues[keys[k]]->send(m);
    }
    for(int n = 0; n < rounds; ++n) {
        const auto got = receive(out);
        std::vector<unsigned> labels, expected;
        for(const auto& d : got->detections) labels.push_back(d.label);
        Detections newest = sent[0][n];
        for(const auto& messages : sent) {
            for(const auto& d : messages[n]->detections) expected.push_back(d.label);
            if(messages[n]->getTimestamp() > newest->getTimestamp()) newest = messages[n];
        }
        CAPTURE(n);
        REQUIRE(labels == expected);
        REQUIRE(got->getSequenceNum() == newest->getSequenceNum());
        REQUIRE(got->getTimestamp() == newest->getTimestamp());
        REQUIRE(got->getTimestampDevice() == newest->getTimestampDevice());
        REQUIRE(got->getTimestampSystem() == newest->getTimestampSystem());
    }
}

TEST_CASE("a filter starts only with a linked key, a reference for several keys and valid settings") {
    const auto starts = [](const std::vector<std::string>& keys, const std::function<void(dai::node::ImgDetectionsFilter&)>& change) {
        HostPipeline p;
        auto node = p.create<dai::node::ImgDetectionsFilter>();
        for(const auto& k : keys) node->inputs[k].createInputQueue();
        auto& notLinked = node->inputs["not linked"];
        change(*node);
        try {
            p.start();
        } catch(const std::exception& e) {
            REQUIRE_THAT(e.what(), ContainsSubstring("ImgDetectionsFilter"));
            return false;
        }
        REQUIRE_THROWS(notLinked.createInputQueue());
        return true;
    };
    const auto nothing = [](auto&) {};
    CHECK_FALSE(starts({}, nothing));
    CHECK(starts({"a"}, nothing));
    CHECK_FALSE(starts({"a", "b"}, nothing));
    CHECK(starts({"a", "b"}, [](auto& node) { node.initialConfig->reference = view(); }));
    CHECK(starts({"a", "b"}, [](auto& node) { node.inputReference.createInputQueue(); }));
    CHECK(starts({"a"}, [](auto& node) { node.inputSourceMasks["a"].createInputQueue(); }));
    CHECK_FALSE(starts({"a"}, [](auto& node) { node.inputSourceMasks["b"].createInputQueue(); }));
    CHECK_FALSE(starts({"a"}, [](auto& node) { node.inputSourceMasks["a"].createInputQueue(), node.setRunOnHost(false); }));
    CHECK_FALSE(starts({"a", "b"}, [](auto& node) { node.initialConfig->reference = view(), node.setRunOnHost(false); }));
    for(const auto& setting : invalidSettings()) {
        CAPTURE(setting.first);
        Config c;
        setting.second(c);
        CHECK_FALSE(c.validate());
        CHECK_FALSE(starts({"a"}, [&setting](auto& node) { setting.second(*node.initialConfig); }));
    }
    for(const float high : {.5f, 1.f, 100.f}) {
        Config c;
        const float low = std::nextafter(high, 0.f);
        c.setConfidenceRange(low, high).setSizeRange(low, high).setWidthRange(low, high).setHeightRange(low, high);
        c.regionOfInterest = dai::Rect(0, 0, 2, 2);
        c.overlapIouThreshold = high - .5f;
        CHECK(c.validate());
    }
}

TEST_CASE(
    "each round uses the last queued config when it is valid, else the config of the rounds before, and the newest valid reference, and a reference frame wins "
    "over the config") {
    const bool frames = GENERATE(false, true);
    HostPipeline p;
    auto node = p.create<dai::node::ImgDetectionsFilter>();
    node->setLogLevel(dai::LogLevel::ERR);
    node->inputs["a"].createInputQueue();
    if(frames) node->inputReference.createInputQueue();
    auto out = node->out.createOutputQueue();
    p.start();

    Rand r(frames);
    const auto invalid = invalidSettings();
    Config config;
    std::optional<View> reference;
    bool frameSeen = false;
    if(!frames) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->transformation = View();
        node->inputReference.send(frame);
    }
    int refused = 0, ignored = 0;
    for(int round = 0; round < 150; ++round) {
        CAPTURE(frames, round);
        for(int i = r.integer(0, 3); i > 0; --i) {
            auto next = std::make_shared<Config>();
            next->maxDetections = r.integer(0, 4);
            next->minConfidence = r.integer(0, 1) * .75f;
            next->sortByConfidence = r.integer(0, 1);
            next->suppressWithinInputs = r.integer(0, 1);
            if(r.integer(0, 1)) next->maxWidth = static_cast<float>(r.integer(1, 5));
            if(r.integer(0, 2) == 0) next->reference = view(r.integer(0, 9));
            const bool bad = i == 1 && r.integer(0, 2) == 0;
            if(bad) invalid[r.integer(0, static_cast<int>(invalid.size()) - 1)].second(*next);
            node->inputConfig.send(next);
            if(i > 1) continue;
            refused += bad;
            if(bad) continue;
            config = *next;
            ignored += config.reference && frameSeen;
            if(config.reference && !frameSeen) reference = config.reference;
        }
        if((frames && round == 0) || (round > (frames ? 0 : 75) && r.integer(0, 2) == 0)) {
            for(int i = r.integer(1, 2); i > 0; --i) {
                auto frame = std::make_shared<dai::ImgFrame>();
                const bool bad = round > 0 && r.integer(0, 2) == 0;
                frame->transformation = bad ? View() : view(r.integer(0, 9));
                node->inputReference.send(frame);
                if(i > 1 || bad) continue;
                reference = frame->transformation;
                frameSeen = true;
            }
        }
        const auto m = message(round, r.integer(0, 5), view(r.integer(0, 3)));
        node->inputs["a"].send(m);
        REQUIRE(bytes(receive(out)) == bytes(filtered({m}, config, reference)));
    }
    UNSCOPED_INFO(refused << " " << ignored);
    REQUIRE((refused > 10 && ignored > 2));
}

TEST_CASE("the filter stops exactly at the rounds that do not have the geometry that a setting needs, and names the missing part") {
    struct Input {
        Round round;
        Config config;
        std::optional<View> reference;
        Masks visible;
    };
    const auto error = [](const Input& i) { return errorOf(i.round, i.config, i.reference, i.visible); };
    const auto mask = [] {
        auto m = std::make_shared<dai::ImgFrame>();
        m->setType(dai::ImgFrame::Type::GRAY8).setWidth(64).setHeight(32).setStride(70).setData(std::vector<std::uint8_t>(5 + 70 * 32, 255));
        m->fb.p1Offset = 5;
        m->setTransformation(view());
        return m;
    };
    using Change = std::function<void(Input&, Detections&)>;
    const std::vector<Change> needs = {[](Input& i, auto&) { i.reference = view(); },
                                       [](Input& i, auto&) { i.config.minArea = 1; },
                                       [](Input& i, auto&) { i.config.maxArea = 99; },
                                       [](Input& i, auto&) { i.config.minWidth = 1; },
                                       [](Input& i, auto&) { i.config.maxWidth = 9; },
                                       [](Input& i, auto&) { i.config.minHeight = 1; },
                                       [](Input& i, auto&) { i.config.maxHeight = 9; },
                                       [](Input& i, auto&) { i.config.regionOfInterest = dai::Rect(0, 0, 60, 30); },
                                       [](Input& i, auto&) { i.config.suppressWithinInputs = true; }};
    struct Row {
        std::string word;
        Change change;
        int detections = 2;
    };
    const std::vector<Row> defects = {{"ImgTransformation", [](Input&, auto& m) { m->transformation.reset(); }},
                                      {"ImgTransformation", [](Input&, auto& m) { m->transformation = View(); }, 0},
                                      {"bounding box", [](Input&, auto& m) { m->detections[0] = dai::ImgDetection(), m->detections[0].confidence = .5f; }}};
    const std::vector<std::pair<int, int>> places = {{1, 0}, {2, 1}, {3, 1}};
    for(const auto& place : places) {
        const int keys = place.first, at = place.second;
        for(const auto& defect : defects) {
            Input valid, plain;
            for(auto* i : {&valid, &plain})
                for(int k = 0; k < keys; ++k) i->round.push_back(message(k, k == at ? defect.detections : 1));
            defect.change(plain, plain.round[at]);
            if(keys > 1) valid.reference = plain.reference = view();
            if(keys == 1) CHECK(error(plain).empty());
            for(std::size_t need = keys > 1 ? 1 : 0; need < needs.size(); ++need) {
                CAPTURE(keys, at, need, defect.word);
                Input good = valid, bad = plain;
                for(auto* i : {&good, &bad}) needs[need](*i, i->round[0]);
                if(keys == 1 || need == 1) CHECK(error(good).empty());
                CHECK_THAT(error(bad), ContainsSubstring(defect.word));
                if(defect.word != "bounding box") continue;
                bad.config.minConfidence = .75f;
                CHECK(error(bad).empty());
            }
        }
    }
    const auto device = [](const char* id) {
        auto v = view();
        auto e = v.getExtrinsics();
        e.toDeviceId = id;
        return v.setExtrinsics(e);
    };
    const Change shorter = [](Input& i, auto&) {
        auto data = i.visible[0]->getData();
        i.visible[0]->setData(std::vector<std::uint8_t>(data.begin(), data.end() - 1));
    };
    const std::vector<Row> rows = {
        {"coordinate systems", [&](Input& i, auto& m) { i.reference = device("a"), m->transformation = device("b"), i.visible.clear(); }, 0},
        {"", [&](Input& i, auto& m) { i.reference = device("a"), m->transformation = device("a").addCrop(1, 1, 9, 9), i.visible.clear(); }},
        {"panorama input", [](Input&, auto& m) { m->transformation->setDistortionModel(dai::CameraModel::Equirectangular); }, 0},
        {"panorama input", [](Input&, auto& m) { m->transformation->setDistortionModel(dai::CameraModel::Cylindrical); }, 0},
        {"distortion model", [](Input&, auto& m) { m->transformation->setDistortionModel(dai::CameraModel::RadialDivision).setDistortionCoefficients({.2f}); }},
        {"source mask", shorter},
        {"source mask", [](Input& i, auto&) { ++i.visible[0]->fb.p1Offset; }},
        {"source mask", [](Input& i, auto&) { i.visible[0]->fb.p1Offset = 10000; }},
        {"source mask", [](Input& i, auto&) { i.visible[0]->setStride(63); }},
        {"source mask", [](Input& i, auto&) { i.visible[0]->setStride(71); }},
        {"source mask", [](Input& i, auto&) { i.visible[0]->setWidth(63); }},
        {"source mask", [](Input& i, auto&) { i.visible[0]->setHeight(31); }},
        {"source mask", [](Input& i, auto&) { i.visible[0]->setType(dai::ImgFrame::Type::RAW8); }},
    };
    for(std::size_t row = 0; row < rows.size(); ++row) {
        CAPTURE(row, rows[row].word);
        Input i{{message(1, rows[row].detections)}, {}, view(), {mask()}};
        if(row == 0) CHECK(error(i).empty());
        rows[row].change(i, i.round[0]);
        if(rows[row].word.empty())
            CHECK(error(i).empty());
        else
            CHECK_THAT(error(i), ContainsSubstring(rows[row].word));
    }
}
