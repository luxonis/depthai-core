#include <depthai/pipeline/datatype/StreamMessageParser.hpp>
#include <set>

#include "parser_law.hpp"

enum class Mode { ONE_FOR_EACH_FRAME, NEWEST_OF_QUEUE, INVALID_AT_START, OTHER_MESSAGES, LAYER_NAMES };

template <class Out>
static std::vector<uint8_t> bytesOf(const Out& out) {
    auto v = dai::utility::serialize(out);
    v.insert(v.end(), out.getData().begin(), out.getData().end());
    return v;
}
// True: the parser stopped the pipeline without a message
template <class Out, class Parser>
static bool stops(Host<Out, Parser>& host) {
    host.pipeline.start();
    bool timedOut = false;
    try {
        host.out->template get<Out>(std::chrono::seconds(5), timedOut);
        return false;
    } catch(const dai::MessageQueue::QueueException&) {
        return true;
    }
}
template <class Parser, class = void>
struct HasLayerName : std::false_type {};
template <class Parser>
struct HasLayerName<Parser, std::void_t<decltype(&Parser::setOutputLayerName)>> : std::true_type {};

template <class Out, class Parser>
static void checkFrames(Mode mode, const std::function<void(Parser&)>& setup, const std::vector<Tensor>& tensors) {
    INFO(Parser::NAME);
    if(mode == Mode::OTHER_MESSAGES) {
        Host<Out, Parser> host;
        setup(*host.parser);
        host.pipeline.start();
        const auto frame = nnData(tensors, 9);
        frame->transformation.reset();
        const auto send = [&](const std::shared_ptr<dai::Buffer>& first, const std::shared_ptr<dai::Buffer>& second) {
            host.in->send(first);
            if(host.second) host.second->send(second);
        };
        send(numbered(1), frame);
        if(host.second) send(frame, numbered(2));
        const auto target = nnData(tensors, 11);
        send(frame, target);
        const auto out = host.get();
        CHECK(out->getSequenceNum() == 9);
        CHECK(out->getTimestamp() == (host.second ? target : frame)->getTimestamp());
        if constexpr(std::is_same_v<Out, dai::ImgFrame>) {
            CHECK(out->transformation.getSize() == dai::ImgFrame().transformation.getSize());
        } else if constexpr(!std::is_same_v<Out, dai::TrackedFeatures>) {
            CHECK_FALSE(out->transformation.has_value());
        }
    }
    if constexpr(HasLayerName<Parser>::value) {
        if(mode != Mode::LAYER_NAMES) return;
        auto more = tensors;
        more.insert(more.begin(), {"other", {1}, {5}});
        Host<Out, Parser> automatic, named, unclear;
        for(auto* host : {&automatic, &named, &unclear}) setup(*host->parser);
        named.parser->setOutputLayerName(tensors[0].name);
        const auto a = automatic(nnData(tensors)), b = named(nnData(more));
        if constexpr(std::is_same_v<Out, dai::NNData>) {  // The parser gives the complete frame
            CHECK((bytesOf(*b) == bytesOf(*nnData(more))));
        } else {
            CHECK((bytesOf(*a) == bytesOf(*b)));
        }
        CHECK_THROWS(unclear(nnData(more)));
    }
}
template <class Config>
static std::shared_ptr<Config> received(const Config& config) {  // As a camera gets it from the host
    auto bytes = dai::StreamMessageParser::serializeMetadata(config);
    streamPacketDesc_t packet{};
    packet.data = bytes.data();
    packet.length = uint32_t(bytes.size());
    packet.fd = -1;
    return std::dynamic_pointer_cast<Config>(dai::StreamMessageParser::parseMessage(&packet));
}
// The output for a config must be the output of a new parser that starts with this config.
template <class Out, class Parser, class Config>
static void check(Mode mode,
                  const std::function<void(Parser&)>& setup,
                  const std::vector<Tensor>& tensors,
                  const std::vector<Config>& configs,
                  const std::optional<Config>& invalid) {
    checkFrames<Out, Parser>(mode, setup, tensors);
    if(mode >= Mode::OTHER_MESSAGES) return;
    INFO(Parser::NAME);
    CHECK_FALSE((invalid && invalid->validate()));
    if(mode == Mode::INVALID_AT_START) {
        if(!invalid) return;
        Host<Out, Parser> broken;
        setup(*broken.parser);
        *broken.parser->initialConfig = *invalid;
        CHECK(stops(broken));
        return;
    }
    const auto frame = nnData(tensors);
    std::vector<std::vector<uint8_t>> expected;
    const auto start = [&](Host<Out, Parser>& host) {
        setup(*host.parser);
        if constexpr(std::is_same_v<Parser, node::XFeatMonoParser>) host.parser->setTrigger(), host(frame);
    };
    for(const auto& c : configs) {
        Host<Out, Parser> fresh;
        *fresh.parser->initialConfig = c;
        start(fresh);
        expected.push_back(bytesOf(*fresh(frame)));
    }
    CHECK(std::set<std::vector<uint8_t>>(expected.begin(), expected.end()).size() == configs.size());  // Or the case proves nothing

    Host<Out, Parser> host;
    const auto send = [&](const Config& c) { host.parser->inputConfig.send(received(c)); };
    if(mode == Mode::ONE_FOR_EACH_FRAME) {
        Rand r(3);
        host.parser->inputConfig.setWaitForMessage(true);
        send(configs[0]);
        start(host);
        if constexpr(!std::is_same_v<Parser, node::XFeatMonoParser>) CHECK((bytesOf(*host(frame)) == expected[0]));
        const auto sendFrame = [&] {
            host.in->send(frame);
            if(host.second) host.second->send(frame);
        };
        const size_t n = configs.size(), kinds = n + (invalid ? 1 : 0);
        size_t active = 0;
        for(size_t i = 0; i < kinds + 6; ++i) {  // Each config and the invalid one, then a random order
            const size_t next = i < kinds ? i : r.integer(0, static_cast<int>(kinds) - 1);
            const bool frameFirst = r.integer(0, 1);
            if(frameFirst) sendFrame();
            send(next < n ? configs[next] : *invalid);
            if(next < n) active = next;
            CHECK((bytesOf(frameFirst ? *host.get() : *host(frame)) == expected[active]));
        }
        for(size_t i = 0; i < n; ++i) {  // While the parser waits for the first frame, two more configs are in the queue
            for(size_t k = 0; k < 3; ++k) send(configs[(i + k) % n]);
            for(size_t k = 0; k < 3; ++k) sendFrame();
            for(size_t k = 0; k < 3; ++k) CHECK((bytesOf(*host.get()) == expected[(i + k) % n]));
        }
        return;
    }
    send(configs.back());
    send(configs[0]);
    *host.parser->initialConfig = configs[1];
    start(host);
    for(int i = 0; i < 2; ++i) CHECK((bytesOf(*host(frame)) == expected[0]));
    if(invalid) send(*invalid);
    for(int i = 0; i < 3; ++i) CHECK((bytesOf(*host(frame)) == expected[0]));
    send(configs.back());
    host(frame);  // The node could already wait for this frame with the old config
    CHECK((bytesOf(*host(frame)) == expected.back()));
}
template <class Config>
static Config with(const std::function<void(Config&)>& change) {
    Config c;
    change(c);
    return c;
}
#define CONFIG(type, ...)                                                      \
    with<dai::beta::type##ParserConfig>([](dai::beta::type##ParserConfig& c) { \
        (void)c;                                                               \
        __VA_ARGS__;                                                           \
    })

static void checkAll(Mode mode) {
    using namespace dai::beta;
    Rand r(0);
    r.g.seed(5);  // Fixed tensors: with other ones, two configs can give the same output
    const auto noise = [&r](const std::string& name, const Dims& dims, double lo, double hi) {
        return Tensor{name, dims, randomFloats(r, count(dims), lo, hi)};
    };

    check<Map2D, node::MapOutputParser, MapOutputParserConfig>(
        mode, [](auto&) {}, {noise("t", {3, 4}, 2, 5)}, {CONFIG(MapOutput, c.minMaxScaling = true), CONFIG(MapOutput, )}, {});

    check<Classifications, node::ClassificationSequenceParser, ClassificationSequenceParserConfig>(
        mode,
        [](auto& p) { p.setClasses({"a", "b", "c"}), p.setSoftmax(false); },
        {noise("t", {24, 3}, 0, 9)},
        {CONFIG(ClassificationSequence, ),
         CONFIG(ClassificationSequence, c.removeDuplicates = true),
         CONFIG(ClassificationSequence, c.ignoredIndexes = {1}),
         CONFIG(ClassificationSequence, c.concatenateClasses = true)},
        CONFIG(ClassificationSequence, c.removeDuplicates = c.concatenateClasses = true; c.ignoredIndexes = {-1}));

    const auto heat = noise("t", {1, 12, 2, 2}, 0, 1);  // 12 maps with different peaks
    check<Keypoints, node::HRNetParser, HRNetParserConfig>(
        mode,
        [](auto&) {},
        {heat},
        {CONFIG(HRNet, c.scoreThreshold = .7f), CONFIG(HRNet, c.scoreThreshold = .9f), CONFIG(HRNet, c.scoreThreshold = 0)},
        CONFIG(HRNet, c.scoreThreshold = 1.1f));
    check<Keypoints, node::SuperAnimalParser, SuperAnimalParserConfig>(
        mode,
        [](auto& p) { p.setNumKeypoints(12); },
        {{"t", {1, 2, 2, 12}, heat.values}},
        {CONFIG(SuperAnimal, c.scoreThreshold = .7f), CONFIG(SuperAnimal, c.scoreThreshold = .95f), CONFIG(SuperAnimal, c.scoreThreshold = 0)},
        CONFIG(SuperAnimal, c.scoreThreshold = 1.1f));

    check<Lines, node::MLSDParser, MLSDParserConfig>(
        mode,
        [](auto& p) { p.setOutputLayerTPMap("tp"), p.setOutputLayerHeat("heat"), p.setInputSize(24, 20); },
        {noise("tp", {1, 5, 10, 12}, -6, 6), noise("heat", {1, 10, 12}, 0, 1)},
        {
            CONFIG(MLSD, c.topK = 100; c.distanceThreshold = 3), CONFIG(MLSD, c.topK = 5; c.distanceThreshold = 3),
                CONFIG(MLSD, c.topK = 100; c.distanceThreshold = 9), CONFIG(MLSD, c.scoreThreshold = .8f; c.distanceThreshold = 3)
        },
        CONFIG(MLSD, c.topK = 0; c.scoreThreshold = .8f));

    auto palms = noise("boxes", {1, 224, 18}, -9, 9);
    for(size_t i = 0; i < 224; ++i) palms.values[18 * i + 2] += 20, palms.values[18 * i + 3] += 20;
    check<dai::ImgDetections, node::MPPalmDetectionParser, MPPalmDetectionParserConfig>(
        mode,
        [](auto& p) { p.setScale(64); },
        {palms, noise("scores", {1, 224, 1}, -3, 3)},
        {CONFIG(MPPalmDetection, ),
         CONFIG(MPPalmDetection, c.confidenceThreshold = .9f),
         CONFIG(MPPalmDetection, c.iouThreshold = .1f),
         CONFIG(MPPalmDetection, c.maxDetections = 3)},
        CONFIG(MPPalmDetection, c.confidenceThreshold = .9f; c.maxDetections = 0));

    cv::Mat map(96, 96, CV_32F, cv::Scalar(0));
    map(cv::Rect(8, 8, 30, 20)) = .9f, map(cv::Rect(50, 8, 30, 24)) = .7f, map(cv::Rect(8, 50, 40, 24)) = .4f;
    check<dai::ImgDetections, node::PPTextDetectionParser, PPTextDetectionParserConfig>(
        mode,
        [](auto&) {},
        {{"t", {1, 1, 96, 96}, Floats(map.begin<float>(), map.end<float>())}},
        {
            CONFIG(PPTextDetection, ), CONFIG(PPTextDetection, c.confidenceThreshold = .3f), CONFIG(PPTextDetection, c.maskThreshold = .8f),
                CONFIG(PPTextDetection, c.confidenceThreshold = .3f; c.maxDetections = 1)
        },
        CONFIG(PPTextDetection, c.confidenceThreshold = .3f; c.maxDetections = 0));

    check<dai::ImgDetections, node::RFDETRParser, RFDETRParserConfig>(
        mode,
        [](auto& p) { p.setInputSize(16, 16), p.setOutputLayerNames({"boxes", "logits", "masks"}); },
        {noise("boxes", {1, 9, 4}, .2, .8), noise("logits", {1, 9, 1}, -2, 2), noise("masks", {1, 9, 8, 8}, -2, 2)},
        {CONFIG(RFDETR, ), CONFIG(RFDETR, c.confidenceThreshold = .1f), CONFIG(RFDETR, c.maskConfidence = .7f), CONFIG(RFDETR, c.maxDetections = 1)},
        CONFIG(RFDETR, c.confidenceThreshold = .1f; c.maxDetections = 0));

    check<dai::ImgDetections, node::SCRFDParser, SCRFDParserConfig>(
        mode,
        [](auto& p) { p.setInputSize(64, 64), p.setFeatStrideFPN({8}), p.setNumAnchors(1); },
        {noise("score_8", {1, 64, 1}, 0, 1), noise("bbox_8", {1, 64, 4}, .5, 2), noise("kps_8", {1, 64, 10}, 0, 1)},
        {CONFIG(SCRFD, ), CONFIG(SCRFD, c.confidenceThreshold = .8f), CONFIG(SCRFD, c.iouThreshold = .1f), CONFIG(SCRFD, c.maxDetections = 3)},
        CONFIG(SCRFD, c.confidenceThreshold = .8f; c.maxDetections = 0));

    check<dai::ImgDetections, node::YuNetParser, YuNetParserConfig>(
        mode,
        [](auto& p) { p.setInputSize(64, 64); },
        {noise("loc", {1, 235, 14}, -1, 1), noise("conf", {1, 235, 2}, 0, 1), noise("iou", {1, 235, 1}, .8, 1)},
        {CONFIG(YuNet, ), CONFIG(YuNet, c.confidenceThreshold = .5f), CONFIG(YuNet, c.iouThreshold = .7f), CONFIG(YuNet, c.maxDetections = 3)},
        CONFIG(YuNet, c.confidenceThreshold = .5f; c.iouThreshold = 1.5f));

    std::vector<Tensor> sam{noise("protos_output", {1, 4, 16, 16}, -4, 4)};
    for(const unsigned n : {8, 4, 2}) {
        sam.push_back(noise(std::to_string(8 / n) + "_yolo", {1, 6, n, n}, .3, 1));
        sam.push_back(noise(std::to_string(8 / n) + "_masks", {1, 4, n, n}, -1, 1));
    }
    using Prompt = FastSAMParserConfig::Prompt;
    check<dai::SegmentationMask, node::FastSAMParser, FastSAMParserConfig>(
        mode,
        [](auto& p) { p.setYoloOutputs({"1_yolo", "2_yolo", "4_yolo"}), p.setMaskOutputs({}); },
        sam,
        {
            CONFIG(FastSAM, ), CONFIG(FastSAM, c.confidenceThreshold = .9f), CONFIG(FastSAM, c.iouThreshold = .1f), CONFIG(FastSAM, c.maskConfidence = .8f),
                CONFIG(FastSAM, c.prompt = Prompt::POINT; c.points = std::pair(30, 30); c.pointLabel = 1),
                CONFIG(FastSAM, c.prompt = Prompt::BOUNDING_BOX; c.boundingBox = {8, 8, 40, 40})
        },
        CONFIG(FastSAM, c.confidenceThreshold = .9f; c.prompt = Prompt::POINT));

    const auto xfeat = [](auto& p) {
        p.setOutputLayerFeats("f"), p.setOutputLayerKeypoints("k"), p.setOutputLayerHeatmaps("h"), p.setInputSize(48, 32), p.setOriginalSize(96, 96);
    };
    const std::vector<Tensor> points{noise("f", {1, 8, 4, 6}, -1, 1), noise("k", {1, 65, 4, 6}, -9, 9), noise("h", {1, 1, 4, 6}, .2, 1)};
    check<dai::TrackedFeatures, node::XFeatMonoParser, XFeatMonoParserConfig>(
        mode,
        xfeat,
        points,
        {CONFIG(XFeatMono, ), CONFIG(XFeatMono, c.maxKeypoints = 2), CONFIG(XFeatMono, c.maxKeypoints = 5)},
        CONFIG(XFeatMono, c.maxKeypoints = 0));
    check<dai::TrackedFeatures, node::XFeatStereoParser, XFeatStereoParserConfig>(
        mode,
        xfeat,
        points,
        {CONFIG(XFeatStereo, ), CONFIG(XFeatStereo, c.maxKeypoints = 2), CONFIG(XFeatStereo, c.maxKeypoints = 5)},
        CONFIG(XFeatStereo, c.maxKeypoints = 0));

    checkFrames<Classifications, node::ClassificationParser>(
        mode, [](auto& p) { p.setClasses({"a", "b", "c", "d", "e"}), p.setSoftmax(false); }, {noise("t", {1, 5}, 0, 9)});
    checkFrames<dai::NNData, node::EmbeddingsParser>(mode, [](auto&) {}, {noise("t", {1, 5}, 0, 9)});
    checkFrames<Predictions, node::RegressionParser>(mode, [](auto&) {}, {noise("t", {1, 5}, 0, 9)});
    checkFrames<dai::ImgFrame, node::ImageOutputParser>(mode, [](auto&) {}, {noise("t", {3, 4, 5}, 0, 9)});
    checkFrames<Keypoints, node::KeypointParser>(mode, [](auto& p) { p.setNumKeypoints(5); }, {noise("t", {1, 10}, 0, 1)});
    checkFrames<Clusters, node::LaneDetectionParser>(
        mode,
        [](auto& p) { p.setRowAnchors({5, 9, 13}), p.setGridingNum(6), p.setClsNumPerLane(3), p.setInputSize(64, 32); },
        {noise("t", {1, 7, 3, 2}, 0, 9)});
}
TEST_CASE("a parser that waits for its config uses exactly one config for each frame and ignores an invalid config") {
    checkAll(Mode::ONE_FOR_EACH_FRAME);
}
TEST_CASE("a parser that does not wait uses the newest config of the queue for all next frames and ignores an invalid config") {
    checkAll(Mode::NEWEST_OF_QUEUE);
}
TEST_CASE("a parser with an invalid initial config stops the pipeline before the first frame") {
    checkAll(Mode::INVALID_AT_START);
}
TEST_CASE("a parser skips a message that is not NN data, and a frame without a transformation gives a message without one") {
    checkAll(Mode::OTHER_MESSAGES);
}
TEST_CASE("a parser without a layer name takes the only layer of the frame, and stops when there are two") {
    checkAll(Mode::LAYER_NAMES);
}

template <class Out, class Parser>
static void checkStops(const std::function<void(Parser&)>& setup) {
    Host<Out, Parser> host;
    setup(*host.parser);
    CHECK(stops(host));
}
template <class Out, class Parser>
static void checkMissing(const std::vector<std::function<void(Parser&)>>& setters, const std::vector<Tensor>& frame) {
    INFO(Parser::NAME);
    const auto setAllBut = [&](size_t missing) {
        return [&setters, missing](Parser& p) {
            for(size_t i = 0; i < setters.size(); ++i)
                if(i != missing) setters[i](p);
        };
    };
    for(size_t missing = 0; missing < setters.size(); ++missing) {
        CAPTURE(missing);
        checkStops<Out, Parser>(setAllBut(missing));
    }
    Host<Out, Parser> complete;
    setAllBut(setters.size())(*complete.parser);
    complete(nnData(frame));
}
static Tensor zeros(const std::string& name, const Dims& dims) {
    return {name, dims, Floats(count(dims))};
}
TEST_CASE("a parser whose necessary setting is missing stops the pipeline before the first frame, and a complete parser works") {
    checkMissing<dai::beta::Keypoints, node::KeypointParser>({[](auto& p) { p.setNumKeypoints(5); }}, {zeros("t", {1, 10})});
    checkMissing<dai::beta::Lines, node::MLSDParser>(
        {[](auto& p) { p.setOutputLayerTPMap("a"); }, [](auto& p) { p.setOutputLayerHeat("b"), p.setInputSize(24, 20); }},
        {zeros("a", {1, 5, 10, 12}), zeros("b", {1, 10, 12})});
    checkMissing<dai::beta::Clusters, node::LaneDetectionParser>({[](auto& p) { p.setRowAnchors({5, 9, 13}); },
                                                                  [](auto& p) { p.setGridingNum(6); },
                                                                  [](auto& p) { p.setClsNumPerLane(3); },
                                                                  [](auto& p) { p.setInputSize(64, 32); }},
                                                                 {zeros("t", {1, 7, 3, 2})});
    checkStops<dai::beta::Clusters, node::LaneDetectionParser>(
        [](auto& p) { p.setGridingNum(6), p.setInputSize(64, 32), p.properties.clsNumPerLane = 0; });  // No count that could find the missing anchors
    const auto xfeat = [](auto kind) {
        using Parser = typename decltype(kind)::element_type;
        checkMissing<dai::TrackedFeatures, Parser>(
            {[](auto& p) { p.setOriginalSize(96, 96), p.setInputSize(48, 32); }},
            {{"feats", {1, 8, 4, 6}, Floats(8 * 4 * 6, 1)}, zeros("keypoints", {1, 65, 4, 6}), zeros("heatmaps", {1, 1, 4, 6})});
        for(const auto clear : {&Parser::setOutputLayerFeats, &Parser::setOutputLayerKeypoints, &Parser::setOutputLayerHeatmaps})
            checkStops<dai::TrackedFeatures, Parser>([&](auto& p) { p.setOriginalSize(96, 96), std::invoke(clear, p, ""); });
    };
    xfeat(std::shared_ptr<node::XFeatMonoParser>());
    xfeat(std::shared_ptr<node::XFeatStereoParser>());
}

template <class Out, class Parser>
static void checkRefused(const std::function<void(Parser&)>& setup, const std::vector<std::vector<Tensor>>& frames) {
    INFO(Parser::NAME);
    for(size_t i = 0; i < frames.size(); ++i) {
        CAPTURE(i);
        Host<Out, Parser> host;
        setup(*host.parser);
        CHECK_THROWS_AS(host(nnData(frames[i])), dai::MessageQueue::QueueException);
    }
}
TEST_CASE("a parser stops the pipeline when the tensors of a frame do not fit to the model") {
    using Detections = dai::ImgDetections;
    const auto cut = nnData({zeros("t", {5})});
    const auto payload = cut->getData();
    cut->setData(std::vector<uint8_t>(payload.begin(), payload.begin() + cut->tensors[0].getTensorSize() - 1));
    Host<dai::beta::Predictions, node::RegressionParser> regression;
    CHECK_THROWS_AS(regression(cut), dai::MessageQueue::QueueException);
    checkRefused<dai::beta::Classifications, node::ClassificationSequenceParser>(
        [](auto& p) { p.setClasses({"a", "b", "c"}), p.properties.nClasses = 0, p.setSoftmax(false); }, {{zeros("t", {2, 3})}});
    checkRefused<dai::beta::Classifications, node::ClassificationParser>([](auto& p) { p.setClasses({"a", "b"}), p.setSoftmax(false); }, {{zeros("t", {3})}});
    checkRefused<dai::beta::Predictions, node::RegressionParser>([](auto&) {}, {{zeros("t", {2, 3})}});
    checkRefused<dai::beta::Map2D, node::MapOutputParser>([](auto& p) { p.setMinMaxScaling(true); }, {{zeros("t", {2, 3, 1, 1})}, {zeros("t", {0, 4})}});
    checkRefused<dai::ImgFrame, node::ImageOutputParser>([](auto&) {}, {{zeros("t", {4, 5, 6})}, {zeros("t", {3, 0, 4})}, {zeros("t", {5, 5})}});
    checkRefused<Detections, node::MPPalmDetectionParser>([](auto& p) { p.setScale(64); }, {{}, {zeros("b", {1, 224, 17}), zeros("s", {1, 224, 1})}});
    Host<Detections, node::MPPalmDetectionParser> palms;
    palms.parser->setScale(64);
    palms(nnData({zeros("b", {1, 224, 18}), zeros("s", {1, 224, 1})}));
    CHECK_THROWS_AS(palms(nnData({})), dai::MessageQueue::QueueException);
    checkRefused<Detections, node::RFDETRParser>(
        [](auto&) {}, {{zeros("b", {1, 9, 4})}, {zeros("b", {1, 9, 4}), zeros("l", {1, 9, 1}), zeros("m", {1, 9, 8, 8}), zeros("x", {1})}});
    const auto scores = zeros("score_8", {64}), boxes = zeros("bbox_8", {64, 4}), points = zeros("kps_8", {64, 10});
    const auto scrfd = [](auto& p) { p.setInputSize(64, 64), p.setFeatStrideFPN({8}), p.setNumAnchors(1); };
    checkRefused<Detections, node::SCRFDParser>(scrfd, {{scores, boxes}, {scores, zeros("bbox_8", {64, 5}), points}, {scores, boxes, zeros("kps_8", {64, 9})}});
    checkRefused<Detections, node::SCRFDParser>([&](auto& p) { scrfd(p), p.setOutputLayerNames({"score_8", "bbox_8"}); }, {{scores, boxes, points}});
    const auto loc = zeros("loc", {235, 14}), conf = zeros("conf", {235, 2}), iou = zeros("iou", {235, 1});
    checkRefused<Detections, node::YuNetParser>([](auto& p) { p.setInputSize(64, 64), p.properties.inputSize.reset(); }, {{loc, conf, iou}});
    checkRefused<Detections, node::YuNetParser>([](auto& p) { p.properties.inputSize = {0, 0}; },
                                                {{zeros("loc", {0, 14}), zeros("conf", {0, 2}), zeros("iou", {0, 1})}});
    checkRefused<Detections, node::YuNetParser>(
        [](auto& p) { p.setInputSize(64, 64); },
        {{conf, iou}, {loc, zeros("loc2", {235, 14}), conf, iou}, {zeros("loc", {235, 13}), conf, iou}, {loc, zeros("conf", {235, 3}), iou}});
    checkRefused<Detections, node::YuNetParser>([](auto& p) { p.setInputSize(64, 64), p.setOutputLayerLoc("x"); }, {{loc, conf, iou}});
}

template <class Parser>
static void checkNewSettings(const std::function<void(Parser&)>& setup,
                             const std::vector<std::pair<std::function<void(Parser&)>, std::vector<Tensor>>>& steps) {
    INFO(Parser::NAME);
    Host<dai::ImgDetections, Parser> host;
    setup(*host.parser);
    for(size_t last = 0; last < steps.size(); ++last) {
        Host<dai::ImgDetections, Parser> fresh;
        setup(*fresh.parser);
        for(size_t i = 0; i <= last; ++i) steps[i].first(*fresh.parser);
        steps[last].first(*host.parser);
        const auto expected = fresh(nnData(steps[last].second));
        CHECK(expected->detections.size() > 1);
        CHECK((bytesOf(*host(nnData(steps[last].second))) == bytesOf(*expected)));
    }
}
TEST_CASE("a detector uses a new input size, scale or anchor setting for the next frame") {
    Rand r(0);
    r.g.seed(7);  // Fixed tensors: with other ones, a detector can find less than two objects
    const auto noise = [&r](const std::string& name, const Dims& dims, double lo, double hi) {
        return Tensor{name, dims, randomFloats(r, count(dims), lo, hi)};
    };
    const auto faces = [&](const std::string& stride, unsigned n) {
        return std::vector<Tensor>{noise("score_" + stride, {n}, 0, 1), noise("bbox_" + stride, {n, 4}, .5, 2), noise("kps_" + stride, {n, 10}, 0, 1)};
    };
    checkNewSettings<node::SCRFDParser>([](auto& p) { p.setOutputLayerNames({"score_8", "bbox_8", "kps_8", "score_16", "bbox_16", "kps_16"}); },
                                        {{[](auto& p) { p.setInputSize(64, 64), p.setFeatStrideFPN({8}), p.setNumAnchors(1); }, faces("8", 64)},
                                         {[](auto& p) { p.setNumAnchors(2); }, faces("8", 128)},
                                         {[](auto& p) { p.setInputSize(64, 32); }, faces("8", 64)},
                                         {[](auto& p) { p.setFeatStrideFPN({16}); }, faces("16", 16)}});
    const auto yunet = [&](unsigned n) { return std::vector<Tensor>{noise("loc", {n, 14}, -1, 1), noise("conf", {n, 2}, 0, 1), noise("iou", {n, 1}, .8, 1)}; };
    checkNewSettings<node::YuNetParser>([](auto& p) { p.setConfidenceThreshold(.5f); },
                                        {{[](auto& p) { p.setInputSize(64, 64); }, yunet(235)}, {[](auto& p) { p.setInputSize(64, 32); }, yunet(116)}});
    const auto palms = [&](unsigned n) {
        auto boxes = noise("boxes", {n, 18}, -9, 9);
        for(size_t i = 0; i < n; ++i) boxes.values[18 * i + 2] += 20, boxes.values[18 * i + 3] += 20;
        return std::vector<Tensor>{boxes, noise("scores", {n, 1}, -3, 3)};
    };
    checkNewSettings<node::MPPalmDetectionParser>([](auto&) {},
                                                  {{[](auto& p) { p.setScale(64); }, palms(224)}, {[](auto& p) { p.setScale(128); }, palms(896)}});
}
