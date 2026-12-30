#include <set>

#include "parser_archive.hpp"

// layers: the setters for the names of the outputs. values: the setters for the metadata. size: the setter for the size of the model input
template <class Node>
static void check(const std::vector<std::string>& outputs,
                  const Json& metadata,
                  const std::function<void(Node&)>& layers,
                  const std::function<void(Node&)>& values = {},
                  const std::function<void(Node&)>& size = {}) {
    static_assert(std::is_base_of_v<dai::beta::BetaNode, Node>, "It moves the parser to the host of an RVC2 camera");
    INFO(Node::NAME);
    dai::Pipeline p(false);
    const auto wire = [&p](const Node& n) { return p.getPipelineSchema().nodes.at(n.id).properties; };
    const auto bySetters = p.create<Node>(), named = p.create<Node>();
    layers(*bySetters), layers(*named);
    if(values) values(*bySetters);
    if(size) size(*bySetters);
    typename Node::Properties received;  // As a camera reads them
    dai::utility::deserialize(wire(*bySetters), received);
    CHECK((dai::utility::serialize(received) == wire(*bySetters)));
    const Json other{{"parser", "OtherParser"}, {"outputs", {"o"}}, {"metadata", {{"conf_threshold", .99}}}};
    Json head{{"parser", Node::NAME}, {"outputs", outputs}, {"metadata", metadata}};
    head["metadata"]["unknown_key"] = "x";  // Many archives of the zoo have keys that the parser does not read
    for(const bool nhwc : {false, true}) {
        const auto node = p.create<Node>();
        node->setNNArchive(archiveOf(Json::array({other, head, other}), nhwc));
        CHECK((wire(*node) == wire(*bySetters)));
    }
    const auto refuses = [&](const Json& heads, const Shapes& inputs, const std::string& reason) {
        CAPTURE(reason);
        CHECK_THROWS_WITH(p.create<Node>()->setNNArchive(archiveOf(heads, inputs)), Catch::Matchers::ContainsSubstring(reason));
    };
    const Shapes image{{"NCHW", {1, 3, 96, 160}}};
    if(!size) {  // The gaze network of the zoo has three inputs
        const auto node = p.create<Node>();
        node->setNNArchive(archiveOf(Json::array({head}), {image[0], image[0], {"NC", {1, 3}}}));
        CHECK((wire(*node) == wire(*bySetters)));
    }
    refuses(nullptr, image, "Heads array is not defined");
    refuses(Json::array({other}), image, "does not contain");
    refuses(Json::array({head, head}), image, "contains 2");
    if(size) {
        const auto one = Json::array({head});
        if(!std::is_same_v<Node, node::RFDETRParser>) refuses(one, {image[0], image[0]}, "Only one input");
        refuses(one, {{"NCWH", {1, 3, 160, 96}}}, "layout");
        refuses(one, {{"NCHW", {3, 96, 160}}}, "4D");
        for(const int64_t bad : {static_cast<int64_t>(0), static_cast<int64_t>(-5), (static_cast<int64_t>(1) << 32) + 5}) {
            refuses(one, {{"NCHW", {1, 3, 96, bad}}}, "Invalid input size");
            refuses(one, {{"NHWC", {1, bad, 160, 3}}}, "Invalid input size");
        }
    }
    const auto refusesHead = [&](const std::vector<std::string>& names, const Json& values, bool noNames = false) {
        auto bad = headOf(Node::NAME, names, values);
        if(noNames) bad.outputs.reset();
        CAPTURE(names, values.dump(), noNames);
        CHECK_THROWS_AS(p.create<Node>()->setNNArchiveHead(bad), std::runtime_error);
    };
    if(outputs.size() <= 3
       && !std::is_same_v<Node, node::PPTextDetectionParser> && !std::is_same_v<Node, node::FastSAMParser> && !std::is_same_v<Node, node::SCRFDParser>) {
        auto more = outputs;
        more.insert(more.end(), {"more", "more2"});
        refusesHead(more, metadata);
        if(!std::is_same_v<Node, node::RFDETRParser> && !std::is_same_v<Node, node::YuNetParser>)
            refusesHead(outputs, metadata, true), refusesHead({}, metadata);
    }
    if(std::is_same_v<Node, node::SCRFDParser>)
        for(const auto& names : {std::vector<std::string>{"score_8", "bbox_8"}, {"score_8", "kps_8"}, {"bbox_8", "kps_8"}}) refusesHead(names, metadata);
    const std::set<std::string> common{"classes", "n_classes", "is_softmax", "conf_threshold", "iou_threshold", "max_det", "n_keypoints"};
    for(const auto& [key, good] : metadata.items())  // The archive reader reads the common keys, the parser reads the others
        for(const Json& wrong : {Json{{"x", 1}}, Json("x"), Json(true), Json(1.5), Json::array({"x"}), Json::array({1.5})}) {
            if(common.count(key) || (wrong.type() == good.type() && (!wrong.is_array() || wrong[0].type() == good[0].type()))) continue;
            auto values = metadata;
            values[key] = wrong;
            refusesHead(outputs, values);
        }
    CHECK_THROWS_AS(p.create<Node>()->setNNArchiveHead(headOf("OtherParser", outputs, metadata)), std::runtime_error);
    Json whole = metadata, real = metadata;  // The archives of the zoo have "scale_factor": 192 and not 192.0
    for(auto& entry : metadata.items())
        if(entry.value().is_number_float()) whole[entry.key()] = 1, real[entry.key()] = 1.;
    const auto integers = p.create<Node>(), floats = p.create<Node>();
    integers->setNNArchiveHead(headOf(Node::NAME, outputs, whole));
    floats->setNNArchiveHead(headOf(Node::NAME, outputs, real));
    CHECK((wire(*integers) == wire(*floats)));
    const auto none = p.create<Node>();
    none->setNNArchiveHead(headOf(Node::NAME, outputs, Json::object()));
    for(const auto& [key, value] : metadata.items()) {  // Each key alone changes what the device gets
        if(key == "prompt") continue;                   // Not possible without the data of the prompt
        const auto node = p.create<Node>();
        node->setNNArchiveHead(headOf(Node::NAME, outputs, {{key, value}}));
        CHECK_FALSE((wire(*node) == wire(*none)));
    }
    // A key that is missing or null leaves the default, or the value of the setter
    Json nulls = metadata;
    for(auto& v : nulls) v = nullptr;
    for(const auto& m : {Json::object(), nulls}) {
        const auto fresh = p.create<Node>(), set = p.create<Node>();
        auto emptied = headOf(Node::NAME, outputs, metadata);
        emptied.metadata = headOf(Node::NAME, outputs, m).metadata;
        fresh->setNNArchiveHead(emptied);
        CHECK((wire(*fresh) == wire(*named)));
        if(!values || std::is_same_v<Node, node::ClassificationSequenceParser>) continue;  // This parser clears the ignored indexes ("like the source parser")
        values(*set);
        if(size) size(*set);
        set->setNNArchiveHead(headOf(Node::NAME, outputs, m));
        CHECK((wire(*set) == wire(*bySetters)));
    }
}
TEST_CASE("the head of a parser in an NN archive gives the same settings as the setters") {
    const Json labels = Json::array({"left", "right"}), edges = Json::array({Json::array({0, 1})});
    const std::vector<std::string> names{"left", "right"};
    const auto layer = [](auto& n) { n.setOutputLayerName("a"); };

    check<node::EmbeddingsParser>({"a"}, Json::object(), layer);
    check<node::RegressionParser>({"a"}, Json::object(), layer);
    check<node::ImageOutputParser>({"a"}, {{"output_is_bgr", true}}, layer, [](auto& n) { n.setBGROutput(true); });
    check<node::MapOutputParser>({"a"}, {{"min_max_scaling", true}}, layer, [](auto& n) { n.setMinMaxScaling(true); });
    check<node::ClassificationParser>(
        {"a"}, {{"classes", labels}, {"n_classes", 2}, {"is_softmax", false}}, layer, [&](auto& n) { n.setClasses(names), n.setSoftmax(false); });
    check<node::ClassificationSequenceParser>(
        {"a"},
        {{"classes", labels}, {"n_classes", 2}, {"is_softmax", false}, {"ignored_indexes", {1, 0}}, {"remove_duplicates", true}, {"concatenate_classes", true}},
        layer,
        [&](auto& n) { n.setClasses(names), n.setSoftmax(false), n.setIgnoredIndexes({1, 0}), n.setRemoveDuplicates(true), n.setConcatenateClasses(true); });
    check<node::KeypointParser>(
        {"a"},
        {{"scale_factor", 2.5}, {"n_keypoints", 2}, {"score_threshold", .25}, {"keypoint_labels", labels}, {"skeleton_edges", edges}},
        layer,
        [&](auto& n) { n.setScaleFactor(2.5f), n.setNumKeypoints(2), n.setScoreThreshold(.25f), n.setLabelNames(names), n.setEdges({{0, 1}}); });
    check<node::SuperAnimalParser>(
        {"a"},
        {{"scale_factor", 2.5}, {"n_keypoints", 2}, {"score_threshold", .25}, {"keypoint_labels", labels}, {"skeleton_edges", edges}},
        layer,
        [&](auto& n) { n.setScaleFactor(2.5f), n.setNumKeypoints(2), n.setScoreThreshold(.25f), n.setLabelNames(names), n.setEdges({{0, 1}}); });
    check<node::HRNetParser>({"a"}, {{"score_threshold", .25}, {"keypoint_labels", labels}, {"skeleton_edges", edges}}, layer, [&](auto& n) {
        n.setScoreThreshold(.25f), n.setLabelNames(names), n.setEdges({{0, 1}});
    });
    check<node::PPTextDetectionParser>(
        {"a"},
        {{"conf_threshold", .25}, {"mask_threshold", .125}, {"max_det", 5}},
        [](auto&) {},
        [](auto& n) { n.setConfidenceThreshold(.25f), n.setMaskThreshold(.125f), n.setMaxDetections(5); });
    check<node::MPPalmDetectionParser>(
        {"a", "b"},
        {{"conf_threshold", .25}, {"iou_threshold", .125}, {"max_det", 5}, {"scale", 128}, {"classes", labels}},
        [](auto& n) { n.setOutputLayerNames({"a", "b"}); },
        [&](auto& n) { n.setConfidenceThreshold(.25f), n.setIouThreshold(.125f), n.setMaxDetections(5), n.setScale(128), n.setLabelNames(names); });
    check<node::FastSAMParser>(
        {"1_yolo", "1_masks", "p"},
        {{"conf_threshold", .25},
         {"iou_threshold", .125},
         {"n_classes", 3},
         {"protos_output", "p"},
         {"mask_conf", .75},
         {"points", {4, 5}},
         {"point_label", 0},
         {"bbox", {1, 2, 3, 4}},
         {"prompt", "bbox"}},
        [](auto& n) { n.setYoloOutputs({"1_yolo"}), n.setMaskOutputs({"1_masks"}); },
        [](auto& n) {
            n.setConfidenceThreshold(.25f), n.setIouThreshold(.125f), n.setNumClasses(3), n.setProtosOutput("p"), n.setMaskConfidence(.75f), n.setPoints(4, 5),
                n.setPointLabel(0), n.setBoundingBox({1, 2, 3, 4}), n.setPrompt("bbox");
        });

    const auto size = [](auto& n) { n.setInputSize(160, 96); };
    check<node::LaneDetectionParser>(
        {"a"},
        {{"row_anchors", {5, 9}}, {"griding_num", 100}, {"cls_num_per_lane", 2}},
        layer,
        [](auto& n) { n.setRowAnchors({5, 9}), n.setGridingNum(100), n.setClsNumPerLane(2); },
        size);
    check<node::MLSDParser>(
        {"heat", "tpMap"},
        {{"topk_n", 9}, {"score_thr", .25}, {"dist_thr", 3.5}},
        [](auto& n) { n.setOutputLayerHeat("heat"), n.setOutputLayerTPMap("tpMap"); },
        [](auto& n) { n.setTopK(9), n.setScoreThreshold(.25f), n.setDistanceThreshold(3.5f); },
        size);
    check<node::RFDETRParser>(
        {"a", "b"},
        {{"conf_threshold", .25}, {"max_det", 5}, {"mask_conf", .75}, {"classes", labels}},
        [](auto& n) { n.setOutputLayerNames({"a", "b"}); },
        [&](auto& n) { n.setConfidenceThreshold(.25f), n.setMaxDetections(5), n.setMaskConfidence(.75f), n.setLabelNames(names); },
        size);
    check<node::SCRFDParser>(
        {"score_8", "bbox_8", "kps_8"},
        {{"conf_threshold", .25}, {"iou_threshold", .125}, {"max_det", 5}, {"feat_stride_fpn", {8}}, {"num_anchors", 3}, {"classes", labels}},
        [](auto& n) { n.setOutputLayerNames({"score_8", "bbox_8", "kps_8"}); },
        [&](auto& n) {
            n.setConfidenceThreshold(.25f), n.setIouThreshold(.125f), n.setMaxDetections(5), n.setFeatStrideFPN({8}), n.setNumAnchors(3),
                n.setLabelNames(names);
        },
        size);
    check<node::YuNetParser>(
        {"loc", "conf", "iou"},
        {{"conf_threshold", .25}, {"iou_threshold", .125}, {"max_det", 5}, {"classes", labels}},
        [](auto& n) { n.setOutputLayerLoc("loc"), n.setOutputLayerConf("conf"), n.setOutputLayerIou("iou"); },
        [&](auto& n) { n.setConfidenceThreshold(.25f), n.setIouThreshold(.125f), n.setMaxDetections(5), n.setLabelNames(names); },
        size);
    const auto xfeatLayers = [](auto& n) { n.setOutputLayerFeats("feats"), n.setOutputLayerKeypoints("keypoints"), n.setOutputLayerHeatmaps("heatmaps"); };
    const auto xfeatValues = [](auto& n) { n.setOriginalSize(320, 240), n.setMaxKeypoints(9); };
    const Json xfeat{{"original_size", {320, 240}}, {"max_keypoints", 9}};
    check<node::XFeatMonoParser>({"feats", "keypoints", "heatmaps"}, xfeat, xfeatLayers, xfeatValues, size);
    check<node::XFeatStereoParser>({"feats", "keypoints", "heatmaps"}, xfeat, xfeatLayers, xfeatValues, size);
}

TEST_CASE("the archive gives the number of classes without names, no layer with an unknown name, and the size of the network input only when it has one") {
    dai::Pipeline p(false);
    const auto wire = [&p](const auto& n) { return p.getPipelineSchema().nodes.at(n->id).properties; };
    const auto sam = p.create<node::FastSAMParser>();
    sam->setNNArchiveHead(headOf(sam->NAME, {"x"}, Json::object()));
    CHECK((wire(sam) == wire(p.create<node::FastSAMParser>())));
    for(const auto& inputs : {Shapes{}, Shapes{{"", {1, 3, 96, 160}}}}) {
        const auto boxes = p.create<node::RFDETRParser>();
        boxes->setNNArchive(archiveOf(Json::array({{{"parser", boxes->NAME}, {"outputs", Json::array()}, {"metadata", Json::object()}}}), inputs));
        CHECK((wire(boxes) == wire(p.create<node::RFDETRParser>())));
    }
    const auto classes = p.create<node::ClassificationParser>();
    const auto sequence = p.create<node::ClassificationSequenceParser>();
    classes->setNNArchiveHead(headOf(classes->NAME, {"a"}, {{"n_classes", 7}}));
    sequence->setNNArchiveHead(headOf(sequence->NAME, {"a"}, {{"n_classes", 7}}));
    CHECK((classes->properties.nClasses == 7 && sequence->properties.nClasses == 7));
    const auto lines = p.create<node::MLSDParser>();
    lines->setNNArchiveHead(headOf(lines->NAME, {"tpMap", "x"}, Json::object()));
    CHECK((lines->getOutputLayerTPMap() == "tpMap" && lines->getOutputLayerHeat().empty()));
    const auto xfeat = [&](auto parser) {
        parser->setNNArchiveHead(headOf(parser->NAME, {"my_feats", "my_keypoints", "x"}, Json::object()));
        CHECK((parser->getOutputLayerFeats() == "my_feats" && parser->getOutputLayerKeypoints() == "my_keypoints"));
        CHECK(parser->getOutputLayerHeatmaps() == p.create<typename decltype(parser)::element_type>()->getOutputLayerHeatmaps());
        const Json size{{"input_size", {32, 24}}};
        parser->setNNArchive(archiveOf(Json::array({{{"parser", parser->NAME}, {"outputs", {"feats", "keypoints", "heatmaps"}}, {"metadata", size}}}), false));
        CHECK(parser->getInputSize() == std::pair(32u, 24u));
    };
    xfeat(p.create<node::XFeatMonoParser>());
    xfeat(p.create<node::XFeatStereoParser>());
}

// The setter refuses the values outside of its domain and keeps the last valid one. Each valid value changes what the device gets.
template <class Node, class Set, class T>
static void checkDomain(const char* setting, Set set, const std::vector<T>& valid, const std::vector<T>& invalid) {
    INFO(Node::NAME << " " << setting);
    dai::Pipeline p(false);
    const auto node = p.create<Node>();
    const auto wire = [&] { return p.getPipelineSchema().nodes.at(node->id).properties; };
    const auto apply = [&](const T& value) {
        if constexpr(std::is_invocable_v<Set, Node&, T>) {
            std::invoke(set, *node, value);
        } else {
            std::apply([&](const auto&... v) { std::invoke(set, *node, v...); }, value);
        }
    };
    auto last = wire();
    for(const auto& v : valid) {
        apply(v);
        CHECK_FALSE(wire() == last);
        last = wire();
    }
    for(const auto& v : invalid) {
        CHECK_THROWS_AS(apply(v), std::runtime_error);
        CHECK(wire() == last);
    }
}
#define CHECK_DOMAIN(parser, setting, ...) checkDomain<node::parser##Parser>(#setting, &node::parser##Parser::set##setting, __VA_ARGS__)
TEST_CASE("a setter of a parser accepts the limits of its domain and refuses the values outside") {
    using Ints = std::vector<int>;
    using Longs = std::vector<int64_t>;
    using Sizes = std::vector<std::pair<uint32_t, uint32_t>>;
    const Floats limits{0, 1}, outside{-1e-45f, 1.0000001f, NAN};
    CHECK_DOMAIN(FastSAM, ConfidenceThreshold, limits, outside);
    CHECK_DOMAIN(FastSAM, IouThreshold, limits, outside);
    CHECK_DOMAIN(FastSAM, MaskConfidence, limits, outside);
    CHECK_DOMAIN(HRNet, ScoreThreshold, limits, outside);
    CHECK_DOMAIN(SuperAnimal, ScoreThreshold, limits, outside);
    CHECK_DOMAIN(Keypoint, ScoreThreshold, limits, outside);
    CHECK_DOMAIN(MLSD, ScoreThreshold, limits, outside);
    CHECK_DOMAIN(MPPalmDetection, ConfidenceThreshold, limits, outside);
    CHECK_DOMAIN(MPPalmDetection, IouThreshold, limits, outside);
    CHECK_DOMAIN(PPTextDetection, ConfidenceThreshold, limits, outside);
    CHECK_DOMAIN(PPTextDetection, MaskThreshold, limits, outside);
    CHECK_DOMAIN(RFDETR, ConfidenceThreshold, limits, outside);
    CHECK_DOMAIN(RFDETR, MaskConfidence, limits, outside);
    CHECK_DOMAIN(SCRFD, ConfidenceThreshold, limits, outside);
    CHECK_DOMAIN(SCRFD, IouThreshold, limits, outside);
    CHECK_DOMAIN(YuNet, ConfidenceThreshold, limits, outside);
    CHECK_DOMAIN(YuNet, IouThreshold, limits, outside);

    const Sizes sizes{{1, 1}, {2, 1}, {2, 3}}, noSizes{{0, 1}, {1, 0}};
    CHECK_DOMAIN(LaneDetection, InputSize, sizes, noSizes);
    CHECK_DOMAIN(MLSD, InputSize, sizes, noSizes);
    CHECK_DOMAIN(RFDETR, InputSize, sizes, noSizes);
    CHECK_DOMAIN(SCRFD, InputSize, sizes, noSizes);
    CHECK_DOMAIN(YuNet, InputSize, sizes, noSizes);
    CHECK_DOMAIN(XFeatMono, InputSize, sizes, noSizes);
    CHECK_DOMAIN(XFeatMono, OriginalSize, sizes, noSizes);
    CHECK_DOMAIN(XFeatStereo, InputSize, sizes, noSizes);
    CHECK_DOMAIN(XFeatStereo, OriginalSize, sizes, noSizes);

    const Ints counts{2, 1}, noCounts{0, -1};
    const Longs manyCounts{2, 1}, manyNoCounts{0, -1};
    CHECK_DOMAIN(FastSAM, NumClasses, counts, noCounts);
    CHECK_DOMAIN(MLSD, TopK, counts, noCounts);
    CHECK_DOMAIN(MPPalmDetection, MaxDetections, counts, noCounts);
    CHECK_DOMAIN(PPTextDetection, MaxDetections, counts, noCounts);
    CHECK_DOMAIN(RFDETR, MaxDetections, counts, noCounts);
    CHECK_DOMAIN(SCRFD, MaxDetections, counts, noCounts);
    CHECK_DOMAIN(YuNet, MaxDetections, Ints{1, 0, -1}, Ints{});  // 0 and less: no limit
    CHECK_DOMAIN(XFeatMono, MaxKeypoints, counts, noCounts);
    CHECK_DOMAIN(XFeatStereo, MaxKeypoints, counts, noCounts);
    CHECK_DOMAIN(SuperAnimal, NumKeypoints, manyCounts, manyNoCounts);
    CHECK_DOMAIN(Keypoint, NumKeypoints, manyCounts, manyNoCounts);
    CHECK_DOMAIN(LaneDetection, ClsNumPerLane, manyCounts, manyNoCounts);
    CHECK_DOMAIN(LaneDetection, GridingNum, Longs{3, 2}, Longs{1, 0});

    CHECK_DOMAIN(SuperAnimal, ScaleFactor, Floats{2, 1e-30f}, Floats{0, -1, NAN});
    CHECK_DOMAIN(Keypoint, ScaleFactor, Floats{2, 1e-30f}, Floats{0, -1, NAN});
    CHECK_DOMAIN(MLSD, DistanceThreshold, Floats{1, 0}, Floats{-1e-45f, NAN});
    CHECK_DOMAIN(LaneDetection, RowAnchors, std::vector<Longs>{{5, 9}}, std::vector<Longs>{{}});
    CHECK_DOMAIN(SCRFD, FeatStrideFPN, std::vector<Longs>{{4, 64}, {1}}, std::vector<Longs>{{8, 0}, {-8}});
    CHECK_DOMAIN(ClassificationSequence, IgnoredIndexes, std::vector<Ints>{{3, 0}, {}}, std::vector<Ints>{{-1}, {2, -5}});
    using Names = std::vector<std::string>;
    CHECK_DOMAIN(MPPalmDetection, OutputLayerNames, std::vector<Names>{{"a", "b"}}, std::vector<Names>{{"a"}, {"a", "b", "c"}});
    CHECK_DOMAIN(FastSAM, PointLabel, Ints{1, 0}, Ints{-1, 2});
    using Boxes = std::vector<std::array<int32_t, 4>>;
    CHECK_DOMAIN(FastSAM,
                 BoundingBox,
                 Boxes{{0, 0, 1, 1}, {-5, -6, 1, 1}},
                 Boxes{{5, 2, 5, 40}, {1, 40, 30, 40}, {31, 2, 30, 40}, {1, 41, 30, 40}, {-2, 2, 0, 40}, {1, -2, 30, 0}});

    dai::Pipeline p(false);
    const auto sam = p.create<node::FastSAMParser>();
    CHECK_THROWS_AS(sam->setPrompt("bbox"), std::runtime_error);  // The data of the prompt is missing
    const auto noLabel = p.create<node::FastSAMParser>();
    noLabel->setPoints(17, -23);
    CHECK_THROWS_AS(noLabel->setPrompt("point"), std::runtime_error);
    sam->setPointLabel(1);
    CHECK_THROWS_AS(sam->setPrompt("point"), std::runtime_error);
    sam->setPoints(17, -23);
    CHECK_NOTHROW(sam->setPrompt("point"));
    for(const auto* name : {"", "box"}) CHECK_THROWS_AS(sam->setPrompt(name), std::runtime_error);
    sam->setBoundingBox({1, 2, 3, 4});
    CHECK_NOTHROW(sam->setPrompt("bbox"));
}
