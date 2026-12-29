#include <cfloat>
#include <numeric>
#include <set>

#include "tensors.hpp"
using Head = dai::nn_archive::v1::Head;
using Detections = std::shared_ptr<dai::ImgDetections>;

enum Family { R1AF, V3AB, V5AB, TLBR, YOLO26 };
const std::vector<std::vector<std::string>> versions{{"yolov6", "yolov6r1"},
                                                     {"yolov3", "yolov3-tiny"},
                                                     {"yolov5", "yolov5-u", "yolov7", "yolo-p"},
                                                     {"yolov8", "yolov6r2", "yolov8n", "yolov10", "yolov11", "yolov12"},
                                                     {"yolo26"}};

struct Box {
    float x, y, w, h, score;
    int label, layer, row, col, anchor;
    bool shown;
};
static float logit(float p) {
    return std::log(p / (1 - p));
}
// The published formulas of the families, solved for the output of the network
static std::array<float, 4> encode(Family f, const Box& b, float s, float aw = 1, float ah = 1) {
    const float gx = (b.x + b.w / 2) / s - b.col, gy = (b.y + b.h / 2) / s - b.row;
    if(f == R1AF) return {gx, gy, std::log(b.w / s), std::log(b.h / s)};
    if(f == V3AB) return {logit(gx), logit(gy), std::log(b.w / aw), std::log(b.h / ah)};
    if(f == V5AB) return {(gx + 0.5f) / 2, (gy + 0.5f) / 2, std::sqrt(b.w / aw) / 2, std::sqrt(b.h / ah) / 2};
    if(f == TLBR) return {b.w / 2 / s - gx + 0.5f, b.h / 2 / s - gy + 0.5f, b.w / 2 / s + gx - 0.5f, b.h / 2 / s + gy - 0.5f};
    return {b.x, b.y, b.x + b.w, b.y + b.h};
}

struct Parser {  // The host node
    HostPipeline p;
    std::shared_ptr<dai::node::DetectionParser> node = p.create<dai::node::DetectionParser>();
    std::shared_ptr<dai::InputQueue> in;
    std::shared_ptr<dai::MessageQueue> out;

    explicit Parser(const std::function<void(dai::node::DetectionParser&)>& setup) {
        node->setRunOnHost(true);
        node->setLogLevel(dai::LogLevel::OFF);
        setup(*node);
        in = node->input.createInputQueue();
        out = node->out.createOutputQueue();
        p.start();
    }
    explicit Parser(const Head& head) : Parser([&](auto& n) { n.setNNArchiveHead(head); }) {}
    Detections operator()(const std::shared_ptr<dai::NNData>& nn) {  // Throws when the node stops with an error
        in->send(nn);
        return next();
    }
    Detections next() {
        bool timedOut = false;
        auto result = out->get<dai::ImgDetections>(std::chrono::seconds(20), timedOut);
        REQUIRE(result != nullptr);
        return result;
    }
};

struct Network {  // A YOLO head, its output and the boxes that are written in it, best score first
    Head head;
    std::shared_ptr<dai::NNData> nn = std::make_shared<dai::NNData>();
    std::vector<Box> shown;
    int w, h;
    double pixels, score;  // Tolerances from the rounding step of the number type
};
static Network network(Rand& r, Family f, bool masksAndKeypoints = false) {
    Network n;
    n.w = 32 * r.integer(2, 5), n.h = 32 * r.integer(1, 4);
    const int classes = r.integer(1, 9), anchors = f == V3AB || f == V5AB ? r.integer(1, 3) : 1, layers = f == YOLO26 ? 1 : r.integer(1, 3);
    std::vector<int64_t> strides(layers);
    std::vector<std::vector<std::vector<double>>> anchorSizes(layers);
    for(int l = 0; l < layers; ++l) {
        strides[l] = f == YOLO26 ? 1 : 8 << l;
        for(int a = 0; a < anchors; ++a) anchorSizes[l].push_back({static_cast<double>(r.integer(10, 40)), static_cast<double>(r.integer(10, 40))});
    }
    auto& m = n.head.metadata;
    n.head.parser = "YOLO";
    m.subtype = versions[f][r.integer(0, static_cast<int>(versions[f].size()) - 1)];
    if(r.integer(0, 1)) {
        m.classes.emplace();
        for(int c = 0; c < classes; ++c) m.classes->push_back("name " + std::to_string(c));
    } else {
        m.nClasses = classes;
    }
    const std::vector<std::string> names{"output1_yolo", "output2_yolo", "output3_yolo"};
    n.head.outputs = std::vector<std::string>(names.begin(), names.begin() + layers);
    if(r.integer(0, 1)) m.yoloOutputs = n.head.outputs;
    m.strides = strides;
    if(f == V3AB || f == V5AB) m.anchors = anchorSizes;
    const float limit = static_cast<float>(r.real(0.25, 0.5));
    m.confThreshold = limit;
    m.iouThreshold = 1;  // Only equal boxes are doubles: the suppression has its own law

    const Type type = std::array{Type::FP32, Type::FP16, Type::U16F}[r.integer(0, 2)];
    const bool stored = r.integer(0, 1);  // Float tensors can have a scale and a zero point too
    const float scale = type != Type::U16F ? 1.f + stored : f == YOLO26 ? 1.f / 256 : 1.f / 4096;
    const float zero = type != Type::U16F ? stored : f == YOLO26 ? 0 : 32768;
    n.score = 1e-5
              + (type == Type::U16F   ? scale
                 : type == Type::FP32 ? 0
                                      : 1. / 256);  // Half a step of FP16 is 1/512 up to 8 and 1/16 up to 255, times the scale
    // d(box)/d(value): 32 for a stride, w = 40 for exp(), and 4 * sqrt(w * a) <= 160 for the square of v5, for half a step at each of 2 values
    n.pixels = f == YOLO26 ? 1e-3 + (type == Type::FP16 ? 1. / 8 : type == Type::U16F ? scale : 0) : 200 * n.score;
    const int queries = r.integer(12, 13) + classes;  // Not 5 + classes: then the parser cannot find the axis of the channels
    const auto& layout = commonLayouts[r.integer(0, 3)];
    const auto cell = [&](int l) {
        return f == YOLO26 ? std::pair(1, queries) : std::pair(static_cast<int>(n.h / strides[l]), static_cast<int>(n.w / strides[l]));
    };
    const auto addLayer = [&](const std::string& name, int l, int channels) {
        const auto [h, w] = cell(l);
        Tensor t(*n.nn, name, layout, type, h, w, channels, [&] { return r.integer(0, 3); }, 7 / scale + zero);
        n.nn->tensors.back().qpScale = scale;
        n.nn->tensors.back().qpZp = zero;
        return t;
    };
    const auto put = [&](Tensor& t, int row, int col, int c, float v) {
        t.set(row, col, c, type == Type::U16F ? std::clamp(std::round(v / scale + zero), 0.f, 65535.f) : v / scale + zero);
    };
    const Tensor decoy(*n.nn, "decoy", layout, Type::U8F, 3, 5, 7, [] { return 0; }, 1);
    std::vector<Tensor> out;
    const float none = f == V3AB ? -6.f : 0.f;
    for(int l = 0; l < layers; ++l) {
        out.push_back(addLayer(names[l], l, anchors * (5 + classes)));
        for(int y = 0; y < cell(l).first; ++y)
            for(int x = 0; x < cell(l).second; ++x)
                for(int c = 0; c < anchors * (5 + classes); ++c) put(out[l], y, x, c, none);
    }
    const int count = r.integer(0, 12);
    std::set<std::array<int, 4>> used;
    for(int i = 0; i < count; ++i) {
        Box b;
        b.layer = r.integer(0, layers - 1), b.anchor = r.integer(0, anchors - 1), b.label = r.integer(0, classes - 1);
        b.row = r.integer(0, cell(b.layer).first - 1), b.col = r.integer(0, cell(b.layer).second - 1);
        if(!used.insert({b.layer, masksAndKeypoints ? 0 : b.anchor, b.row, b.col}).second) continue;  // All anchors of a cell have one mask and one skeleton
        const float s = strides[b.layer];
        const float cx = f == YOLO26 ? r.real(4, n.w - 4) : (b.col + r.real(0.1, 0.9)) * s,
                    cy = f == YOLO26 ? r.real(4, n.h - 4) : (b.row + r.real(0.1, 0.9)) * s;
        b.w = r.real(6, 40), b.h = r.real(6, 40), b.x = cx - b.w / 2, b.y = cy - b.h / 2;
        b.shown = r.integer(0, 3);
        // The end-to-end head has the final score in the place of the object score. For V3AB all classes are above 0.5
        const bool weakObject = f == YOLO26 || f == V3AB || r.integer(0, 1);
        const float object = !b.shown && weakObject ? 0.1f : 0.95f;
        const float best = !b.shown && !weakObject ? 0.06f : 0.9f - 0.03f * i;
        const auto prob = [&](float p) { return f == V3AB ? logit(p) : p; };
        const auto t = encode(f, b, s, anchorSizes[b.layer][b.anchor][0], anchorSizes[b.layer][b.anchor][1]);
        const int c0 = b.anchor * (5 + classes);
        for(int c = 0; c < 4; ++c) put(out[b.layer], b.row, b.col, c0 + c, t[c]);
        put(out[b.layer], b.row, b.col, c0 + 4, prob(object));
        for(int c = 0; c < classes; ++c) put(out[b.layer], b.row, b.col, c0 + 5 + c, prob(c == b.label ? best : static_cast<float>(r.real(0.02, best - 0.03))));
        b.score = f == V3AB || f == V5AB ? object * best : best;
        if(b.shown) n.shown.push_back(b);
    }
    n.nn->transformation = dai::ImgTransformation(n.w, n.h);
    n.nn->setSequenceNum(r.integer(1, 1000));
    if(masksAndKeypoints) {
        n.head.outputs->push_back("a_masks");  // The mask of box i has the sign of its coefficient in the full box
        xt::xarray<float> proto = xt::ones<float>({1, 2, 4, 4});
        for(int i = 16; i < 32; ++i) proto.flat(i) = -1;
        n.nn->addTensor("protos_output", proto);
        for(int l = 0; l < layers; ++l) {
            auto t = addLayer("output" + std::to_string(l + 1) + "_masks", l, 2);
            for(const auto& b : n.shown)
                if(b.layer == l) put(t, b.row, b.col, 0, 1), put(t, b.row, b.col, 1, b.label % 2 ? 2 : 0.5f);
        }

        const int source = r.integer(0, 2);  // The number of the keypoints, their names or both
        if(source != 1) m.nKeypoints = 2;
        if(source != 0) m.extraParams["keypoint_label_names"] = {"nose", "ear"};
        m.extraParams["skeleton_edges"] = {{0, 1}};
        for(int l = 0; l < layers; ++l) {
            Tensor t(*n.nn, "kpt_output" + std::to_string(l + 1), commonLayouts[2], Type::FP32, 1, cell(l).first * cell(l).second, 6, [] { return 0; }, 0);
            for(const auto& b : n.shown)
                if(b.layer == l)
                    for(int c = 0; c < 6; ++c) t.set(0, b.row * cell(l).second + b.col, c, std::array{b.x, b.y, 1.f, b.x + b.w, b.y + b.h, -1.f}[c]);
        }
    }
    return n;
}
static void checkBoxes(const Network& n, const dai::ImgDetections& out) {
    REQUIRE(out.detections.size() == n.shown.size());
    for(size_t i = 0; i < n.shown.size(); ++i) {
        const auto& b = n.shown[i];
        const auto& d = out.detections[i];
        CAPTURE(i, b.layer, b.row, b.col, b.anchor);
        CHECK(int(d.label) == b.label);
        CHECK(d.labelName == (n.head.metadata.classes ? n.head.metadata.classes->at(b.label) : ""));
        CHECK_THAT(d.confidence, WithinAbs(b.score, n.score));
        CHECK_THAT(d.xmin * n.w, WithinAbs(std::clamp<float>(b.x, 0, n.w), n.pixels));
        CHECK_THAT(d.ymin * n.h, WithinAbs(std::clamp<float>(b.y, 0, n.h), n.pixels));
        CHECK_THAT(d.xmax * n.w, WithinAbs(std::clamp<float>(b.x + b.w, 0, n.w), n.pixels));
        CHECK_THAT(d.ymax * n.h, WithinAbs(std::clamp<float>(b.y + b.h, 0, n.h), n.pixels));
    }
}

TEST_CASE("the detection parser gives back the boxes that were written into the output of the network") {
    const Family family = GENERATE(R1AF, V3AB, V5AB, TLBR, YOLO26);
    Rand r(family);
    int shown = 0, clipped = 0;
    const auto enough = [&] { return shown > 40 && clipped > 4; };
    for(int k = 0; k < 25 || (k < 1000 && !enough()); ++k) {  // Goes on until each kind of input was there
        auto n = network(r, family);
        CAPTURE(versions[family][0], k, n.w, n.h, n.pixels);
        const auto out = Parser(n.head)(n.nn);
        checkBoxes(n, *out);
        CHECK_FALSE(out->getMaskData());
        for(const auto& d : out->detections) CHECK(d.getKeypoints().empty());
        CHECK(out->getSequenceNum() == n.nn->getSequenceNum());
        CHECK(out->transformation->getSize() == std::pair<size_t, size_t>(n.w, n.h));
        shown += n.shown.size();
        for(const auto& b : n.shown) clipped += b.x < 0 || b.y < 0 || b.x + b.w > n.w || b.y + b.h > n.h;
    }
    CHECK(enough());
}

// Adds a layer. The value of a stored number is (code - 4) / 4
static void addCodes(
    dai::NNData& nn, Rand& r, const std::string& name, const Layout& layout, Type type, int h, int w, int c, const std::function<double(int, int, int)>& code) {
    Tensor t(nn, name, layout, type, h, w, c, [&] { return r.integer(0, 2); }, 8);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x)
            for(int i = 0; i < c; ++i) t.set(y, x, i, code(y, x, i));
    nn.tensors.back().quantization = true, nn.tensors.back().qpZp = 4, nn.tensors.back().qpScale = 0.25f;
}
static dai::DetectionParserOptions optionsOf(Family family, int classes, float limit, float iou) {
    dai::DetectionParserOptions o;
    o.nnFamily = DetectionNetworkType::YOLO, o.subtype = versions[family][0], o.classes = classes, o.coordinates = 4;
    o.confidenceThreshold = limit, o.iouThreshold = iou, o.strides = {8}, o.anchorsV2 = {{{9, 9}}};
    return o;
}
static std::function<void(dai::node::DetectionParser&)> with(const dai::DetectionParserOptions& o) {
    return [o](auto& node) {
        node.properties.parser = o;
        node.setSubtype(o.subtype), node.setConfidenceThreshold(o.confidenceThreshold), node.setIouThreshold(o.iouThreshold);
    };
}
TEST_CASE("boxes with equal scores, with a score on the limit and outside of the picture come out as they were written") {
    const Family family = GENERATE(R1AF, V3AB, V5AB, TLBR, YOLO26);
    int found = 0, outside = 0, onLimit = 0;
    const auto enough = [&] { return found > 40 && outside > 2 && (onLimit > 2 || family == V3AB); };
    for(unsigned seed = 0; seed < 30 || (seed < 1000 && !enough()); ++seed) {  // Goes on until each kind of input was there
        Rand r(seed);
        const auto nn = std::make_shared<dai::NNData>();
        const int W = r.integer(2, 40), H = r.integer(2, 40), classes = r.integer(1, 3), block = 5 + classes;
        const int anchors = family == V3AB || family == V5AB ? r.integer(1, 2) : 1, layers = family == YOLO26 ? 1 : r.integer(1, 2);
        const float limit = std::array{0.f, 0.25f, 0.5f}[r.integer(0, 2)];
        auto p = optionsOf(family, classes, limit, 2);  // No pair of boxes has an IoU of 2
        p.strides.clear(), p.anchorsV2.clear();
        const int names = r.integer(0, 2);
        if(names) p.classNames = names == 1 ? std::vector<std::string>{} : std::vector<std::string>{"zero", "one", "two"};
        std::vector<Box> expected;
        bool rounding = false;
        for(int l = 0; l < layers; ++l) {
            const int s = std::array{1, 2, 8}[r.integer(0, 2)], h = family == YOLO26 ? 1 : r.integer(1, 4), w = r.integer(1, 5);
            p.strides.push_back(s), p.anchorsV2.emplace_back();
            for(int a = 0; a < anchors; ++a) p.anchorsV2[l].push_back({static_cast<float>(r.integer(1, 4)), static_cast<float>(r.integer(1, 4))});
            std::vector<float> values;
            for(int i = 0; i < h * w * anchors; ++i) {
                const auto& size = p.anchorsV2[l][i % anchors];
                const float reach = family == V3AB ? 0.45f : family == V5AB ? 0.95f : 4;  // These two can move the centre by 0.5 and by 1 cell
                Box b{};
                b.col = i / anchors % w, b.row = i / anchors / w, b.w = r.real(1, 40), b.h = r.real(1, 40);
                b.x = (b.col + 0.5f + r.real(-reach, reach)) * s - b.w / 2, b.y = (b.row + 0.5f + r.real(-reach, reach)) * s - b.h / 2;
                for(const float t : encode(family, b, s, size[0], size[1])) values.push_back(t);
                const bool product = family == V3AB || family == V5AB;  // The others have the final score in the place of the object score
                b.label = r.integer(0, classes - 1);
                const float best = family == V3AB ? 0.9f : r.integer(classes > 1, 4) / 4.f;  // For V3AB all best classes are above 0.5
                const float object = product ? std::array{0.5f, 0.9f}[r.integer(0, 1)] : best;
                b.score = product ? object * best : best;
                values.push_back(family == V3AB ? logit(object) : object);
                for(int c = 0; c < classes; ++c) values.push_back(family == V3AB ? logit(c == b.label ? best : 0.3f) : c == b.label ? best : best / 2);
                const bool inside = b.x < W && b.y < H && b.x + b.w > 0 && b.y + b.h > 0;
                for(const float edge : {b.x - W, b.y - H, b.x + b.w, b.y + b.h}) rounding |= std::abs(edge) < 1e-3;
                outside += !inside, onLimit += inside && b.score == limit;
                if(inside && b.score >= limit) expected.push_back(b);
            }
            addCodes(*nn, r, std::string(1, "ab"[l]) + "_yolo", commonLayouts[r.integer(0, 3)], Type::FP32, h, w, anchors * block, [&](int y, int x, int c) {
                return 4 + 4 * values[(y * w + x) * anchors * block + c];
            });
        }
        if(r.integer(0, 1)) {  // With names, the parser uses only these layers
            p.outputNamesToUse = {"a_yolo", "b_yolo"};
            p.outputNamesToUse.resize(layers);
            addCodes(*nn, r, "c_yolo", commonLayouts[0], Type::U8F, 2, 2, anchors * block, [](int, int, int) { return 8; });
        }
        nn->transformation = dai::ImgTransformation(W, H);
        // No rule for a box that touches the picture up to the rounding of float32, and for a box in the first pixel (its unit is not defined)
        if(rounding || std::any_of(expected.begin(), expected.end(), [](auto& b) { return b.x + b.w < 1.001f && b.y + b.h < 1.001f; })) continue;
        const auto out = Parser(with(p))(nn);
        CAPTURE(versions[family][0], seed, W, H, limit);
        REQUIRE(out->detections.size() == expected.size());
        CHECK(std::is_sorted(out->detections.begin(), out->detections.end(), [](auto& a, auto& b) { return a.confidence > b.confidence; }));
        for(const auto& d : out->detections) {  // Boxes with equal scores have no order
            const auto same = [&](const Box& b) {
                const auto cut = [](float x, int size) { return std::clamp<double>(x, 0, size); };
                const double error = std::max({std::abs(d.xmin * W - cut(b.x, W)),
                                               std::abs(d.ymin * H - cut(b.y, H)),
                                               std::abs(d.xmax * W - cut(b.x + b.w, W)),
                                               std::abs(d.ymax * H - cut(b.y + b.h, H))});
                // Not more than 8 roundings of numbers up to 1 (score) and up to 400 px (a code up to 200 with a stride of 8 px)
                return static_cast<int>(d.label) == b.label && std::abs(d.confidence - b.score) < 8 * FLT_EPSILON && error < 8 * 400 * FLT_EPSILON;
            };
            const auto match = std::find_if(expected.begin(), expected.end(), same);
            CAPTURE(d.label, d.confidence, d.xmin * W, d.ymin * H, d.xmax * W, d.ymax * H);
            REQUIRE(match != expected.end());
            expected.erase(match);
            CHECK(d.labelName == (names == 2 ? p.classNames->at(d.label) : ""));
            ++found;
        }
    }
    CAPTURE(found, outside, onLimit);
    CHECK(enough());
}
TEST_CASE("the boxes do not depend on the number type, the layout and the padding of a tensor, also when the archive names another order") {
    const Family family = GENERATE(R1AF, V3AB, V5AB, TLBR, YOLO26);
    const std::vector<std::vector<Layout>> layouts{{{Order::NCHW, "NCHW"}, {Order::NHWC, "NHWC"}},
                                                   {{Order::CHW, "CHW"}, {Order::HWC, "HWC"}, {Order::HCW, "HCW"}}};
    const std::vector<std::vector<Order>> named{{Order::NCHW, Order::NHWC, Order::NHCW}, {Order::CHW, Order::HWC, Order::HCW}};
    Rand r(family);
    const int h = family == YOLO26 ? 1 : 4, w = 5;
    std::vector<int> codes(h * w * 7);
    for(size_t i = 0; i < codes.size(); ++i) codes[i] = i % 7 < 2 ? r.integer(4, 5) : i % 7 < 4 ? r.integer(8, 12) : r.integer(6, 8);
    codes[4] = codes[5] = 8;  // The first cell is above the threshold in each family: V3AB needs two probabilities of 0.73
    Parser parse(with(optionsOf(family, 2, 0.5f, 2)));
    const auto boxes = [&](const Layout& layout, Order order, Type type) {
        const auto nn = std::make_shared<dai::NNData>();
        addCodes(*nn, r, "a_yolo", layout, type, h, w, 7, [&](int y, int x, int c) { return codes[(y * w + x) * 7 + c]; });
        nn->tensors.back().order = order;
        nn->transformation = dai::ImgTransformation(40, 32);
        const auto out = parse(nn);
        REQUIRE_FALSE(out->detections.empty());
        return dai::utility::serialize(out->detections);
    };
    const auto expected = boxes(commonLayouts[0], Order::NCHW, Type::FP32);
    for(const int dims : {0, 1})
        for(const auto& layout : layouts[dims])
            for(const Order order : named[dims])
                for(const Type type : {Type::FP32, Type::FP16, Type::U16F, Type::INT, Type::I8, Type::U8F}) {
                    CAPTURE(versions[family][0], layout.letters, int(order), int(type));
                    CHECK(boxes(layout, order, type) == expected);
                }
}

// Each row is one defect of a message or of the settings. The base is correct: all values are 1, and 2 for the right and the lower side of a box
struct Defect {
    std::string name, families;  // The versions of YOLO, 0 is YOLO26. N: only for 4 dimensions
    std::function<void(dai::NNData&, dai::DetectionParserOptions&)> spoil;
};
TEST_CASE("a defect in the output of a network gives an error or no boxes, and never boxes from other numbers") {
    const auto tensor = [](auto change) { return [change](dai::NNData& nn, auto&) { change(nn.tensors[0]); }; };
    const std::vector<Defect> defects{
        {"nothing", "13580", [](auto&, auto&) {}},
        {"one stride more", "1358", [](auto&, auto& p) { p.strides.push_back(8); }},
        {"no anchors", "35", [](auto&, auto& p) { p.anchorsV2.clear(); }},
        {"no width", "13580", [](auto& nn, auto&) { nn.transformation = dai::ImgTransformation(0, 40); }},
        {"no height", "13580", [](auto& nn, auto&) { nn.transformation = dai::ImgTransformation(40, 0); }},
        {"the layer is missing", "13580", [](auto&, auto& p) { p.outputNamesToUse = {"b_yolo"}; }},
        {"two end-to-end layers", "0", [](auto&, auto& p) { p.outputNamesToUse = {"a_yolo", "a_yolo"}; }},
        {"one class more", "13580", [](auto&, auto& p) { ++p.classes; }},
        {"other coordinates", "350", [](auto&, auto& p) { ++p.classes, p.coordinates = 3; }},
        {"channels between the rows", "13580N", tensor([](auto& t) { std::swap(t.dims[2], t.dims[1]), t.order = Order::NHCW; })},
        {"channels between the rows, and the archive says another order", "13580N", tensor([](auto& t) { std::swap(t.dims[2], t.dims[1]); })},
        {"3D order for 4 dimensions", "13580N", tensor([](auto& t) { t.order = Order::CHW; })},
        {"an order without rows", "13580", tensor([](auto& t) { t.order = Order::NC; })},
        {"two pictures", "13580N", tensor([](auto& t) { t.dims[0] = 2, t.strides[0] /= 2; })},
        {"no strides", "13580", tensor([](auto& t) { t.strides.clear(); })},
        {"three strides", "13580N", tensor([](auto& t) { t.strides.pop_back(); })},
        {"first stride 0", "13580", tensor([](auto& t) { t.strides[0] = 0; })},
        {"second stride 0", "13580", tensor([](auto& t) { t.strides[1] = 0; })},
        {"one byte is missing", "13580", [](auto& nn, auto&) { nn.data->setSize(nn.tensors[0].strides[0] * nn.tensors[0].dims[0] - 1); }}};
    for(const Family family : {R1AF, V3AB, V5AB, TLBR, YOLO26})
        for(const auto& layout : {commonLayouts[0], commonLayouts[3]})
            for(const auto& defect : defects) {
                if(defect.families.find("13580"[family]) == std::string::npos || (defect.families.back() == 'N' && layout.letters[0] != 'N')) continue;
                Rand r(1);
                const auto nn = std::make_shared<dai::NNData>();
                auto p = optionsOf(family, 2, 0.5f, 2);
                addCodes(*nn, r, "a_yolo", layout, Type::FP32, family == YOLO26 ? 1 : 2, 3, 7, [](int, int, int c) { return c == 2 || c == 3 ? 12 : 8; });
                nn->transformation = dai::ImgTransformation(40, 40);
                defect.spoil(*nn, p);
                CAPTURE(versions[family][0], layout.letters, defect.name);
                size_t boxes = 0;
                try {
                    boxes = Parser(with(p))(nn)->detections.size();
                } catch(const std::runtime_error&) {
                }
                CHECK((boxes > 0) == (defect.name == "nothing"));
            }
}

TEST_CASE("each box has the mask and the keypoints of its own cell") {
    const Family family = GENERATE(R1AF, V3AB, V5AB, TLBR, YOLO26);
    Rand r(100 + family);
    int painted = 0;
    for(int k = 0; k < 10 || (k < 1000 && painted <= 1000); ++k) {
        const auto n = network(r, family, true);
        CAPTURE(versions[family][0], k);
        const auto out = Parser(n.head)(n.nn);
        REQUIRE(out->detections.size() == n.shown.size());
        const cv::Mat mask = *out->getCvSegmentationMask();
        for(size_t i = 0; i < n.shown.size(); ++i) {
            const auto& b = n.shown[i];
            const auto points = out->detections[i].getKeypoints();
            REQUIRE(points.size() == 2);
            const bool named = n.head.metadata.extraParams.contains("keypoint_label_names");
            CHECK((points[0].labelName == (named ? "nose" : "") && points[1].labelName == (named ? "ear" : "")
                   && out->detections[i].getEdges() == std::vector<dai::Edge>{{0, 1}}));
            CHECK_THAT(points[0].imageCoordinates.x * n.w, WithinAbs(std::max(b.x, 0.f), 1e-3));
            CHECK_THAT(points[0].imageCoordinates.y * n.h, WithinAbs(std::max(b.y, 0.f), 1e-3));
            CHECK_THAT(points[1].imageCoordinates.x * n.w, WithinAbs(std::min<float>(b.x + b.w, n.w), 1e-3));
            CHECK_THAT(points[1].imageCoordinates.y * n.h, WithinAbs(std::min<float>(b.y + b.h, n.h), 1e-3));
            CHECK_THAT(points[0].confidence, WithinAbs(1 / (1 + std::exp(-1.)), 1e-6));
            CHECK_THAT(points[1].confidence, WithinAbs(1 / (1 + std::exp(1.)), 1e-6));
        }
        for(int y = 0; y < n.h; ++y)
            for(int x = 0; x < n.w; ++x) {  // Pixels at the edge of a box are open, because the edge has the rounding of the number type
                int expected = 255;
                bool open = false;
                for(size_t i = n.shown.size(); i-- > 0;) {
                    const auto& b = n.shown[i];
                    if(b.label % 2) continue;
                    const double in = std::min({x + 1 - b.x, b.x + b.w - x, y + 1 - b.y, b.y + b.h - y});
                    if(in > n.pixels) expected = i, open = false;
                    if(std::abs(in) <= n.pixels) open = true;
                }
                if(open) continue;
                painted += expected != 255;
                if(static_cast<int>(mask.at<uint8_t>(y, x)) != expected)
                    FAIL_CHECK("pixel " << x << "," << y << " is " << int(mask.at<uint8_t>(y, x)) << " and not " << expected);
            }
    }
    CHECK(painted > 1000);
}
TEST_CASE("a defect in the layers of the masks or the keypoints gives an error or no masks and no keypoints") {
    using Change = std::function<void(dai::NNData&, dai::DetectionParserOptions&)>;
    const auto tensor = [](int i, auto change) { return [i, change](dai::NNData& nn, auto&) { change(nn.tensors[i]); }; };
    const auto rowsFirst = [](auto& t) { t.order = Order::NHCW, std::swap(t.dims[1], t.dims[2]); };
    enum { YOLO, PROTO, MASK, POINTS };
    const std::vector<std::tuple<std::string, bool, bool, Change>> defects{
        // Are the masks good, are the keypoints good
        {"nothing", true, true, [](auto&, auto&) {}},
        {"no proto layer", false, true, tensor(PROTO, [](auto& t) { t.name = "other"; })},
        {"two proto pictures", false, true, tensor(PROTO, [](auto& t) { t.dims[0] = 2, t.strides[0] /= 2; })},
        {"proto without width", false, true, tensor(PROTO, [](auto& t) { t.dims[3] = 0; })},
        {"proto without height", false, true, tensor(PROTO, [](auto& t) { t.dims[2] = 0; })},
        {"no channels", false, true, [](auto& nn, auto&) { nn.tensors[PROTO].dims[1] = nn.tensors[MASK].dims[1] = 0; }},
        {"proto with two dimensions", false, true, tensor(PROTO, [](auto& t) { t.order = Order::CHW, t.dims = {2, 4}, t.strides = {16, 4}; })},
        {"one coefficient more", false, true, tensor(MASK, [](auto& t) { t.dims[1] = 3; })},
        {"mask in rows", false, true, tensor(MASK, rowsFirst)},
        {"no mask layer", false, true, tensor(MASK, [](auto& t) { t.name = "other"; })},
        {"one keypoint more", true, false, [](auto&, auto& p) { ++*p.nKeypoints; }},
        {"no keypoint layer", true, false, tensor(POINTS, [](auto& t) { t.name = "other"; })},
        {"keypoints in rows", true, false, tensor(POINTS, rowsFirst)}};
    for(const auto& [name, masks, points, spoil] : defects) {
        const auto run = [&, change = spoil](bool wantMasks, bool hasBox) -> Detections {
            Rand r(1);
            const auto nn = std::make_shared<dai::NNData>();
            for(const auto& [layer, channels] :
                {std::pair("a_yolo", 7), std::pair("proto", 2), std::pair("mask_0", 2), std::pair("kpt_output0", 6)})  // A box only in cell 1
                addCodes(*nn, r, layer, commonLayouts[0], Type::FP32, 1, 4, channels, [&, yolo = channels == 7](int, int x, int c) {
                    return yolo && c >= 4 && (x != 1 || !hasBox) ? 4 : 8;
                });
            nn->transformation = dai::ImgTransformation(32, 8);
            auto p = optionsOf(TLBR, 2, 0.5f, 1);
            p.nKeypoints = 2, p.keypointLabelNames = {"only one name"}, p.decodeSegmentation = wantMasks, p.decodeKeypoints = !wantMasks;
            change(*nn, p);
            try {
                return Parser(with(p))(nn);
            } catch(const std::runtime_error&) {
                return nullptr;
            }
        };
        CAPTURE(name);
        const auto withMasks = run(true, true), withPoints = run(false, true), empty = run(true, false);
        CHECK((withMasks && withMasks->getMaskData()) == masks);
        if(masks) CHECK(cv::countNonZero(*withMasks->getCvSegmentationMask() == 0) == 16 * 8);
        CHECK((withPoints && !withPoints->detections.at(0).getKeypoints().empty()) == points);
        if(points) CHECK(withPoints->detections[0].getKeypoints()[0].labelName.empty());  // Two points and one name
        REQUIRE(empty);                                                                   // Without a box nobody needs the layers
        CHECK(empty->getMaskData() == std::vector<uint8_t>(32 * 8, 255));
    }
}

static double pixelIou(const Box& a, const Box& b) {
    const double w = std::min(a.x + a.w, b.x + b.w) - std::max(a.x, b.x), h = std::min(a.y + a.h, b.y + b.h) - std::max(a.y, b.y);
    const double both = std::max(w, 0.) * std::max(h, 0.);
    return both / (a.w * a.h + b.w * b.h - both);
}
TEST_CASE("a box stays exactly when no better box that stays has the IoU limit or more with it") {
    Rand r(1);
    Parser parse([](auto& node) {
        with(optionsOf(TLBR, 1, 0, 1))(node);
        node.inputConfig.setWaitForMessage(true);
    });
    for(int n = 0; n < 200; ++n) {
        // The IoU of whole boxes is one division of two whole numbers: equal to 1, 1/2 or 1/4 in float32 when it is equal
        const float limit = std::array{1.f, 0.5f, 0.25f, static_cast<float>(r.real(0.05, 0.95))}[n % 4];
        const int count = r.integer(1, 80);
        std::vector<Box> boxes;
        const auto nn = std::make_shared<dai::NNData>();
        Tensor layer(*nn, "a_yolo", commonLayouts[0], Type::FP32, 1, count, 6, [] { return 0; }, 0);
        for(int i = 0; i < count; ++i) {  // Each box in its own cell of 8 px
            boxes.push_back({static_cast<float>(r.integer(0, 30)),
                             static_cast<float>(r.integer(0, 30)),
                             static_cast<float>(r.integer(1, 10)),
                             static_cast<float>(r.integer(1, 10)),
                             0,
                             0,
                             0,
                             0,
                             i,
                             0,
                             true});
            boxes[i].score = static_cast<float>(1 + i * 37 % 83) / 83;  // Each score is different
            const auto t = encode(TLBR, boxes[i], 8);
            for(int c = 0; c < 6; ++c) layer.set(0, i, c, c < 4 ? t[c] : boxes[i].score);
        }
        nn->transformation = dai::ImgTransformation(40, 40);
        const auto config = std::make_shared<dai::DetectionParserConfig>();
        config->setIouThreshold(limit);
        parse.node->inputConfig.send(config);
        const auto out = parse(nn);
        std::sort(boxes.begin(), boxes.end(), [](auto& a, auto& b) { return a.score > b.score; });
        std::vector<Box> kept;
        for(const auto& b : boxes)
            if(std::none_of(kept.begin(), kept.end(), [&](auto& k) { return float(pixelIou(k, b)) >= limit; })) kept.push_back(b);
        CAPTURE(n, count, limit);
        REQUIRE(out->detections.size() == kept.size());
        for(size_t i = 0; i < kept.size(); ++i) CHECK_THAT(out->detections[i].confidence, WithinAbs(kept[i].score, 1e-6));
    }
}

TEST_CASE("a Mobilenet-SSD list gives its rows up to the end mark, with the scores that reach the threshold") {
    Rand r(seeds(20));
    auto nn = std::make_shared<dai::NNData>();
    const int rows = r.integer(1, 12), end = r.integer(0, rows);
    Tensor t(*nn, "out", commonLayouts[0], GENERATE(Type::FP32, Type::FP16), rows, 7, 1, [] { return 0; }, 0);
    std::vector<std::array<float, 7>> expected;
    for(int i = 0; i < rows; ++i) {
        std::array<float, 7> v{i == end ? -1.f : 0.f, static_cast<float>(r.integer(0, 3))};
        for(int c = 2; c < 7; ++c) v[c] = r.integer(0, 256) / 256.f;  // Exact in FP16, sometimes equal to the threshold
        for(int c = 0; c < 7; ++c) t.set(i, c, 0, v[c]);
        if(i < end && v[2] >= 0.5f) expected.push_back(v);
    }
    nn->transformation = dai::ImgTransformation(300, 200);
    Head head;
    head.parser = "SSD";
    head.metadata.confThreshold = 0.5;
    head.metadata.classes = std::vector<std::string>{"zero", "one", "two", "three"};
    const auto out = Parser(head)(nn);
    REQUIRE(out->detections.size() == expected.size());
    for(size_t i = 0; i < expected.size(); ++i) {
        const auto& d = out->detections[i];
        CHECK(std::array<float, 7>{0, float(d.label), d.confidence, d.xmin, d.ymin, d.xmax, d.ymax} == expected[i]);
    }
}

TEST_CASE("a parser skips messages that it cannot use, and needs the size of the picture one time") {
    const int source = GENERATE(0, 1, 2, 3);  // Of the size: only a message, the user, a network input with one dimension, two network inputs
    Parser parse([&](auto& node) {
        node.setNNFamily(DetectionNetworkType::MOBILENET);
        dai::TensorInfo input;
        input.dims.assign(source, 64), input.numDimensions = source;
        if(source == 1) node.setInputImageSize({300, 200});
        if(source == 2) input.dims.pop_back(), input.numDimensions = 1;
        if(source > 1) node.properties.networkInputs["one"] = input;
        if(source > 2) node.properties.networkInputs["two"] = input;
    });
    parse.in->send(numbered(0));  // Not the output of a network
    for(int n = 1; n < 5; ++n) {
        auto nn = std::make_shared<dai::NNData>();
        Tensor list(*nn, "list", commonLayouts[0], Type::FP32, 1, 7, 1, [] { return 0; }, 0);
        const Tensor other(*nn, "other", commonLayouts[0], Type::FP32, 1, 7, 1, [] { return 0; }, 0);
        for(int c = 0; c < 7; ++c) list.set(0, c, 0, std::array{0.f, 1.f, 0.9f, 0.1f, 0.2f, 0.5f, 0.6f}[c]);
        if(n == 2) nn->transformation = dai::ImgTransformation(300, 200);
        nn->setSequenceNum(n);
        parse.in->send(nn);
    }
    for(int n = source % 2 ? 1 : 2; n < 5; ++n) {
        CAPTURE(source, n);
        const auto got = parse.next();
        CHECK(got->getSequenceNum() == n);
        REQUIRE(got->detections.size() == 1);
        CHECK((got->detections[0].label == 1 && got->detections[0].ymax == 0.6f));
        CHECK(got->transformation.has_value() == (n == 2));
    }
}
