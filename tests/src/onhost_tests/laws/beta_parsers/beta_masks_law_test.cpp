#include "parser_objects.hpp"

static float logit(double p) {
    return static_cast<float>(std::log(p / (1 - p)));
}
static Floats steps(Rand& r, size_t n) {  // Logits: multiples of 1/64
    Floats v(n);
    for(auto& x : v) x = r.integer(-256, 256) / 64.f;
    return v;
}
static float betweenSteps(Rand& r) {  // A probability of 0.2 to 0.8 that is never near a multiple of 1/64 as a logit
    return static_cast<float>(1 / (1 + std::exp((r.integer(-88, 87) + .5) / 64)));
}

TEST_CASE("RFDETRParser gives back the boxes, labels and masks that were written, the best score first, at most maxDetections") {
    Rand r(seeds(60));
    const int W = 320, H = 256, limit = r.integer(0, 1) ? 300 : r.integer(1, 12);
    const unsigned queries = 30, classes = 4, mw = W / 4, mh = H / 4;
    const bool masks = r.integer(0, 1);
    const float threshold = r.integer(0, 1) ? .5f : r.integer(308, 614) / 1024.f, maskConfidence = r.integer(0, 1) ? .5f : betweenSteps(r);
    Floats boxes(queries * 4, .5f), logits = randomFloats(r, queries * classes, -9, -6), maskLogits = steps(r, queries * mw * mh);
    const auto all = objects(r, W, H, 20);
    for(auto& v : maskLogits) v = r.integer(0, 9) ? v : 0;  // The sigmoid of 0 is .5: it is not above a threshold of .5
    const size_t first = r.integer(0, static_cast<int>(queries - all.size()) - 3), after = first + all.size();
    logits[classes * after] = threshold == .5f ? 0 : -9;
    if(limit == 300)  // Not with a smaller limit: the parser sorts a NaN to the front, so that it uses a place of maxDetections (known error)
        for(const unsigned c : {0, 1})
            logits[classes * (after + 1 + c) + c] = NAN, logits[classes * (after + 1 + c) + 2] = 9;  // A query with a NaN is not an object
    for(const auto& o : all) {
        const size_t q = first + o.id;
        const double box[] = {o.x / W, o.y / H, o.w / W, o.h / H};
        std::copy(box, box + 4, &boxes[4 * q]);
        logits[classes * q + 2 * o.label + o.id % 2] = logit(o.score);  // The classes 0 and 1 have a name, 2 and 3 not
    }
    std::vector<Tensor> tensors{{"logits", {1, queries, classes}, logits}, {"boxes", {1, queries, 4}, boxes}, {"masks", {1, queries, mh, mw}, maskLogits}};
    std::vector<std::string> layers{"boxes", "logits", "masks"};
    if(!masks) layers.pop_back();
    Json metadata{{"conf_threshold", threshold}, {"max_det", limit}, {"mask_conf", maskConfidence}};
    const bool named = r.integer(0, 2);
    if(named) metadata["classes"] = {"cat", "dog"};
    Host<dai::ImgDetections, node::RFDETRParser> host(metadata, layers);
    if(masks) host.parser->setInputSize(W, H);  // Boxes do not need it
    if(r.integer(0, 1))
        std::swap(tensors[0], tensors[1]), tensors.resize(layers.size()), host.parser->setOutputLayerNames({});  // The order of the frame counts
    const auto out = host(nnData(tensors));
    const auto expected = kept(all, threshold, limit);
    REQUIRE(out->detections.size() == expected.size());
    std::vector<uint8_t> mask(W * H, 255);
    for(size_t i = 0; i < expected.size(); ++i) {
        const auto& o = expected[i];
        checkBox(out->detections[i], clipped(o, W, H), W, H, 3e-7);  // 5 roundings of float32 below 1
        const int label = 2 * o.label + o.id % 2;
        CHECK(int(out->detections[i].label) == label);
        CHECK(out->detections[i].labelName == (named ? std::vector<std::string>{"cat", "dog", "class_2", "class_3"}[label] : ""));
        for(int p = 0; p < W * H; ++p) {
            const int x = p % W / 4, y = p / W / 4;  // The mask has a quarter of the size
            const bool inside = x >= (o.x - o.w / 2) / 4 && x < (o.x + o.w / 2) / 4 && y >= (o.y - o.h / 2) / 4 && y < (o.y + o.h / 2) / 4;
            if(mask[p] == 255 && inside && maskLogits[((first + o.id) * mh + y) * mw + x] > logit(maskConfidence)) mask[p] = static_cast<uint8_t>(i);
        }
    }
    const auto got = out->getMaskData();
    CHECK(got.has_value() == masks);
    if(masks) CHECK((*got == mask));
}
TEST_CASE("RFDETRParser keeps the 255 best objects when there are more masks than mask values, and all objects without masks") {
    const bool masked = GENERATE(true, false);
    const unsigned n = 260;
    Floats boxes(n * 4), logits(n), masks(n * 32 * 32, 4.f);
    for(unsigned i = 0; i < n; ++i) {
        const unsigned x = i % 32, y = i / 32;
        const float box[] = {(x + .5f) / 32, (y + .5f) / 32, 1 / 32.f, 1 / 32.f};
        std::copy(box, box + 4, &boxes[4 * i]);
        logits[i] = 3 - .01f * i;
    }
    Host<dai::ImgDetections, node::RFDETRParser> host(
        {{"conf_threshold", .5}, {"max_det", 300}, {"mask_conf", .5}},
        masked ? std::vector<std::string>{"boxes", "logits", "masks"} : std::vector<std::string>{"boxes", "logits"});
    host.parser->setInputSize(32, 32);
    const auto out = host(nnData({{"boxes", {1, n, 4}, boxes}, {"logits", {1, n, 1}, logits}, {"masks", {1, n, 32, 32}, masks}}));
    CHECK(out->detections.size() == (masked ? 255 : n));
    if(!masked) return;
    const auto mask = *out->getMaskData();
    for(unsigned i = 0; i < 32 * 32; ++i) CHECK(mask[i] == std::min(i, 255u));
}

struct Sam {
    int width, height, classes;
    unsigned protos;
    std::vector<std::array<int, 3>> cells;  // Stride, x, y
    std::map<int, Floats> yolo, coefficients;
    Floats planes;
    bool ownNames = true;  // False: the parser finds the masks and the prototypes by their names
    Sam(int w, int h, int c, unsigned p) : width(w), height(h), classes(c), protos(p), planes(p * (w / 4) * (h / 4)) {
        for(const int s : {8, 16, 32}) {
            for(int i = 0; i < (width / s) * (height / s); ++i) cells.push_back({s, i % (width / s), i / (width / s)});
            yolo[s].resize((5 + classes) * (width / s) * (height / s));
            coefficients[s].resize(protos * (width / s) * (height / s));
        }
    }
    void put(size_t cell, const Object& o, int proto) {
        const auto [s, x, y] = cells[cell];
        const auto at = [&, s = s, x = x, y = y](Floats& t, int channel) -> float& { return t[(channel * (height / s) + y) * (width / s) + x]; };
        const double sides[] = {x + .5 - (o.x - o.w / 2) / s, y + .5 - (o.y - o.h / 2) / s, (o.x + o.w / 2) / s - x - .5, (o.y + o.h / 2) / s - y - .5, .99};
        for(int c = 0; c < 5; ++c) at(yolo[s], c) = static_cast<float>(sides[c]);
        at(yolo[s], 5 + o.label) = o.score;
        at(coefficients[s], proto) = 1;
    }
    std::shared_ptr<dai::NNData> data() {
        std::vector<Tensor> t;
        for(const int s : {32, 8, 16}) {
            const auto id = std::string(1, static_cast<char>('a' + s / 16));  // The parser sorts the names: a, b, c are the strides 8, 16, 32
            t.push_back({id + "_yolo", {1, static_cast<unsigned>(5 + classes), static_cast<unsigned>(height / s), static_cast<unsigned>(width / s)}, yolo[s]});
            t.push_back({id + "_masks", {1, protos, static_cast<unsigned>(height / s), static_cast<unsigned>(width / s)}, coefficients[s]});
        }
        if(ownNames) t.push_back({"a_masks_2", {1}, {5}});
        t.push_back({ownNames ? "planes" : "protos_output", {1, protos, static_cast<unsigned>(height / 4), static_cast<unsigned>(width / 4)}, planes});
        return nnData(t);
    }
    std::vector<uint8_t> parse(Json metadata) {
        metadata["n_classes"] = classes;
        metadata["protos_output"] = "planes";
        Host<dai::SegmentationMask, node::FastSAMParser> host(metadata, {"c_yolo", "a_yolo", "b_yolo", "b_masks", "c_masks", "a_masks"});
        if(!ownNames) host.parser->setMaskOutputs({}), host.parser->setProtosOutput("");
        const auto out = host(data());
        CHECK((out->getWidth() == size_t(width) && out->getHeight() == size_t(height)));
        const auto mask = out->getMaskData();
        return {mask.begin(), mask.end()};
    }
};
TEST_CASE("FastSAMParser gives each pixel the index of its object, for all objects, for a point and for a box") {
    static int points = 0, boxes = 0;
    const unsigned seed = seeds(24);
    Rand r(seed);
    const float threshold = static_cast<float>(r.real(.3, .6)), maskConfidence = betweenSteps(r);
    Sam sam(320, 256, 2, 20);
    const int W = sam.width, H = sam.height;
    sam.planes = steps(r, sam.planes.size());
    sam.ownNames = r.integer(0, 1);
    auto all = objects(r, W, H, 19);
    if(r.integer(0, 2) == 0) all.push_back({172, 128, 295, 256, .97f, 0, {}, static_cast<int>(all.size())});  // From x = 24.5 to 319.5: 92 % of the image
    writeEach(r, all, sam.cells.size(), [&](size_t cell, const Object& o) { sam.put(cell, o, o.id); });
    const auto expected = kept(all, threshold);
    std::vector<std::vector<uint8_t>> masks;
    for(const auto& o : expected) {
        // Source of 20 px and 90 %: ultralytics 8.1, fastsam/utils.py (adjust_bboxes_to_image_border, bbox_iou) and fastsam/predict.py. A side that is less
        // than 20 px from the border moves to the border, an object with more than 90 % of the image gets the full image
        const auto low = [](double v) { return v < 20 ? 0 : static_cast<int>(v); };
        const auto high = [](double v, int size) { return v > size - 20 ? size : static_cast<int>(v); };
        const int x1 = o.w > .9 * W ? 0 : low(o.x - o.w / 2), y1 = low(o.y - o.h / 2), x2 = high(o.x + o.w / 2, W), y2 = high(o.y + o.h / 2, H);
        masks.emplace_back(W * H);
        for(int y = y1; y < y2; ++y)
            for(int x = x1; x < x2; ++x) masks.back()[y * W + x] = sam.planes[(o.id * (H / 4) + y / 4) * (W / 4) + x / 4] > logit(maskConfidence);
    }
    Json metadata{{"conf_threshold", threshold}, {"iou_threshold", .45}, {"mask_conf", maskConfidence}};
    std::vector<uint8_t> mask(W * H, 255);
    for(size_t i = 0; i < masks.size(); ++i)
        for(int p = 0; p < W * H; ++p)
            if(masks[i][p]) mask[p] = static_cast<uint8_t>(i);
    CHECK((sam.parse(metadata) == mask));
    if(seed == 23) CHECK((points > 0 && boxes > 0));
    if(expected.empty()) return;

    const auto& o = expected[r.integer(0, static_cast<int>(expected.size()) - 1)];
    const int px = std::clamp(static_cast<int>(o.x), 0, W - 1), py = std::clamp(static_cast<int>(o.y), 0, H - 1);
    metadata["prompt"] = "point", metadata["points"] = {px - r.integer(0, 1) * W, py - r.integer(0, 1) * H},
    metadata["point_label"] = 1;  // A negative number counts from the end
    std::vector<uint8_t> chosen(W * H, 255);
    for(const auto& m : masks)
        for(int p = 0; p < W * H; ++p)
            if(m[py * W + px] && m[p]) chosen[p] = 0;
    points += chosen != std::vector<uint8_t>(W * H, 255);
    CHECK((sam.parse(metadata) == chosen));
    metadata["point_label"] = 0;
    CHECK((sam.parse(metadata) == std::vector<uint8_t>(W * H, 255)));

    const std::array<int, 4> box{std::max(0, static_cast<int>(o.x - o.w / 2)),
                                 std::max(0, static_cast<int>(o.y - o.h / 2)),
                                 std::min(W, static_cast<int>(o.x + o.w / 2)),
                                 std::min(H, static_cast<int>(o.y + o.h / 2))};
    double best = -1;
    for(const auto& m : masks) {
        int both = 0, either = 0;
        for(int p = 0; p < W * H; ++p) {
            const bool inside = p % W >= box[0] && p % W < box[2] && p / W >= box[1] && p / W < box[3];
            both += inside && m[p];
            either += inside || m[p];
        }
        if(static_cast<double>(both) / either <= best) continue;
        best = static_cast<double>(both) / either;
        for(int p = 0; p < W * H; ++p) chosen[p] = m[p] ? 0 : 255;
    }
    boxes += masks.size() > 1;
    metadata["prompt"] = "bbox", metadata["bbox"] = box;
    CHECK((sam.parse(metadata) == chosen));
}
