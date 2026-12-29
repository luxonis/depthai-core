#include "parser_objects.hpp"

static void checkPoints(const dai::ImgDetection& d, const Object& o, double width, double height, double shift, double eps) {
    const auto k = d.getKeypoints();
    REQUIRE(k.size() == o.points.size());
    for(size_t i = 0; i < k.size(); ++i) {
        CHECK_THAT(k[i].imageCoordinates.x, WithinAbs((o.points[i][0] - shift) / width, eps));
        CHECK_THAT(k[i].imageCoordinates.y, WithinAbs((o.points[i][1] - shift) / height, eps));
        CHECK(k[i].confidence == -1);
    }
}

TEST_CASE("YuNetParser gives back each face once, the best score first") {
    Rand r(seeds(40));
    const auto [W, H] = GENERATE(std::pair(320, 256), std::pair(200, 152));
    const float threshold = 0.5f;
    std::vector<std::array<double, 4>> anchors;  // Centre and size. Source of the table: yunet.py in opencv_zoo and libfacedetection.train
    const std::vector<std::vector<int>> sizes{{10, 16, 24}, {32, 48}, {64, 96}, {128, 192, 256}};
    for(int level = 0, s = 8; level < 4; ++level, s *= 2)
        for(int y = 0; y < H / s; ++y)
            for(int x = 0; x < W / s; ++x)
                for(const double size : sizes[level]) anchors.push_back({(x + .5) * s, (y + .5) * s, size, size});
    const auto n = static_cast<unsigned>(anchors.size());
    Floats loc(n * 14), conf(n * 2), iou = randomFloats(r, n, 0.4, 1.2);
    const auto all = objects(r, W, H, 12);
    writeEach(r, all, n, [&](size_t i, const Object& o) {
        const auto& a = anchors[i];
        conf[2 * i + 1] = static_cast<float>(static_cast<double>(o.score) * o.score / std::min(iou[i], 1.f));
        float* l = &loc[14 * i];
        l[0] = static_cast<float>((o.x - a[0]) / (.1 * a[2])), l[1] = static_cast<float>((o.y - a[1]) / (.1 * a[3])),
        l[2] = static_cast<float>(std::log(o.w / a[2]) / .2), l[3] = static_cast<float>(std::log(o.h / a[3]) / .2);
        for(int k = 0; k < 10; ++k) l[4 + k] = static_cast<float>((o.points[k / 2][k % 2] - a[k % 2]) / (.1 * a[2 + k % 2]));
    });
    Host<dai::ImgDetections, node::YuNetParser> host({{"conf_threshold", threshold}, {"iou_threshold", .45}, {"max_det", 100}, {"classes", {"face"}}},
                                                     {"my_loc", "my_conf", "my_iou"});
    host.parser->setInputSize(W, H);
    const bool named = r.integer(0, 1);
    if(!named) host.parser->setLabelNames({});
    const auto out = host(nnData({{"my_iou", {1, n, 1}, iou}, {"my_loc", {1, n, 14}, loc}, {"my_conf", {1, n, 2}, conf}}));
    const auto expected = kept(all, threshold);
    REQUIRE(out->detections.size() == expected.size());
    for(size_t i = 0; i < expected.size(); ++i) {
        // About 10 roundings of 6e-8 on values below 2
        checkBox(out->detections[i], expected[i], W, H, 2e-6);
        checkPoints(out->detections[i], expected[i], W, H, .5, 1e-7);  // The node cuts the point to a whole pixel
        CHECK((out->detections[i].label == 0 && out->detections[i].labelName == (named ? "face" : "")));
    }
}

TEST_CASE("SCRFDParser gives back each face once, the best score first, at most maxDetections") {
    Rand r(seeds(60));
    // Source of the grid: scrfd.py in insightface, the centres are at (column, row) * stride without an offset
    const int W = 320, H = 256, copies = r.integer(1, 3), limit = r.integer(1, 12);
    const std::vector<int> strides = r.integer(0, 1) ? std::vector<int>{8, 16, 32} : std::vector<int>{32, 8};
    struct Anchor {
        int stride, index;
        double x, y;
    };
    std::vector<Anchor> anchors;
    std::map<int, Floats> score, bbox, kps;
    for(const int s : strides) {
        for(int i = 0; i < (W / s) * (H / s) * copies; ++i) {
            const int x = i / copies % (W / s), y = i / copies / (W / s);
            anchors.push_back({s, i, static_cast<double>(x * s), static_cast<double>(y * s)});
        }
        const size_t n = (W / s) * (H / s) * copies;
        score[s].resize(n), bbox[s].resize(4 * n), kps[s].resize(10 * n);
    }
    const auto all = objects(r, W, H, 20);
    const float threshold = all.empty() ? .5f : all[r.g() % all.size()].score;  // A score that is equal to the threshold counts
    writeEach(r, all, anchors.size(), [&](size_t i, const Object& o) {
        const auto& a = anchors[i];
        score[a.stride][a.index] = o.score;
        const double d[] = {a.x - o.x + o.w / 2, a.y - o.y + o.h / 2, o.x + o.w / 2 - a.x, o.y + o.h / 2 - a.y};
        for(int k = 0; k < 4; ++k) bbox[a.stride][4 * a.index + k] = static_cast<float>(d[k] / a.stride);
        for(int k = 0; k < 10; ++k) kps[a.stride][10 * a.index + k] = static_cast<float>((o.points[k / 2][k % 2] - (k % 2 ? a.y : a.x)) / a.stride);
    });
    std::vector<Tensor> tensors;
    std::vector<std::string> layers;
    for(const int s : strides) {
        const auto n = static_cast<unsigned>(score[s].size());
        const auto id = "_" + std::to_string(s);
        tensors.insert(tensors.end(), {{"kps" + id, {1, n, 10}, kps[s]}, {"score" + id, {1, n, 1}, score[s]}, {"bbox" + id, {1, n, 4}, bbox[s]}});
        for(const auto& name : {"score", "bbox", "kps"}) layers.push_back(name + id);
    }
    Host<dai::ImgDetections, node::SCRFDParser> host({{"conf_threshold", threshold},
                                                      {"iou_threshold", .45},
                                                      {"max_det", limit},
                                                      {"classes", {"face"}},
                                                      {"feat_stride_fpn", strides},
                                                      {"num_anchors", copies > 1 ? copies : r.integer(-1, 1)}},
                                                     layers);
    host.parser->setInputSize(W, H);
    const bool named = r.integer(0, 1);
    if(!named) host.parser->setLabelNames({});
    const auto out = host(nnData(tensors));
    const auto expected = kept(all, std::nextafter(threshold, 0.f), limit);
    REQUIRE(out->detections.size() == expected.size());
    for(size_t i = 0; i < expected.size(); ++i) {
        checkBox(out->detections[i], clipped(expected[i], W, H), W, H, 1e-6);  // Pixels below 640 in float32: 3 roundings of 3e-5 px
        checkPoints(out->detections[i], expected[i], W, H, 0, 1e-6);
        CHECK((out->detections[i].label == 0 && out->detections[i].labelName == (named ? "face" : "")));
    }
}

TEST_CASE("SCRFDParser keeps a face when its IoU with each better face that stays is at most the threshold") {
    static int equal = 0, suppressed = 0;
    const unsigned seed = seeds(80);
    Rand r(seed);
    const float limit = r.integer(0, 4) / 4.f;
    std::vector<Box> boxes(r.integer(1, 9));
    Floats scores(boxes.size()), score(64), sides(4 * 64);
    std::iota(scores.begin(), scores.end(), 8.f);
    shuffle(r, scores);
    for(size_t i = 0; i < boxes.size(); ++i) {  // Small integers: the IoU is often equal to the threshold
        auto& b = boxes[i];
        for(int k = 0; k < 4; ++k) b[k] = r.integer(k / 2, 4);
        score[i] = scores[i] /= 16;
        const size_t column = i % 8, row = i / 8;
        const double x = 8. * column, y = 8. * row, d[] = {x - b[0], y - b[1], b[0] + b[2] - x, b[1] + b[3] - y};
        for(int k = 0; k < 4; ++k) sides[4 * i + k] = static_cast<float>(d[k] / 8);
    }
    Host<dai::ImgDetections, node::SCRFDParser> host(
        {{"conf_threshold", .5}, {"iou_threshold", limit}, {"max_det", 100}, {"feat_stride_fpn", {8}}, {"num_anchors", 1}}, {"score_8", "bbox_8", "kps_8"});
    host.parser->setInputSize(64, 64);
    const auto out = host(nnData({{"score_8", {1, 64, 1}, score}, {"bbox_8", {1, 64, 4}, sides}, {"kps_8", {1, 64, 10}, Floats(640)}}));
    const auto order = best(scores), expected = greedy(boxes, order, limit, 1);  // The last pixel is inside, as in the NumPy code of R-CNN
    equal += expected != greedy(boxes, order, limit - 1e-6, 1), suppressed += expected.size() < boxes.size();
    if(seed == 79) CHECK((equal > 0 && suppressed > 0));
    REQUIRE(out->detections.size() == expected.size());
    for(size_t i = 0; i < expected.size(); ++i) {
        const auto& b = boxes[expected[i]];
        checkBox(out->detections[i], {b[0] + b[2] / 2, b[1] + b[3] / 2, b[2], b[3], scores[expected[i]], 0, {}}, 64, 64, 1e-7);
    }
}

static const int PALM = 192;
// palm_detection_cpu.pbtxt of MediaPipe: strides 8, 16, 16, 16, two anchors for each layer and cell, anchor_offset 0.5
static std::vector<std::array<double, 2>> palmAnchors() {
    std::vector<std::array<double, 2>> v;
    for(const auto [s, each] : {std::pair(8, 2), std::pair(16, 6)})
        for(int i = 0; i < (PALM / s) * (PALM / s) * each; ++i) {
            const int x = i / each % (PALM / s), y = i / each / (PALM / s);
            v.push_back({(x + .5) * s, (y + .5) * s});
        }
    return v;
}
// The angle is in degrees, clockwise from "fingers up"
static void writePalm(Floats& boxes, Floats& scores, size_t i, const Object& o, double angle) {
    const auto a = palmAnchors()[i];
    scores[i] = static_cast<float>(std::log(o.score / (1 - static_cast<double>(o.score))));
    float* b = &boxes[18 * i];
    b[0] = static_cast<float>(o.x - a[0]), b[1] = static_cast<float>(o.y - a[1]), b[2] = static_cast<float>(o.w), b[3] = static_cast<float>(o.h);
    b[4] = static_cast<float>(o.x - a[0]), b[5] = static_cast<float>(o.y - a[1]);  // Wrist, then the middle finger 20 px away
    b[8] = static_cast<float>(b[4] + 20 * std::sin(angle * 3.14159265358979 / 180)),
    b[9] = static_cast<float>(b[5] - 20 * std::cos(angle * 3.14159265358979 / 180));
}
static std::shared_ptr<dai::ImgDetections> parsePalms(
    const Floats& boxes, const Floats& scores, int maxDetections, bool scoresFirst = true, bool named = true) {
    const auto n = static_cast<unsigned>(scores.size());
    Host<dai::ImgDetections, node::MPPalmDetectionParser> host(
        {{"conf_threshold", .5}, {"iou_threshold", .45}, {"max_det", maxDetections}, {"scale", PALM}, {"classes", {"palm"}}}, {"a", "b"});
    if(!named) host.parser->setLabelNames({});
    const Tensor b{"boxes", {1, n, 18}, boxes}, s{"scores", {1, n, 1}, scores};
    return host(nnData(scoresFirst ? std::vector<Tensor>{s, b} : std::vector<Tensor>{b, s}));
}
TEST_CASE("MPPalmDetectionParser gives back each palm once with its angle, the best of overlapping palms first") {
    static int large = 0, suppressed = 0;
    const unsigned seed = seeds(100);
    Rand r(seed);
    const size_t n = palmAnchors().size();
    Floats boxes(n * 18), scores(n, -9.f), confidence;
    std::vector<double> angles;
    std::vector<Box> squares;
    // The 4 corners are cut towards 0 to whole pixels: the centre moves by less than 1 px, a side with a negative and a positive end by less than 2 px in x and
    // in y. So each edge of a square moves by less than cut / 2 + 1
    const double cut = std::sqrt(8), edge = cut / 2 + 1;
    for(int i = r.integer(1, 12); i > 0; --i) {
        const double side = r.integer(0, 5) ? r.real(30, 120) : r.real(200, 250), angle = r.real(-179, 179);  // Also larger than the image
        const Object o{
            r.real(60, 130), r.real(60, 130), side, side, (r.integer(13, 60) * 16 + i + .5f) / 1024, 0, {}};  // All scores are different, none is near .5
        const Box b{o.x - side / 2, o.y - side / 2, side, side};
        const auto uncertain = [&](const Box& a) {  // The cut can move the IoU over the threshold
            const auto over = [&](double e) {
                const auto common = [&](int k) { return std::max(0., std::min(a[k] + a[2], b[k] + side) - std::max(a[k], b[k]) + 2 * e); };
                const double both = common(0) * common(1);
                return both > .45 * (std::pow(a[2] - 2 * e, 2) + std::pow(side - 2 * e, 2) - both);
            };
            return over(edge) != over(-edge);
        };
        if(std::any_of(squares.begin(), squares.end(), uncertain)) continue;
        size_t anchor = r.g() % n;
        while(scores[anchor] != -9) anchor = (anchor + 1) % n;
        writePalm(boxes, scores, anchor, o, angle);
        const bool negative = r.integer(0, 3) == 0;  // A box with a negative side is not a palm
        if(negative) boxes[18 * anchor + r.integer(2, 3)] *= -1;
        if(negative || o.score <= .5f) continue;
        squares.push_back(b), confidence.push_back(o.score), angles.push_back(angle);
    }
    const bool named = r.integer(0, 1);
    const auto out = parsePalms(boxes, scores, 100, r.integer(0, 1), named);
    const auto expected = greedy(squares, best(confidence), .45, 0);
    REQUIRE(out->detections.size() == expected.size());
    suppressed += static_cast<int>(squares.size() - expected.size());
    for(size_t i = 0; i < expected.size(); ++i) {
        const auto& d = out->detections[i];
        const auto b = d.getBoundingBox();
        const auto& square = squares[expected[i]];
        const double side = square[2], shown = std::min<double>(side, PALM);
        CHECK_THAT(b.center.x * PALM, WithinAbs(square[0] + side / 2, 1));
        CHECK_THAT(b.center.y * PALM, WithinAbs(square[1] + side / 2, 1));
        CHECK_THAT(b.size.width * PALM, WithinAbs(shown, cut));
        CHECK_THAT(b.size.height * PALM, WithinAbs(shown, cut));
        CHECK_THAT(std::remainder(b.angle - angles[expected[i]], 360), WithinAbs(0, std::asin(cut / side) * 57.3 + .5));
        CHECK(b.angle == std::round(b.angle));
        CHECK_THAT(d.confidence, WithinAbs(confidence[expected[i]], 2.4e-7));  // The logit, exp(), the sum and the division: 4 roundings of 6e-8
        CHECK((d.label == 0 && d.labelName == (named ? "palm" : "")));
        large += side > PALM;
    }
    if(seed == 99) CHECK((large > 0 && suppressed > 0));
}
TEST_CASE("MPPalmDetectionParser gives the angle in the nearest whole degree") {
    // A square of 50 px that is turned by the angle of a 3-4-5 triangle has its corners at +-5 and +-35 px from the centre: the cut to whole pixels changes
    // nothing
    const auto [turn, degrees] = GENERATE(table<double, float>({{36.87, 37.f}, {53.13, 53.f}, {-36.87, -37.f}, {-53.13, -53.f}}));
    const auto n = static_cast<unsigned>(palmAnchors().size());
    Floats boxes(n * 18), scores(n, -9.f);
    writePalm(boxes, scores, 100, {90.5, 90.5, 50, 50, .9f, 0, {}}, turn);
    const auto b = parsePalms(boxes, scores, 100)->detections.at(0).getBoundingBox();
    CHECK(b.angle == degrees);
    CHECK_THAT(b.size.width * PALM, WithinAbs(50, 1e-5));  // 2 roundings of 3e-8, times 192
}

TEST_CASE("PPTextDetectionParser gives back each text area with its angle, the largest maxDetections areas") {
    static int limited = 0;
    const unsigned seed = seeds(40);
    Rand r(seed);
    const int W = 384, H = 320;
    cv::Mat map(H, W, CV_32F);
    for(int i = 0; i < W * H; ++i) map.ptr<float>()[i] = static_cast<float>(r.real(0, .24));  // Below the mask threshold
    struct Text {
        cv::RotatedRect box;
        float score;
    };
    std::vector<Text> all;
    size_t larges = 0;
    for(int cell = 0; cell < 12; ++cell) {
        if(r.integer(0, 1)) continue;
        const bool large = r.integer(0, 1);  // 1.4 times the area of each small text: the raster cannot change the order
        larges += large;
        const int column = cell % 4, row = cell / 4;
        const Text t{{{static_cast<float>(column * 96 + 48 + r.real(-5, 5)), static_cast<float>(row * 104 + 52 + r.real(-5, 5))},
                      {static_cast<float>(large ? r.real(60, 70) : r.real(50, 60)), static_cast<float>(large ? r.real(30, 40) : r.real(14, 21))},
                      r.integer(0, 2) ? static_cast<float>(r.real(-40, 40)) : 0.f},
                     r.integer(0, 3) ? static_cast<float>(r.real(.6, 1)) : static_cast<float>(r.real(.3, .45))};
        cv::Point2f p[4];
        t.box.points(p);
        cv::fillConvexPoly(map, std::vector<cv::Point>(p, p + 4), cv::Scalar(t.score));
        all.push_back(t);
    }
    std::sort(all.begin(), all.end(), [](const Text& a, const Text& b) { return a.box.size.area() > b.box.size.area(); });
    const size_t limit = larges > 0 && r.integer(0, 1) ? larges : 100;
    if(limit < all.size()) all.resize(limit), ++limited;
    if(seed == 39) CHECK(limited > 0);
    all.erase(std::remove_if(all.begin(), all.end(), [](const Text& t) { return t.score < .5f; }), all.end());
    Host<dai::ImgDetections, node::PPTextDetectionParser> host({{"conf_threshold", .5}, {"mask_threshold", .25}, {"max_det", limit}}, {"unused"});
    const bool nhwc = r.integer(0, 1);
    auto nn = nnData({});
    addTensor(
        *nn, "text", nhwc ? Dims{1, H, W, 1} : Dims{1, 1, H, W}, Floats(map.begin<float>(), map.end<float>()), Type::FP32, nhwc ? Order::NHWC : Order::NCHW);
    nn->transformation = dai::ImgTransformation(W, H);
    const auto out = host(nn);
    REQUIRE(out->detections.size() == all.size());
    for(const auto& t : all) {
        const auto& d = *std::min_element(out->detections.begin(), out->detections.end(), [&](const auto& a, const auto& b) {
            const auto distance = [&](const auto& x) {
                return std::hypot(x.getBoundingBox().center.x * W - t.box.center.x, x.getBoundingBox().center.y * H - t.box.center.y);
            };
            return distance(a) < distance(b);
        });
        const auto b = d.getBoundingBox();
        // The corners are cut to whole pixels: each edge moves by up to (|cos| + |sin|) / 2, and by .5 px when it is drawn. The 3 x 3 dilation adds
        // |cos| + |sin| px on each side. The node makes the box sqrt(2) times larger.
        const double rad = t.box.angle * 3.14159265 / 180, sine = std::abs(std::sin(rad)), cosine = std::abs(std::cos(rad)), grow = 2 * (cosine + sine),
                     edges = grow / 2 + 1;
        CHECK_THAT(b.center.x * W, WithinAbs(t.box.center.x, 1));
        CHECK_THAT(b.center.y * H, WithinAbs(t.box.center.y, 1));
        CHECK_THAT(b.size.width * W / std::sqrt(2), WithinAbs(t.box.size.width + grow, edges));
        CHECK_THAT(b.size.height * H / std::sqrt(2), WithinAbs(t.box.size.height + grow, edges));
        CHECK_THAT(b.angle, WithinAbs(t.box.angle, std::atan(2 / t.box.size.width) * 57.3 + .5));
        // The node takes the mean score of the box after it moves each corner by 2 px in x and in y. With the dilation, one end of each edge is then up to
        // 3 |sin| - |cos| px outside of the text and the other end |sin| + |cos| px inside. Whole pixels (corners and drawn edges, of the text and of the box)
        // add up to 2 px. So the mean of an edge is up to 2 + |sin| - |cos| px outside.
        const double outside = t.box.angle == 0 ? 0 : (2 + sine - cosine) * 2 * (t.box.size.width + t.box.size.height) / t.box.size.area();
        CHECK(d.confidence <= t.score + 1e-5);
        CHECK(d.confidence >= t.score * (1 - outside) - 1e-5);
        const double c = std::abs(std::cos(b.angle * 3.14159265 / 180)), si = std::abs(std::sin(b.angle * 3.14159265 / 180));
        // float32, for each of the two sides: the position (below 512 px) 1.5e-5, the division by the size of the image 2.3e-5, the turn of a corner 1.7e-5
        CHECK_THAT((d.xmax - d.xmin) * W, WithinAbs(b.size.width * W * c + b.size.height * H * si, 1.1e-4));
        CHECK_THAT((d.ymax - d.ymin) * H, WithinAbs(b.size.width * W * si + b.size.height * H * c, 1.1e-4));
    }
}
