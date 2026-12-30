#include "parser_law.hpp"

struct Skeleton {
    std::vector<std::string> names;
    std::vector<dai::Edge> edges;
};
static Skeleton skeleton(Rand& r, unsigned points) {
    Skeleton s;
    for(unsigned k = 0; k < points; ++k) s.names.push_back("k" + std::to_string(k));
    for(int e = points > 1 ? r.integer(0, 9) : 0; e > 0; --e) {
        const unsigned a = r.integer(0, points - 1);
        s.edges.push_back({a, (a + r.integer(1, points - 1)) % points});  // An edge from a point to itself is not allowed
    }
    return s;
}
struct Point {
    double x, y, z, confidence;
    bool shown;
};
static void checkPoints(const dai::beta::Keypoints& out, const std::vector<Point>& expected, const Skeleton& s) {
    const auto got = out.getKeypoints();
    size_t i = 0;
    for(size_t k = 0; k < expected.size(); ++k) {
        const auto& p = expected[k];
        if(!p.shown) continue;
        REQUIRE(i < got.size());
        CHECK(got[i].labelName == s.names[k]);
        CHECK_THAT(got[i].imageCoordinates.x, WithinAbs(p.x, 1.2e-7));  // 2 roundings of float32 below 1
        CHECK_THAT(got[i].imageCoordinates.y, WithinAbs(p.y, 1.2e-7));
        CHECK_THAT(got[i].imageCoordinates.z, WithinAbs(p.z, 1.2e-7));
        CHECK(got[i++].confidence == float(p.confidence));
    }
    CHECK(i == got.size());
    std::vector<std::pair<std::string, std::string>> edges, gotEdges;
    for(const auto& e : s.edges)
        if(expected[e[0]].shown && expected[e[1]].shown) edges.emplace_back(s.names[e[0]], s.names[e[1]]);
    for(const auto& e : out.getEdges()) gotEdges.emplace_back(got.at(e[0]).labelName, got.at(e[1]).labelName);
    CHECK(gotEdges == edges);
}
static Json metadataOf(const Skeleton& s) {
    return {{"keypoint_labels", s.names}, {"skeleton_edges", s.edges}, {"n_keypoints", s.names.size()}};
}

TEST_CASE("KeypointParser gives back the points that were written, divided by the scale factor and limited to 0..1") {
    Rand r(seeds(40));
    const unsigned n = r.integer(1, 20), coordinates = r.integer(2, 3);
    const double scale = r.integer(0, 1) ? r.real(1, 300) : 1;
    const auto s = skeleton(r, n);
    std::vector<Point> points;
    Floats t;
    for(unsigned k = 0; k < n; ++k) {
        const double p[] = {r.real(-.1, 1.1), r.real(-.1, 1.1), r.real(-.1, 1.1)};
        for(unsigned c = 0; c < coordinates; ++c) t.push_back(static_cast<float>(p[c] * static_cast<float>(scale)));
        points.push_back({std::clamp(p[0], 0., 1.), std::clamp(p[1], 0., 1.), coordinates == 3 ? std::clamp(p[2], 0., 1.) : 0., -1, true});
    }
    auto metadata = metadataOf(s);
    metadata["scale_factor"] = scale;
    Host<dai::beta::Keypoints, node::KeypointParser> host(metadata, {"points"});
    checkPoints(*host(nnData({{"other", {1}, {5}}, {"points", r.integer(0, 1) ? Dims{1, n * coordinates} : Dims{1, n, coordinates}, t}})), points, s);
}

// Heat maps with one peak for each keypoint. All values are multiples of 1/16, so that a peak is often equal to the threshold.
struct Heat {
    unsigned n, w, h;
    Skeleton s;
    float threshold;
    Floats nhwc;
    std::vector<Point> peaks;  // Column and row
    Heat(Rand& r, int maxScore)
        : n(r.integer(1, 20)), w(r.integer(2, 24)), h(r.integer(2, 24)), s(skeleton(r, n)), threshold(r.integer(0, 16) / 16.f), nhwc(n * w * h) {
        for(unsigned k = 0; k < n; ++k) {
            const int score = r.integer(1, maxScore), cell = r.integer(0, 3) ? r.integer(0, w * h - 1) : r.integer(0, 1) * (w * h - 1);
            for(unsigned i = 0; i < w * h; ++i)
                nhwc[i * n + k] = (static_cast<int>(i) == cell ? score : r.integer(-3, static_cast<int>(i) < cell ? score - 1 : score))
                                  / 16.f;  // The first of two equal peaks counts
            const double confidence = std::min(1., score / 16.);
            const auto x = cell % w, y = cell / w;
            peaks.push_back({static_cast<double>(x), static_cast<double>(y), 0, confidence, confidence >= threshold});
        }
    }
};
TEST_CASE("HRNetParser gives back the peak of each heat map that reaches the threshold, for each storage order and data type of the tensor") {
    const unsigned seed = seeds(63);  // Each of the 9 x 7 pairs one time
    Rand r(seed);
    Heat m(r, 18);
    for(auto& p : m.peaks) p.x /= m.w, p.y /= m.h;
    static const std::vector<std::pair<Order, std::string>> orders{{Order::NCHW, "NCHW"},
                                                                   {Order::NHWC, "NHWC"},
                                                                   {Order::NHCW, "NHCW"},
                                                                   {Order::CHW, "CHW"},
                                                                   {Order::HWC, "HWC"},
                                                                   {Order::WHC, "WHC"},
                                                                   {Order::HCW, "HCW"},
                                                                   {Order::WCH, "WCH"},
                                                                   {Order::CWH, "CWH"}};
    const auto& [order, axes] = orders[seed % 9];
    const Type type = std::array<Type, 7>{Type::FP16, Type::FP32, Type::FP64, Type::I8, Type::U8F, Type::U16F, Type::INT}[seed % 7];
    const bool integers = type != Type::FP16 && type != Type::FP32 && type != Type::FP64;
    const std::map<char, size_t> size{{'N', 1}, {'C', m.n}, {'H', m.h}, {'W', m.w}};
    Dims dims;
    for(const char a : axes) dims.push_back(static_cast<unsigned>(size.at(a)));
    Floats stored(m.nhwc.size());
    for(size_t i = 0; i < stored.size(); ++i) {
        const std::map<char, size_t> at{{'N', 0}, {'C', i % m.n}, {'H', i / m.n / m.w}, {'W', i / m.n % m.w}};
        size_t to = 0;
        for(const char a : axes) to = to * size.at(a) + at.at(a);
        stored[to] = integers ? m.nhwc[i] * 16 + 3 : m.nhwc[i];
    }
    CAPTURE(axes, int(type));
    auto nn = nnData({{"other", {1}, {5}}});
    addTensor(*nn, "heat", dims, stored, type, order);
    auto& info = nn->tensors.back();
    info.quantization = integers, info.qpZp = 3, info.qpScale = 1 / 16.f;
    auto metadata = metadataOf(m.s);
    metadata["score_threshold"] = m.threshold;
    Host<dai::beta::Keypoints, node::HRNetParser> host(metadata, {"heat"});
    checkPoints(*host(nn), m.peaks, m.s);
}
static std::shared_ptr<dai::beta::Keypoints> parseSuperAnimal(const Heat& m, double scale) {
    auto metadata = metadataOf(m.s);
    metadata["score_threshold"] = m.threshold;
    metadata["scale_factor"] = scale;
    Host<dai::beta::Keypoints, node::SuperAnimalParser> host(metadata, {"heat"});
    return host(nnData({{"other", {1}, {5}}, {"heat", {1, m.h, m.w, m.n}, m.nhwc}}));
}
TEST_CASE("SuperAnimalParser gives back the centre of the peak of each heat map that reaches the threshold") {
    Rand r(seeds(60));
    Heat m(r, 16);
    for(auto& p : m.peaks) p.x = (p.x + .5) / m.w, p.y = (p.y + .5) / m.h;
    checkPoints(*parseSuperAnimal(m, r.integer(0, 1) ? 256 : 1), m.peaks, m.s);
}

TEST_CASE("MLSDParser gives back the topK best lines above both thresholds, the best score first") {
    static int cut = 0, tooShort = 0, equal = 0;
    const unsigned seed = seeds(30);
    Rand r(seed);
    const unsigned w = r.integer(20, 64), h = r.integer(20, 64), cells = w * h, channels = r.integer(5, 9);
    struct Line {
        float score;
        unsigned cell;
        double p[4];
    };
    std::vector<Line> lines(r.integer(0, 50));
    const float distance = static_cast<float>(r.integer(0, 10));
    const float threshold = lines.size() > 4 ? (68 - r.integer(4, static_cast<int>(lines.size()) - 1)) / 64.f : .5f;  // The score of a line: it does not count
    const int topK = GENERATE(1, 20, 200, 5000);
    Floats heat = randomFloats(r, cells, -.2, .2), t = randomFloats(r, channels * cells, -9, 9);
    std::vector<unsigned> free(cells);
    std::iota(free.begin(), free.end(), 0);
    shuffle(r, free);
    const auto at = [&r](int size) { return r.integer(0, 16 * size) / 16.; };  // Exact in float32, so that the length is on the correct side of the threshold
    for(size_t i = 0; i < lines.size(); ++i) {
        auto& l = lines[i];
        l = {(68 - static_cast<int>(i)) / 64.f, free[i], {at(w), at(h), at(w), at(h)}};
        if(r.integer(0, 9) == 0)
            l.p[0] = r.integer(0, w), l.p[1] = l.p[3] = r.integer(0, h), l.p[2] = l.p[0] + distance;  // The length is equal to the threshold
        heat[l.cell] = l.score;
        for(int c = 0; c < 4; ++c) t[(1 + c) * cells + l.cell] = static_cast<float>(l.p[c] - (c % 2 ? l.cell / w : l.cell % w));
    }
    Host<dai::beta::Lines, node::MLSDParser> host({{"topk_n", topK}, {"score_thr", threshold}, {"dist_thr", distance}}, {"the_tpMap", "the_heat"});
    host.parser->setInputSize(2 * w, 2 * h);  // The map has half the size of the input
    const auto out = host(nnData({{"the_heat", {1, h, w}, heat}, {"the_tpMap", {1, channels, h, w}, t}}));
    cut += static_cast<int>(lines.size()) > topK;
    size_t i = 0;
    for(size_t k = 0; k < std::min(lines.size(), static_cast<size_t>(topK)); ++k) {
        const auto& l = lines[k];
        const double length = std::hypot(l.p[0] - l.p[2], l.p[1] - l.p[3]);
        equal += l.score == threshold;
        tooShort += length <= distance;
        if(l.score <= threshold || length <= distance) continue;
        REQUIRE(i < out->lines.size());
        const auto& g = out->lines[i++];
        CHECK(g.confidence == std::min(1.f, l.score));
        const float got[] = {g.startPoint.x, g.startPoint.y, g.endPoint.x, g.endPoint.y};
        for(int c = 0; c < 4; ++c)
            CHECK_THAT(got[c], WithinAbs(l.p[c] / (c % 2 ? h : w), 4e-7));  // The displacement and the sum are below 64: 2 roundings of 3.8e-6 / 20
    }
    CHECK(i == out->lines.size());
    if(seed == 29 && topK == 5000) CHECK((cut > 0 && tooShort > 0 && equal > 0));
}

TEST_CASE("LaneDetectionParser gives the mean grid position of the softmax for each row, and no point when the last class is the best") {
    static int empty = 0;
    const unsigned seed = seeds(60);
    Rand r(seed);
    const int W = r.integer(200, 900), H = 288, grids = r.integer(2, 30), rows = r.integer(3, 18), lanes = r.integer(1, 6);
    std::vector<int> anchors;
    for(int i = 0; i < rows + r.integer(0, 2); ++i) anchors.push_back(50 + 11 * i + r.integer(0, 9));
    Floats t((grids + 1) * rows * lanes);
    for(auto& v : t) v = r.integer(-6, 6) / 2.f;  // Often two equal classes: the first one counts
    for(int i = r.integer(0, lanes); i < lanes * rows; i += r.integer(1, 2) * lanes) t[grids * rows * lanes + i] = 3.5f;  // One lane has few points
    Host<dai::beta::Clusters, node::LaneDetectionParser> host({{"row_anchors", anchors}, {"griding_num", grids}, {"cls_num_per_lane", rows}}, {"lanes"});
    host.parser->setInputSize(W, H);
    const auto out =
        host(nnData({{"other", {1}, {5}}, {"lanes", {1, static_cast<unsigned>(grids + 1), static_cast<unsigned>(rows), static_cast<unsigned>(lanes)}, t}}));
    REQUIRE(out->clusters.size() == size_t(lanes));
    for(int l = 0; l < lanes; ++l) {
        std::vector<std::array<double, 2>> expected;
        for(int row = rows - 1; row >= 0; --row) {  // The parser starts at the bottom of the image
            const auto at = [&](int g) { return t[(g * rows + row) * lanes + l]; };
            double sum = 0, mean = 0;
            bool last = true;
            for(int g = 0; g < grids; ++g) {
                sum += std::exp(static_cast<double>(at(g))), mean += std::exp(static_cast<double>(at(g))) * (g + 1);
                last &= at(g) < at(grids);
            }
            if(!last)
                expected.push_back({mean / sum * (W - 1) / (grids - 1), static_cast<double>(anchors[row])});  // The grid has grids - 1 steps on the width W - 1
        }
        if(expected.size() < 3) expected.clear(), ++empty;
        CHECK(out->clusters[l].label == l);
        REQUIRE(out->clusters[l].points.size() == expected.size());
        for(size_t i = 0; i < expected.size(); ++i) {
            const auto p = out->clusters[l].points[i];
            CHECK_THAT(p.x * W, WithinAbs(expected[i][0] - 1.5, .501));  // The node cuts to whole pixels and starts at 1
            CHECK_THAT(p.y * H, WithinAbs(expected[i][1] - 1, 1e-3));
        }
    }
    if(seed == 59) CHECK(empty > 0);
}
