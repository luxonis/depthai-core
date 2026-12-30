#include "parser_law.hpp"

static const int W = 144, H = 120, PLACES = 30, LENGTH = 5;
static const unsigned CW = W / 8, CH = H / 8;
struct Peak {
    int place, x, y;  // x and y in the input image
    float score;
    Floats cells, descriptor;  // Of the 3 x 3 cells around the peak (LENGTH planes), and at the peak
};
static double bilinear(const float* p, int h, int w, double x, double y) {  // 0 outside of the picture
    double sum = 0;
    for(int i = 0; i < 4; ++i) {
        const int X = static_cast<int>(std::floor(x)) + i % 2, Y = static_cast<int>(std::floor(y)) + i / 2;
        if(X >= 0 && X < w && Y >= 0 && Y < h) sum += p[Y * w + X] * (1 - std::abs(x - X)) * (1 - std::abs(y - Y));
    }
    return sum;
}
// xfeat.py of accelerated_features: each cell gets the length 1, then the bilinear sample. mostSimilar() makes the length of the sample 1
static Floats sample(const Floats& cells, double x, double y) {
    Floats unit(cells), v;
    for(int i = 0; i < 9 * LENGTH; ++i) {
        double sum = 0;
        for(int c = 0; c < LENGTH; ++c) sum += static_cast<double>(cells[c * 9 + i % 9]) * cells[c * 9 + i % 9];
        unit[i] = static_cast<float>(cells[i] / std::sqrt(sum));
    }
    for(int c = 0; c < LENGTH; ++c) v.push_back(static_cast<float>(bilinear(&unit[c * 9], 3, 3, x, y)));
    return v;
}
// Peaks in places of 3 x 3 cells. The reliability is constant in the place, so that its bilinear sample is exact.
static std::vector<Peak> peaks(Rand& r, int n) {
    std::vector<int> places(PLACES);
    std::iota(places.begin(), places.end(), 0);
    shuffle(r, places);
    std::vector<Peak> v;
    // The bilinear sample of a peak of one pixel is 0.25 to 1 of its value: a factor of 5 between the reliabilities fixes the order of the scores
    float score = 1;
    for(int i = 0; i < n; ++i, score /= 5) {
        const int p = places[i], left = p % 6 * 3, top = p / 6 * 3, x = (left + 1) * 8 + r.integer(0, 7), y = (top + 1) * 8 + r.integer(0, 7);
        Floats cells = randomFloats(r, 9 * LENGTH, -1, 1), length = randomFloats(r, 9, .1, 9);
        for(int k = 0; k < 9 * LENGTH; ++k) cells[k] *= length[k % 9];
        const double column = static_cast<double>(x) * CW / (W - 1) - .5 - left, row = static_cast<double>(y) * CH / (H - 1) - .5 - top;
        v.push_back({p, x, y, score, cells, sample(cells, column, row)});
    }
    shuffle(r, v);
    return v;
}
static std::shared_ptr<dai::NNData> xfeat(const std::vector<Peak>& peaks, int64_t sequence) {
    const size_t cells = CW * CH;
    Floats feats(LENGTH * cells, 1), keypoints(65 * cells), heat(cells);
    std::fill(keypoints.begin() + 64 * cells, keypoints.end(), 9.f);  // Channel 64 means "no keypoint"
    for(const auto& p : peaks) {
        for(int i = 0; i < 9; ++i) {
            const size_t cell = (p.place / 6 * 3 + i / 3) * CW + p.place % 6 * 3 + i % 3;
            for(int c = 0; c < LENGTH; ++c) feats[c * cells + cell] = p.cells[c * 9 + i];
            heat[cell] = p.score;
        }
        keypoints[(p.y % 8 * 8 + p.x % 8) * cells + p.y / 8 * CW + p.x / 8] = 18;
    }
    return nnData({{"my_feats", {1, LENGTH, CH, CW}, feats}, {"my_keypoints", {1, 65, CH, CW}, keypoints}, {"my_heatmaps", {1, 1, CH, CW}, heat}}, sequence);
}
static const Json METADATA{{"original_size", {360, 180}}, {"input_size", {W, H}}};  // 2.5 and 1.5 times larger
static const std::vector<std::string> LAYERS{"my_heatmaps", "my_feats", "my_keypoints"};

static std::vector<Peak> best(std::vector<Peak> v, int limit) {
    std::sort(v.begin(), v.end(), [](const Peak& a, const Peak& b) { return a.score > b.score; });
    if(static_cast<int>(v.size()) > limit) v.resize(limit);
    return v;
}
constexpr double ROUNDING = 1e-4;  // Of the parser in float32. A frame with two values that are nearer has no certain result
static size_t mostSimilar(const Peak& p, const std::vector<Peak>& all, bool& certain) {
    const auto cosine = [&p](const Peak& q) {
        const auto dot = [](const Floats& a, const Floats& b) { return std::inner_product(a.begin(), a.end(), b.begin(), 0.); };
        return dot(p.descriptor, q.descriptor) / std::sqrt(dot(p.descriptor, p.descriptor) * dot(q.descriptor, q.descriptor));
    };
    std::map<double, size_t, std::greater<>> order;
    for(size_t i = 0; i < all.size(); ++i) order[cosine(all[i])] = i;
    const auto first = order.begin();
    if(all.size() > 1) certain &= order.size() == all.size() && first->first - std::next(first)->first > ROUNDING;
    return first->second;
}
static size_t checkPairs(const dai::TrackedFeatures& out, const std::vector<Peak>& reference, const std::vector<Peak>& target) {
    std::vector<std::pair<Peak, Peak>> pairs;
    bool certain = true;
    for(size_t i = 0; i < reference.size() && !target.empty(); ++i) {
        const auto& partner = target[mostSimilar(reference[i], target, certain)];
        if(mostSimilar(partner, reference, certain) == i) pairs.emplace_back(reference[i], partner);
    }
    if(!certain) return 0;
    REQUIRE(out.trackedFeatures.size() == 2 * pairs.size());
    for(size_t i = 0; i < pairs.size(); ++i) {
        const auto &a = out.trackedFeatures[2 * i], &b = out.trackedFeatures[2 * i + 1];
        CHECK((a.id == i && a.age == 0 && b.id == i && b.age == 1));
        CHECK((a.position.x == pairs[i].first.x * 2.5f && a.position.y == pairs[i].first.y * 1.5f));
        CHECK((b.position.x == pairs[i].second.x * 2.5f && b.position.y == pairs[i].second.y * 1.5f));
    }
    return pairs.size();
}
static std::shared_ptr<dai::TrackedFeatures> parseStereo(const std::vector<Peak>& reference, const std::vector<Peak>& target, int limit) {
    auto metadata = METADATA;
    metadata["max_keypoints"] = limit;
    Host<dai::TrackedFeatures, node::XFeatStereoParser> host(metadata, LAYERS);
    host.pipeline.start();
    host.in->send(xfeat(reference, 4));
    host.second->send(xfeat(target, 5));
    auto out = host.get();
    CHECK(out->getSequenceNum() == 4);
    CHECK(out->getTimestamp() == nnData({}, reference.empty() ? 4 : 5)->getTimestamp());
    return out;
}

TEST_CASE("XFeatStereoParser pairs two keypoints when each is the most similar one of the other, at their positions in the original image") {
    static size_t compared = 0;
    const unsigned seed = seeds(12);
    Rand r(seed);
    const auto a = peaks(r, r.integer(1, 10)), b = peaks(r, r.integer(1, 10));
    const int limit = r.integer(0, 1) ? 4096 : r.integer(1, 9);
    compared += checkPairs(*parseStereo(a, b, limit), best(a, limit), best(b, limit));
    if(seed == 11) CHECK(compared > 0);
}
TEST_CASE("the XFeat keypoints are the peaks of the keypoint map, the most reliable first") {
    static size_t points = 0;
    const unsigned seed = seeds(20);
    Rand r(seed);
    const unsigned h = r.integer(3, 5), w = r.integer(3, 5), rows = r.integer(1, 5), columns = r.integer(1, 5), channels = r.integer(64, 65);
    const int height = 8 * h, width = 8 * w, limit = r.integer(0, 1) ? 1000 : r.integer(1, 4);
    auto logits = randomFloats(r, channels * h * w, -4, 4);
    const auto heat = randomFloats(r, rows * columns, .1, 1);
    if(r.integer(0, 1)) logits[0] = 6;                             // The pixel (0, 0) is not a keypoint
    if(r.integer(0, 3) == 0) logits[r.g() % logits.size()] = NAN;  // No peak in and next to this cell
    Floats map(height * width);
    for(int p = 0; p < height * width; ++p) {
        const int x = p % width, y = p / width, cell = y / 8 * w + x / 8;
        double sum = 0;
        for(unsigned c = 0; c < channels; ++c) sum += std::exp(static_cast<double>(logits[c * h * w + cell]));
        map[p] = static_cast<float>(std::exp(static_cast<double>(logits[(y % 8 * 8 + x % 8) * h * w + cell])) / sum);
    }
    std::map<double, int, std::greater<>> expected;
    bool certain = true;
    for(int p = 1; p < height * width; ++p) {
        const int column = p % width, row = p / width;
        bool peak = map[p] > .05f;
        certain &= !(std::abs(map[p] - .05f) < .05 * ROUNDING);
        for(int y = std::max(0, row - 2); y < std::min(height, row + 3); ++y)
            for(int x = std::max(0, column - 2); x < std::min(width, column + 3); ++x) peak &= map[y * width + x] <= map[p];
        const auto at = [&](const Floats& v, int rows, int columns) {  // The corners of the input image are the corners of the map
            return bilinear(
                v.data(), rows, columns, static_cast<double>(column) * columns / (width - 1) - .5, static_cast<double>(row) * rows / (height - 1) - .5);
        };
        if(peak) expected[at(map, height, width) * at(heat, rows, columns)] = p;
    }
    REQUIRE_FALSE(expected.empty());
    for(auto a = expected.begin(), b = std::next(a); b != expected.end(); a = b++) certain &= a->first - b->first > ROUNDING * a->first;
    if(!certain) return;
    Host<dai::TrackedFeatures, node::XFeatStereoParser> host(
        {{"original_size", {2 * width, 3 * height}}, {"input_size", {width, height}}, {"max_keypoints", limit}}, LAYERS);
    // The same frame two times, with a different descriptor at each peak: each keypoint is its own partner
    const auto out = host(nnData({{"my_feats", {1, 6, 4 * h, 4 * w}, randomFloats(r, 6 * 16 * h * w, -1, 1)},
                                  {"my_keypoints", {1, channels, h, w}, logits},
                                  {"my_heatmaps", {1, 1, rows, columns}, heat}}));
    REQUIRE(out->trackedFeatures.size() == 2 * std::min(expected.size(), size_t(limit)));
    auto next = expected.begin();
    for(size_t i = 0; i < out->trackedFeatures.size(); ++i) {
        const auto& position = out->trackedFeatures[i].position;
        const int x = next->second % width * 2, y = next->second / width * 3;
        CHECK((position.x == x && position.y == y));
        if(i % 2) ++next, ++points;
    }
    if(seed == 19) CHECK(points > 0);
}
TEST_CASE("XFeatStereoParser gives no pairs when one image has no keypoint") {
    Rand r(1);
    const auto a = peaks(r, r.integer(1, 10));
    CHECK(parseStereo({}, a, 100)->trackedFeatures.empty());
    CHECK(parseStereo(a, {}, 100)->trackedFeatures.empty());
}
TEST_CASE("XFeatMonoParser pairs each frame with the last frame after setTrigger()") {
    static size_t compared = 0;
    const unsigned seed = seeds(10);
    Rand r(seed);
    Host<dai::TrackedFeatures, node::XFeatMonoParser> host(METADATA, LAYERS);
    std::optional<std::vector<Peak>> reference;
    bool trigger = false;
    for(int frame = 0; frame < 8; ++frame) {
        if(r.integer(0, 1)) host.parser->setTrigger(), trigger = true;
        const auto now = peaks(r, r.integer(1, 10));
        compared += checkPairs(*host(xfeat(now, frame)), reference ? best(*reference, 99) : std::vector<Peak>{}, best(now, 99));
        if(trigger) reference = now, trigger = false;
        CHECK(host(xfeat({}, frame))->trackedFeatures.empty());  // The node reads the trigger after it sends the message: wait for it
    }
    if(seed == 9) CHECK(compared > 0);
}
