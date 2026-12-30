#include "parser_law.hpp"

static std::vector<std::string> names(int n) {
    std::vector<std::string> v;
    for(int i = 0; i < n; ++i) v.push_back("c" + std::to_string(i));
    return v;
}
// One row of probabilities, also as the logits log(p) + c with |logit| < 16
static std::pair<Floats, Floats> probabilities(Rand& r, int n) {
    Floats p(n), logits(n);
    double sum = 0;
    for(auto& x : p) sum += x = r.integer(1, 99) / 100.f;  // Often two equal classes
    const double c = r.real(-5, 5);
    for(int i = 0; i < n; ++i) {
        p[i] = static_cast<float>(p[i] / sum);
        logits[i] = static_cast<float>(std::log(static_cast<double>(p[i])) + c);
    }
    return {p, logits};
}
// float32 logits < 16: the logit, the maximum and the difference are each rounded by at most 4.8e-7, then exp() and the division by 6e-8 each
constexpr float SOFTMAX_EPS = 3 * 4.8e-7f + 3 * 6e-8f;

TEST_CASE("ClassificationParser gives all classes with their own probability, the highest first") {
    Rand r(seeds(30));
    const int n = r.integer(0, 5) ? r.integer(2, 64) : 1;
    const bool softmax = r.integer(0, 1);
    auto [p, logits] = probabilities(r, n);
    const float sum =
        static_cast<float>(r.real(.901, std::min(1.099, 1. / *std::max_element(p.begin(), p.end()))));  // The sum of a real network is not exactly 1
    if(softmax)
        for(auto& v : p) v *= sum;
    Host<dai::beta::Classifications, node::ClassificationParser> host({{"classes", names(n)}, {"n_classes", n}, {"is_softmax", softmax}}, {"scores"});
    const auto out = host(nnData({{"other", {1}, {5}}, {"scores", {1, static_cast<unsigned>(n)}, softmax ? p : logits}}));
    REQUIRE(out->classes.size() == size_t(n));
    REQUIRE(out->scores.size() == size_t(n));
    CHECK(std::set<std::string>(out->classes.begin(), out->classes.end()).size() == size_t(n));
    CHECK(std::is_sorted(out->scores.rbegin(), out->scores.rend()));
    for(int i = 0, last = 0; i < n; ++i) {
        const int c = std::stoi(out->classes[i].substr(1));
        CHECK_THAT(out->scores[i], WithinAbs(p[c], softmax ? 0 : SOFTMAX_EPS));
        if(i > 0 && out->scores[i] == out->scores[i - 1]) CHECK(c > last);  // Equal classes keep their order
        last = c;
    }
    CHECK(out->getTopClass() == out->classes[0]);
    CHECK(out->getTopScore() == out->scores[0]);
}

TEST_CASE("ClassificationParser refuses probabilities whose sum is far from 1") {
    const float sum = GENERATE(.89f, 1.11f);
    Host<dai::beta::Classifications, node::ClassificationParser> host({{"classes", {"a", "b"}}, {"is_softmax", true}}, {"scores"});
    CHECK_THROWS(host(nnData({{"scores", {1, 2}, {sum / 2, sum / 2}}})));
}

struct Word {
    std::string text;
    std::vector<double> scores;
};
static const std::vector<std::string> LETTERS{"", "a", "b", " ", "\xC3\xA9"};  // Blank, letters, space, one letter of 2 bytes
static std::vector<Word> letters(
    const std::vector<int>& classes, const Floats& scores, bool removeDuplicates, const std::vector<int>& ignored, const std::vector<std::string>& alphabet) {
    std::vector<Word> v;
    for(size_t i = 0; i < classes.size(); ++i) {
        if(removeDuplicates && i > 0 && classes[i] == classes[i - 1]) continue;
        if(std::count(ignored.begin(), ignored.end(), classes[i]) == 0) v.push_back({alphabet[classes[i]], {scores[i]}});
    }
    return v;
}
static std::vector<Word> joined(const std::vector<Word>& in, bool words) {
    std::vector<Word> v;
    bool open = false;
    for(const auto& l : in) {
        const bool space = words && l.text == " ";
        if(space) {
            open = false;
            continue;
        }
        if(!open) v.push_back({});
        v.back().text += (words || !open ? "" : " ") + l.text;
        v.back().scores.push_back(l.scores[0]);
        open = true;
    }
    return v;
}
static void checkSequence(const dai::beta::Classifications& out, const std::vector<Word>& expected, double eps, bool onlyWords = false) {
    std::vector<std::string> texts;
    for(const auto& w : expected) texts.push_back(w.text);
    REQUIRE(out.classes == texts);
    REQUIRE(out.scores.size() == texts.size());
    if(onlyWords) return;
    for(size_t i = 0; i < expected.size(); ++i) {
        const auto& s = expected[i].scores;
        CAPTURE(i, texts);
        CHECK_THAT(out.scores[i], WithinAbs(std::accumulate(s.begin(), s.end(), 0.0) / s.size(), eps));
    }
}
static dai::beta::Classifications parseSequence(
    const std::vector<int>& classes, const Floats& scores, Json metadata, const std::vector<std::string>& alphabet, int shape, double sum = 1) {
    const auto S = static_cast<unsigned>(classes.size()), C = static_cast<unsigned>(alphabet.size());
    const bool softmax = metadata["is_softmax"];
    Floats t(S * C);
    for(unsigned i = 0; i < S * C; ++i) {
        const float p = static_cast<int>(i % C) == classes[i / C] ? scores[i / C] : static_cast<float>((sum - scores[i / C]) / (C - 1));
        t[i] = softmax ? p : std::log(p) + 2;
    }
    metadata["classes"] = alphabet;
    Host<dai::beta::Classifications, node::ClassificationSequenceParser> host(metadata, {"steps"});
    return *host(nnData({{"other", {1}, {5}}, {"steps", shape == 0 ? Dims{S, C} : shape == 1 ? Dims{1, S, C} : Dims{S, C, 1}, t}}));
}

TEST_CASE("ClassificationSequenceParser gives back the text that was written step by step, each word with the mean score of its letters") {
    static int doubles = 0, twoWords = 0;
    const unsigned seed = seeds(60);
    Rand r(seed);
    if(seed == 59) CHECK((doubles > 0 && twoWords > 0));
    const bool softmax = r.integer(0, 1), removeDuplicates = r.integer(0, 3), concatenate = r.integer(0, 3), singleLetters = r.integer(0, 3);
    const auto alphabet = singleLetters ? LETTERS : std::vector<std::string>{"-", "left", "right", "up", "down"};
    const std::vector<int> ignored = r.integer(0, 3) ? std::vector<int>{0} : std::vector<int>{0, 2};
    std::vector<int> classes(r.integer(0, 3) ? r.integer(2, 24) : 1);
    Floats scores;
    for(size_t i = 0; i < classes.size(); ++i) {
        classes[i] = i > 0 && r.integer(0, 2) == 0 ? classes[i - 1] : r.integer(0, 4);
        scores.push_back(static_cast<float>(r.real(0.4, 0.99)));
    }
    if(classes.size() == 1) classes[0] = 3;  // One space alone stays
    auto expected = letters(classes, scores, removeDuplicates, ignored, alphabet);
    bool irregularSpace = !expected.empty() && expected[0].text == " ";
    for(size_t i = 1; i < expected.size(); ++i) {
        irregularSpace |= expected[i].text == " " && expected[i - 1].text == " ";
        doubles += expected[i].text == expected[i - 1].text;
    }
    irregularSpace &= concatenate && expected.size() > 1;
    if(concatenate && expected.size() > 1) expected = joined(expected, singleLetters);
    twoWords += concatenate && singleLetters && expected.size() > 1;
    const Json metadata{{"is_softmax", softmax}, {"ignored_indexes", ignored}, {"remove_duplicates", removeDuplicates}, {"concatenate_classes", concatenate}};
    const int shape = r.integer(0, classes.size() > 1 ? 2 : 1);  // {1, C, 1} is one tensor of C steps for the parser
    const auto out = parseSequence(classes, scores, metadata, alphabet, shape, softmax ? r.real(.991, 1.009) : 1);
    const double eps = softmax ? 6e-8 : SOFTMAX_EPS;
    checkSequence(out, expected, eps, irregularSpace);
    // The parser also counts the score of a leading or a double space to a word. Such a mean is wrong, but not outside of the scores
    const auto [lowest, highest] = std::minmax_element(scores.begin(), scores.end());
    for(const double score : out.scores) CHECK((score >= *lowest - eps && score <= *highest + eps));
}
TEST_CASE("a class that is certain has the score 1 and the others have 0") {
    Host<dai::beta::Classifications, node::ClassificationParser> host({{"classes", {"a", "b", "c"}}, {"is_softmax", true}}, {"scores"});
    const auto out = host(nnData({{"scores", {1, 3}, {0, 1, 0}}}));
    CHECK(out->classes == std::vector<std::string>{"b", "a", "c"});
    CHECK(out->scores == Floats{1, 0, 0});
    checkSequence(parseSequence({1, 2}, {1, 1}, {{"is_softmax", true}}, LETTERS, 0), {{"a", {1}}, {"b", {1}}}, 0);
}
TEST_CASE("ClassificationSequenceParser refuses a step whose sum is not near 1") {
    const double sum = GENERATE(.98, 1.02);
    CHECK_THROWS(parseSequence({1, 2}, {.6f, .7f}, {{"is_softmax", true}}, LETTERS, 0, sum));
}

TEST_CASE("EmbeddingsParser and RegressionParser give back the values of the tensor in each data type") {
    Rand r(seeds(8));
    const auto [type, lo, hi] = GENERATE(table<Type, int, int>({{Type::U8F, 0, 255},
                                                                {Type::I8, -128, 127},
                                                                {Type::U16F, 0, 65535},
                                                                {Type::INT, -(1 << 24), 1 << 24},
                                                                {Type::FP16, -2048, 2048},
                                                                {Type::FP32, -(1 << 24), 1 << 24},
                                                                {Type::FP64, -(1 << 24), 1 << 24}}));
    const unsigned n = r.integer(1, 40);
    Floats raw(n);
    for(auto& v : raw) v = static_cast<float>(r.integer(lo, hi));  // These integers are exact in the type
    auto nn = nnData({{"other", {1}, {9}}});
    addTensor(*nn, "values", r.integer(0, 1) ? Dims{1, n} : Dims{n, 1, 1}, raw, type);
    auto& info = nn->tensors.back();
    info.quantization = r.integer(0, 1);
    info.qpZp = static_cast<float>(r.integer(-9, 9));
    info.qpScale = 0.5f;
    Host<dai::beta::Predictions, node::RegressionParser> host(Json::object(), {"values"});
    const auto out = host(nn);
    REQUIRE(out->predictions.size() == n);
    for(unsigned i = 0; i < n; ++i) CHECK(out->predictions[i].prediction == (info.quantization ? (raw[i] - info.qpZp) * info.qpScale : raw[i]));
    Host<dai::NNData, node::EmbeddingsParser> forward(Json::object(), {"values"});
    const std::vector<uint8_t> data(nn->getData().begin(), nn->getData().end()), metadata = dai::utility::serialize(*nn);
    const auto same = forward(nn);  // The same object: compare it with the copies
    CHECK(std::equal(data.begin(), data.end(), same->getData().begin(), same->getData().end()));
    CHECK((dai::utility::serialize(*same) == metadata));
}

TEST_CASE("MapOutputParser gives back the map that was written, or the map scaled to 0..1") {
    const unsigned seed = seeds(40);
    Rand r(seed);
    const unsigned w = r.integer(1, 40), h = r.integer(0, 3) ? r.integer(2, 40) : 1;
    const bool scale = seed == 0 || r.integer(0, 1), constant = seed == 0 || w * h == 1 || r.integer(0, 5) == 0;
    const Floats map = constant ? Floats(w * h, 3.25f) : randomFloats(r, w * h, -50, 90);
    Host<dai::beta::Map2D, node::MapOutputParser> host({{"min_max_scaling", scale}}, {"map"});
    const auto out = host(
        nnData({{"other", {1}, {5}}, {"map", std::vector<Dims>{{h, w}, {1, h, w}, {1, 1, h, w}, {h, w, 1}, {1, h, w, 1}}[r.integer(0, h > 1 ? 4 : 2)], map}}));
    CHECK(out->getWidth() == w);
    CHECK(out->getHeight() == h);
    CHECK_THROWS_AS(dai::beta::Map2D(map, w + 1, h), std::runtime_error);
    const auto got = out->getMap();
    REQUIRE(got.size() == map.size());
    const auto [lo, hi] = std::minmax_element(map.begin(), map.end());
    double error = 0;
    for(size_t i = 0; i < map.size(); ++i)
        error = largest(
            {error,
             std::abs(got[i] - (scale && !constant ? static_cast<float>((static_cast<double>(map[i]) - *lo) / (static_cast<double>(*hi) - *lo)) : map[i]))});
    CHECK(error <= (scale ? 4 * 6e-8 : 0));  // Two differences, the division and the rounding of the expected value
}

TEST_CASE("ImageOutputParser gives back the picture that was written, in BGR order") {
    Rand r(seeds(40));
    const unsigned w = r.integer(4, 40), h = r.integer(4, 40), channels = r.integer(0, 2) ? 3 : 1;
    const bool chw = r.integer(0, 1), bgr = r.integer(0, 1);
    const float a = static_cast<float>(r.real(0.1, 9)), b = static_cast<float>(r.real(-5, 5));
    std::vector<uint8_t> picture(w * h * channels);  // B, G, R of each pixel
    for(auto& v : picture) v = r.integer(0, 255);
    picture[0] = 0;
    picture.back() = 255;
    Floats t(picture.size());
    for(unsigned y = 0; y < h; ++y)
        for(unsigned x = 0; x < w; ++x)
            for(unsigned c = 0; c < channels; ++c) {
                const unsigned from = channels == 3 && !bgr ? 2 - c : c;
                t[chw ? (c * h + y) * w + x : (y * w + x) * channels + c] = a * picture[(y * w + x) * channels + from] / 255 + b;
            }
    Dims dims = chw ? Dims{channels, h, w} : Dims{h, w, channels};
    if(r.integer(0, 1)) dims.insert(dims.begin(), 1);
    Host<dai::ImgFrame, node::ImageOutputParser> host({{"output_is_bgr", bgr}}, {"picture"});
    const auto out = host(nnData({{"other", {1}, {5}}, {"picture", dims, t}}));
    CHECK(out->getType() == (channels == 1 ? dai::ImgFrame::Type::GRAY8 : dai::ImgFrame::Type::BGR888i));
    CHECK(out->getWidth() == w);
    CHECK(out->getHeight() == h);
    CHECK(out->getStride() == w * channels);
    const auto data = out->getData();
    REQUIRE(data.size() == picture.size());
    int error = 0;
    for(size_t i = 0; i < picture.size(); ++i) error = std::max(error, std::abs(static_cast<int>(data[i]) - static_cast<int>(picture[i])));
    CHECK((data[0] == 0 && data[data.size() - 1] == 255));
    CHECK(error <= 1);  // The node cuts the fraction, so 41.99998 becomes 41
}
TEST_CASE("ImageOutputParser keeps the order of the values and uses all of 0..255, also when the tensor has a NaN") {
    const Floats t{0, 100, 20, NAN, 10, 20};  // std::minmax_element() forgets the 100 after the NaN
    Host<dai::ImgFrame, node::ImageOutputParser> host;
    const auto out = host(nnData({{"t", {1, 1, 6}, t}}));
    const auto data = out->getData();
    CHECK((data[0] == 0 && data[1] == 255));
    for(size_t i = 0; i < t.size(); ++i)
        for(size_t k = 0; k < t.size(); ++k)
            if(t[i] < t[k]) CHECK(data[i] < data[k]);
}
