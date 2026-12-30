#include "tensors.hpp"

struct ParserRun {  // One host SegmentationParser with the settings of an archive head. Without a threshold in the head it takes one config for each tensor
    HostPipeline p;
    std::shared_ptr<dai::node::SegmentationParser> node = p.create<dai::node::SegmentationParser>();
    std::shared_ptr<dai::InputQueue> in;
    std::shared_ptr<dai::MessageQueue> out;
    std::vector<std::string> names;

    ParserRun(bool background, bool oneLayer, int labels, std::optional<double> threshold = std::nullopt) {
        for(int c = 0; c < labels; ++c) names.push_back("class " + std::to_string(c));
        dai::nn_archive::v1::Head head;
        head.parser = "SegmentationParser";
        head.outputs = std::vector<std::string>{"seg"};
        head.metadata.classes = names;
        head.metadata.backgroundClass = background;
        head.metadata.extraParams["classes_in_one_layer"] = oneLayer;
        head.metadata.confThreshold = threshold;
        node->setNNArchiveHead(head);
        node->setRunOnHost(true);
        node->inputConfig.setWaitForMessage(!threshold);
        in = node->input.createInputQueue();
        out = node->out.createOutputQueue();
        p.start();
    }
    std::shared_ptr<dai::SegmentationMask> operator()(const std::shared_ptr<dai::NNData>& nn, float threshold, int step) {
        auto config = std::make_shared<dai::SegmentationParserConfig>();
        config->setConfidenceThreshold(threshold);
        config->setStepSize(step);
        if(node->inputConfig.getWaitForMessage()) node->inputConfig.send(config);
        in->send(nn);
        bool timedOut = false;
        auto mask = out->get<dai::SegmentationMask>(std::chrono::seconds(10), timedOut);
        REQUIRE(mask != nullptr);
        return mask;
    }
};
struct Codes {  // The stored numbers of a type: score = (code * unit - zero point) * scale
    Type type;
    int lowest, highest;
    double unit;
};
const Codes FP32{Type::FP32, -1024, 1024, 1. / 256}, FP64{Type::FP64, -1024, 1024, 1. / 256}, FP16{Type::FP16, -1024, 1024, 1. / 256};  // Exact in FP16
const Codes INT{Type::INT, -1000, 100000, 1}, I8{Type::I8, -128, 127, 1}, U8{Type::U8F, 0, 255, 1}, U16{Type::U16F, 0, 65535, 1};

// The answer comes first. The written class has the highest score, "nothing" (255) has all scores below the limit or the background class as the highest
static std::shared_ptr<dai::NNData> encode(
    Rand& r, const cv::Mat& answer, const Layout& layout, const Codes& t, int classes, bool background, bool noThreshold, int limit, float scale, float zero) {
    auto nn = std::make_shared<dai::NNData>();
    const Tensor decoy(*nn, "decoy", layout, Type::U8F, 3, 5, 7, [] { return 0; }, 1);
    Tensor seg(*nn, "seg", layout, t.type, answer.rows, answer.cols, classes, [&] { return r.integer(0, 3); }, t.highest * t.unit);
    auto& info = nn->tensors.back();
    info.quantization = true;
    info.qpScale = scale;
    info.qpZp = zero;
    nn->transformation = dai::ImgTransformation(answer.cols, answer.rows);
    nn->setSequenceNum(r.integer(0, 1000));
    for(int y = 0; y < answer.rows; ++y) {
        for(int x = 0; x < answer.cols; ++x) {
            const int a = answer.at<uint8_t>(y, x);
            const bool nothing = a == 255 && !(background && (noThreshold || r.integer(0, 1)));
            // 2 codes from the limit: the product cuts limit / scale + zero to a whole code
            const int best = nothing ? limit - 2 : noThreshold ? r.integer(t.lowest + 1, t.highest) : r.integer(limit + 2, t.highest);
            const int winner = a == 255 ? 0 : a;
            for(int c = 0; c < classes; ++c)
                seg.set(y, x, c, (nothing ? r.integer(t.lowest, best) : c == winner ? best : r.integer(t.lowest, best - 1)) * t.unit);
        }
    }
    return nn;
}
static cv::Mat randomAnswer(Rand& r, int w, int h, int classes, bool background, bool noThreshold) {
    cv::Mat m(h, w, CV_8U);
    for(auto& a : cv::Mat_<uint8_t>(m)) {
        a = background ? r.integer(0, classes - 1) : r.integer(noThreshold ? 0 : -1, classes - 1);
        if(background && a == 0) a = 255;
    }
    return m;
}
static cv::Mat everyNth(const cv::Mat& answer, int step) {
    cv::Mat m(answer.rows / step, answer.cols / step, CV_8U);
    for(int y = 0; y < m.rows; ++y)
        for(int x = 0; x < m.cols; ++x) m.at<uint8_t>(y, x) = answer.at<uint8_t>(y * step, x * step);
    return m;
}
static void checkMask(dai::SegmentationMask& mask, const cv::Mat& expected) {
    REQUIRE(mask.getWidth() == size_t(expected.cols));
    REQUIRE(mask.getHeight() == size_t(expected.rows));
    CHECK(cv::countNonZero(mask.getCvMask() != expected) == 0);
}

TEST_CASE("each mask pixel is the class that was written into the tensor") {
    const auto [classes, background] = GENERATE(table<int, bool>({{1, false}, {2, false}, {21, false}, {255, false}, {2, true}, {21, true}}));
    Rand r(classes);
    ParserRun parse(background, false, classes);
    int nothing = 0, defaults = 0;
    for(int n = 0; n < 60; ++n) {
        const Codes t = std::array{FP32, FP64, FP16, INT, I8, U8, U16}[n % 7];
        const Layout layout = n % 5 == 4 ? Layout{Order::NHCW, "NHCW"} : commonLayouts[n % 5];
        const bool isFloat = t.unit < 1;
        const bool byDefault = r.integer(0, 1);
        const bool noThreshold = byDefault && classes > 1;  // One score map has the documented default limit 0
        const float scale = isFloat ? 1.f : std::ldexp(1.f, -r.integer(0, 7));
        const int zero = isFloat ? 0 : r.integer(t.type == Type::I8 ? -100 : 3, 100);
        const int limit = byDefault ? zero : r.integer(zero, 110);
        const int step = r.integer(1, 4), w = r.integer(step, 40), h = r.integer(step, 40);
        CAPTURE(n, layout.letters, t.type, byDefault, step, w, h, limit, scale, zero);
        const cv::Mat answer = randomAnswer(r, w, h, classes, background, noThreshold);
        auto nn = encode(r, answer, layout, t, classes, background, noThreshold, limit, scale, zero);
        if(n % 6 == 0) nn->transformation.reset();
        auto mask = parse(nn, byDefault ? -1.f : static_cast<float>((limit * t.unit - zero) * scale), step);
        checkMask(*mask, everyNth(answer, step));
        CHECK(mask->getLabels() == parse.names);
        CHECK(mask->getSequenceNum() == nn->getSequenceNum());
        REQUIRE(mask->transformation.has_value() == nn->transformation.has_value());
        if(mask->transformation) {
            CHECK(mask->transformation->getSize() == std::pair<size_t, size_t>(w / step, h / step));
            const auto corner = mask->transformation->invTransformPoint({1, 1});
            CHECK(dist(corner, dai::Point2f(step, step)) < 1e-6);
        }
        nothing += cv::countNonZero(answer == 255), defaults += byDefault;
    }
    CHECK((nothing > 0 && defaults > 0));
}

TEST_CASE("the initial config is valid until a message comes, and the last message stays valid") {
    Rand r(1);
    ParserRun parse(false, false, 3, 0.25);
    const auto next = [&](const cv::Mat& answer, int limit) { return parse(encode(r, answer, commonLayouts[0], FP32, 3, false, false, limit, 1, 0), 0, 0); };
    const auto check = [&](int limit, int step) {  // The scores of "nothing" are directly below the limit, thus a lower limit gives another mask
        const cv::Mat answer = randomAnswer(r, 24, 16, 3, false, false);
        checkMask(*next(answer, limit), everyNth(answer, step));
    };
    check(64, 1);
    check(64, 1);
    const auto config = std::make_shared<dai::SegmentationParserConfig>();
    config->setConfidenceThreshold(0.5f), config->setStepSize(2);
    parse.node->inputConfig.send(config);
    next(randomAnswer(r, 24, 16, 3, false, false), 64);  // The node can be in the wait for this tensor already, with the old config
    check(128, 2);
    check(128, 2);
    CHECK((parse.node->initialConfig->getConfidenceThreshold() == 0.25f && parse.node->initialConfig->getStepSize() == 1));
}

TEST_CASE("a score that is exactly the limit is background, and one score map has the default limit 0") {
    ParserRun parse(false, false, 1);
    const auto nn = std::make_shared<dai::NNData>();
    Tensor seg(*nn, "seg", commonLayouts[0], Type::FP32, 1, 5, 1, [] { return 0; }, 0);
    for(int x = 0; x < 5; ++x) seg.set(0, x, 0, std::array{-0.5, 0., 0.25, 0.5, 0.75}[x]);
    CHECK(parse(nn, -1, 1)->getMaskData() == std::vector<uint8_t>{255, 255, 0, 0, 0});
    CHECK(parse(nn, 0.5f, 1)->getMaskData() == std::vector<uint8_t>{255, 255, 255, 255, 0});
}

TEST_CASE("a layer that holds the class numbers is copied and cut to 0..255") {
    Rand r(seeds(20));
    ParserRun parse(false, true, 0);
    const int step = r.integer(1, 4), w = r.integer(step, 40), h = r.integer(step, 40);
    auto nn = std::make_shared<dai::NNData>();
    const Tensor decoy(*nn, "decoy", commonLayouts[0], Type::U8F, 3, 5, 7, [] { return 0; }, 1);
    Tensor seg(*nn, "seg", commonLayouts[r.integer(0, 3)], Type::INT, h, w, 1, [&] { return r.integer(0, 3); }, 77);
    nn->transformation = dai::ImgTransformation(w, h);
    cv::Mat answer(h, w, CV_8U);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x) {
            const int v = r.integer(-60, 320);
            seg.set(y, x, 0, v);
            answer.at<uint8_t>(y, x) = cv::saturate_cast<uint8_t>(v);
        }
    checkMask(*parse(nn, -1, step), everyNth(answer, step));
}

TEST_CASE("a step of 0 stops the parser with an error") {
    Rand r(1);
    ParserRun parse(false, false, 3);
    parse.node->setLogLevel(dai::LogLevel::OFF);
    CHECK_THROWS_AS(parse(encode(r, randomAnswer(r, 4, 4, 3, false, false), commonLayouts[0], FP32, 3, false, false, 128, 1, 0), 0.5f, 0),
                    dai::MessageQueue::QueueException);
}
