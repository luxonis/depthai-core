#include <deque>
#include <set>

#include "../../../helpers/law_test.hpp"

namespace {

using Type = dai::ImgFrame::Type;
using Config = dai::ImageFiltersConfig;
using Median = dai::MedianFilterParams;
using Preset = dai::ImageFiltersPresetMode;
using Persistency = dai::TemporalFilterParams::PersistencyMode;
using Frame = std::shared_ptr<dai::ImgFrame>;
using Depth = cv::Mat_<uint16_t>;
using Stopped = dai::MessageQueue::QueueException;

Frame frameWith(const Depth& p, Type type) {
    static int64_t number = 0;
    const auto f = frameOf(p, type);
    f->setSequenceNum(++number);
    f->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::milliseconds(number)));
    return f;
}

Depth depthOf(dai::ImgFrame& f) {
    Depth p;
    f.getFrame().convertTo(p, CV_16U);
    return p;
}

struct Surface {
    int lowest, highest, base, holes;
    Surface(Rand& r, int lowest, int highest) : lowest(lowest), highest(highest), base(r.integer(lowest, highest)), holes(r.integer(3, 15)) {}
    Depth operator()(Rand& r, cv::Size size) const {
        Depth p(size);
        const int noise = r.integer(1, 40);
        for(auto& v : p) {
            const bool hole = r.integer(0, holes) == 0, outlier = r.integer(0, 9) == 0;
            const int level = outlier ? r.integer(lowest, highest) : base;
            v = hole ? uint16_t{0} : static_cast<uint16_t>(std::min(highest, level + r.integer(0, noise)));
        }
        return p;
    }
};

void median(Depth& p, int size) {
    const Depth in = p.clone();
    for(int y = 0; y < p.rows; ++y)
        for(int x = 0; x < p.cols; ++x) {
            std::vector<uint16_t> v;
            for(int i = 0; i < size * size; ++i)
                v.push_back(in(std::clamp(y + i / size - size / 2, 0, p.rows - 1), std::clamp(x + i % size - size / 2, 0, p.cols - 1)));
            std::sort(v.begin(), v.end());
            p(y, x) = v[v.size() / 2];
        }
}

void removeSmallBlobs(Depth& p, size_t largestRemoved, int largestStep) {
    cv::Mat_<uint8_t> seen(p.size(), uint8_t{0});
    for(int start = 0; start < static_cast<int>(p.total()); ++start) {
        std::vector<cv::Point> blob{{start % p.cols, start / p.cols}};
        if(p(blob[0]) == 0 || seen(blob[0])) continue;
        seen(blob[0]) = 1;
        for(size_t i = 0; i < blob.size(); ++i)
            for(const auto& step : {cv::Point(1, 0), cv::Point(-1, 0), cv::Point(0, 1), cv::Point(0, -1)}) {
                const auto a = blob[i], b = a + step;
                if(!cv::Rect({}, p.size()).contains(b) || seen(b) || p(b) == 0 || std::abs(p(a) - p(b)) > largestStep) continue;
                seen(b) = 1;
                blob.push_back(b);
            }
        if(blob.size() <= largestRemoved)
            for(const auto& q : blob) p(q) = 0;
    }
}

void averageRowsThereAndBack(Depth& p, float alpha, int delta) {
    for(int turn = 0; turn < 2; ++turn) {
        for(int y = 0; y < p.rows; ++y)
            for(int x = 1; x < p.cols; ++x)
                if(std::abs(p(y, x) - p(y, x - 1)) <= delta)
                    p(y, x) = static_cast<uint16_t>(std::floor(alpha * static_cast<float>(p(y, x)) + (1 - alpha) * static_cast<float>(p(y, x - 1)) + 0.5F));
        cv::flip(p, p, 1);
    }
}

struct PixelMemory {
    uint16_t value = 0;
    std::deque<bool> validInLast;
};

struct TemporalMemory {
    cv::Size size;
    std::vector<PixelMemory> pixels;
};

void temporal(Depth& p, const dai::TemporalFilterParams& t, TemporalMemory& memory) {
    constexpr int IMPOSSIBLE = 9;
    static const std::map<Persistency, std::pair<int, int>> VALID_IN_LAST{{Persistency::PERSISTENCY_OFF, {IMPOSSIBLE, 8}},
                                                                          {Persistency::VALID_8_OUT_OF_8, {8, 8}},
                                                                          {Persistency::VALID_2_IN_LAST_3, {2, 3}},
                                                                          {Persistency::VALID_2_IN_LAST_4, {2, 4}},
                                                                          {Persistency::VALID_2_OUT_OF_8, {2, 8}},
                                                                          {Persistency::VALID_1_IN_LAST_2, {1, 2}},
                                                                          {Persistency::VALID_1_IN_LAST_5, {1, 5}},
                                                                          {Persistency::VALID_1_IN_LAST_8, {1, 8}},
                                                                          {Persistency::PERSISTENCY_INDEFINITELY, {0, 0}}};
    const auto [needed, last] = VALID_IN_LAST.at(t.persistencyMode);
    if(memory.size != p.size()) memory = {p.size(), std::vector<PixelMemory>(p.total())};
    for(size_t i = 0; i < p.total(); ++i) {
        auto& m = memory.pixels[i];
        auto& now = p(static_cast<int>(i) / p.cols, static_cast<int>(i) % p.cols);
        const bool valid = now != 0;
        if(valid && m.value != 0 && std::abs(now - m.value) < t.delta)
            now = static_cast<uint16_t>(t.alpha * static_cast<float>(now) + (1 - t.alpha) * static_cast<float>(m.value));
        else if(valid)
            m.validInLast.clear();
        else if(std::count(m.validInLast.begin(), m.validInLast.begin() + std::min<int>(last, static_cast<int>(m.validInLast.size())), true) >= needed)
            now = m.value;
        if(valid) m.value = now;
        m.validInLast.push_front(valid);
        m.validInLast.resize(std::min<size_t>(m.validInLast.size(), 8));
    }
}

struct Model {
    dai::FilterParams params;
    TemporalMemory memory{};
    void operator()(Depth& p) {
        if(const auto* m = std::get_if<Median>(&params)) {
            if(*m != Median::MEDIAN_OFF) median(p, static_cast<int>(*m));
        } else if(const auto* s = std::get_if<dai::SpeckleFilterParams>(&params)) {
            if(s->enable) removeSmallBlobs(p, s->speckleRange, static_cast<int>(s->differenceThreshold));
        } else if(const auto* t = std::get_if<dai::TemporalFilterParams>(&params)) {
            if(t->enable) temporal(p, *t, memory);
        }
    }
};

dai::FilterParams randomFilter(Rand& r, size_t kind, int maxDelta) {
    const bool enable = r.integer(0, 5) > 0;
    const int delta = r.integer(1, maxDelta);
    if(kind == 0) return std::array{Median::MEDIAN_OFF, Median::KERNEL_3x3, Median::KERNEL_5x5}[static_cast<size_t>(r.integer(0, 2))];
    if(kind == 1) {
        constexpr float NO_SMOOTHING = 1;
        return dai::SpatialFilterParams{enable, 0, NO_SMOOTHING, delta, r.integer(1, 3)};
    }
    const int range = r.integer(0, 20), sixteenths = r.integer(0, 16);
    if(kind == 2) return dai::SpeckleFilterParams{enable, static_cast<uint32_t>(range), static_cast<uint32_t>(delta)};
    static int mode = 0;
    return dai::TemporalFilterParams{enable, static_cast<Persistency>(mode++ % 9), static_cast<float>(sixteenths) / 16, delta};
}

template <class Filter>
struct Host {
    HostPipeline pipeline;
    std::shared_ptr<Filter> node = pipeline.create<Filter>();
    std::vector<dai::Node::Input*> in;
    std::vector<std::shared_ptr<dai::MessageQueue>> out;
    explicit Host(const std::function<void(Filter&)>& setup) {
        node->setRunOnHost(true);
        setup(*node);
        if constexpr(std::is_same_v<Filter, dai::node::ImageFilters>) {
            in = {&node->input};
            out = {node->output.createOutputQueue()};
        } else {
            in = {&node->depth, &node->amplitude};
            out = {node->filteredDepth.createOutputQueue(), node->confidence.createOutputQueue()};
        }
        pipeline.start();
    }
    std::vector<Frame> operator()(const std::vector<Frame>& frames) {
        for(size_t i = 0; i < in.size(); ++i) in[i]->send(frames[i]);
        std::vector<Frame> result;
        for(auto& queue : out) {
            bool timedOut = false;
            result.push_back(queue->template get<dai::ImgFrame>(std::chrono::seconds(20), timedOut));
            REQUIRE(result.back() != nullptr);
        }
        return result;
    }
    template <class Message>
    void configure(const Message& message, const Frame& frameThatCanBeTooEarly) {
        node->inputConfig.send(std::make_shared<Message>(message));
        (*this)(std::vector<Frame>(in.size(), frameThatCanBeTooEarly));
    }
};
using Filters = Host<dai::node::ImageFilters>;
using ConfidenceFilter = Host<dai::node::ToFDepthConfidenceFilter>;

Depth filterOnce(const dai::FilterParams& params, const Depth& p) {
    Filters host([&](auto& node) { node.initialConfig->insertFilter(params); });
    return depthOf(*host({frameWith(p, Type::RAW16)})[0]);
}

void checkMetadata(const dai::ImgFrame& out, const dai::ImgFrame& in, Type type) {
    CHECK(out.getSequenceNum() == in.getSequenceNum());
    CHECK(out.getTimestamp() == in.getTimestamp());
    CHECK(out.getType() == type);
    REQUIRE((out.getWidth() == in.getWidth() && out.getHeight() == in.getHeight()));
}

}  // namespace

TEST_CASE("the image filters work one after the other in their order, and a message replaces or updates them") {
    const auto type = GENERATE(Type::RAW16, Type::RAW8);
    Rand r(seeds(30));
    const bool wide = type == Type::RAW16;
    const int maxDelta = wide ? 255 : 60;
    constexpr int LARGEST_SIGNED = 32767;
    const bool aboveSigned = wide && r.integer(0, 1);
    const int nearest = r.integer(3, 2 * maxDelta);
    const Surface surface = aboveSigned ? Surface(r, LARGEST_SIGNED + 1, 65535) : Surface(r, nearest, wide ? LARGEST_SIGNED : 255);
    const auto randomSize = [&] {
        const int w = r.integer(1, 20), h = r.integer(1, 14);
        return cv::Size(w, h);
    };
    auto size = randomSize();
    std::vector<Model> models;
    const auto newFilters = [&] {
        Config c;
        models.clear();
        int lastKind = 3;
        for(int n = r.integer(0, 4); n > 0; --n) {
            models.push_back({randomFilter(r, static_cast<size_t>(r.integer(0, lastKind)), maxDelta)});
            const bool onlyOneTemporalFilter = models.back().params.index() == 3;
            if(onlyOneTemporalFilter) lastKind = 2;
            c.insertFilter(models.back().params);
        }
        return c;
    };
    Filters host([&](auto& node) { *node.initialConfig = newFilters(); });
    for(int i = 0; i < 40; ++i) {
        if(r.integer(0, 7) == 0) {
            Config c;
            if(r.integer(0, 1)) {
                c = newFilters();
            } else {
                for(int n = r.integer(1, 3); n > 0; --n) {
                    const int index = r.integer(-1, static_cast<int>(models.size()));
                    const bool exists = index >= 0 && index < static_cast<int>(models.size());
                    auto* model = exists ? &models[static_cast<size_t>(index)] : nullptr;
                    const bool unchanged = exists && r.integer(0, 2) == 0;
                    const auto params = unchanged ? model->params : randomFilter(r, exists ? model->params.index() : 0, maxDelta);
                    c.updateFilterAtIndex(index, params);
                    if(exists && !unchanged) *model = {params};
                }
            }
            Depth empty(size, uint16_t{0});
            host.configure(c, frameWith(empty, type));
            for(auto& model : models) model(empty);
        }
        if(i == 20) size = randomSize();
        auto in = surface(r, size);
        const bool holeLongerThanTheMemory = i % 20 > 8;
        if(holeLongerThanTheMemory) in(0, 0) = 0;
        const auto frame = frameWith(in, type);
        const auto out = host({frame})[0];
        auto want = in.clone();
        for(auto& model : models) model(want);
        CAPTURE(i, size, models.size());
        checkMetadata(*out, *frame, type);
        CHECK(maxAbs(depthOf(*out), want) == 0);
        CHECK(maxAbs(depthOf(*frame), in) == 0);
        CHECK((out == frame) == models.empty());
    }
}

TEST_CASE("the spatial filter is a moving average along each row and each column that stops at a large step") {
    const auto type = GENERATE(Type::RAW16, Type::RAW8);
    Rand r(seeds(30));
    const bool wide = type == Type::RAW16;
    const int w = r.integer(1, 20), h = r.integer(1, 14), level = wide ? 20000 : 70;
    const auto randomParams = [&] {
        const int radius = r.integer(0, 4), eighths = r.integer(0, 8), delta = r.integer(1, wide ? 255 : 30), iterations = r.integer(0, 3);
        return dai::SpatialFilterParams{true, static_cast<uint8_t>(radius), static_cast<float>(eighths) / 8, delta, iterations};
    };
    auto params = randomParams();
    Filters host([&](auto& node) { node.initialConfig->insertFilter(params); });
    for(int i = 0; i < 4; ++i) {
        Depth in(h, w);
        for(int y = 0; y < h; ++y)
            for(int x = 0; x < w; ++x) {
                const int step = x + 1 == w ? 3 : r.integer(1, 2);
                in(y, x) = static_cast<uint16_t>(level * step + r.integer(0, params.delta - 1));
            }
        auto want = in.clone();
        for(int pass = 0; pass < 2 * params.numIterations && params.enable; ++pass) {
            averageRowsThereAndBack(want, params.alpha, params.delta);
            want = Depth(want.t());
        }
        CAPTURE(i, w, h, params.alpha, params.delta, params.numIterations);
        CHECK(maxAbs(depthOf(*host({frameWith(in, type)})[0]), want) == 0);
        params = randomParams();
        params.enable = i < 2;
        host.configure(Config().updateFilterAtIndex(0, params), frameWith(in, type));
    }
}

TEST_CASE("the spatial filter fills only the holes that are near a depth in the same row") {
    Rand r(seeds(40));
    const int radius = r.integer(0, 5);
    std::vector<uint16_t> row;
    for(int i = r.integer(1, 5); i > 0; --i) {
        const auto hole = static_cast<size_t>(r.integer(0, 12)), surface = static_cast<size_t>(r.integer(2, 4));
        row.resize(row.size() + hole, 0);
        row.resize(row.size() + surface, 3000);
    }
    const auto out = filterOnce(dai::SpatialFilterParams{true, static_cast<uint8_t>(radius), 0.5F, 20, 1}, Depth(row).t());
    const int size = static_cast<int>(row.size());
    const auto hasDepth = [&](int x) { return x >= 0 && x < size && row[static_cast<size_t>(x)] != 0; };
    for(int x = 0; x < size; ++x) {
        int distance = 0;
        while(!hasDepth(x - distance) && !hasDepth(x + distance)) ++distance;
        CAPTURE(row, radius, x, distance);
        const bool notDocumented = distance == radius && radius > 0;
        if(!notDocumented) CHECK(out(0, x) == (distance == 0 || distance < radius ? 3000 : 0));
    }
}

TEST_CASE("a filter that cannot work stops the pipeline") {
    const auto kind = GENERATE(0U, 1U, 2U, 3U);
    const std::string fault = GENERATE("frame type", "kernel of 7", "even kernel", "update of another kind", "update at the start");
    if(fault.find("kernel") != std::string::npos && kind != 0) return;
    CAPTURE(kind, fault);
    const std::array<dai::FilterParams, 4> filters{
        Median::KERNEL_3x3, dai::SpatialFilterParams{true}, dai::SpeckleFilterParams{true}, dai::TemporalFilterParams{true}};
    auto params = filters[kind];
    if(fault == "kernel of 7") params = Median::KERNEL_7x7;
    if(fault == "even kernel") params = static_cast<Median>(4);
    Filters host([&](auto& node) {
        if(fault == "update at the start")
            node.initialConfig->updateFilterAtIndex(0, params);
        else
            node.initialConfig->insertFilter(params);
    });
    if(fault == "update of another kind")
        host.node->inputConfig.send(std::make_shared<Config>(Config().updateFilterAtIndex(0, filters[(kind + 1) % filters.size()])));
    const auto frame = frameWith(Depth(6, 6, uint16_t{100}), fault == "frame type" ? Type::GRAY8 : Type::RAW16);
    const auto useTwice = [&] {
        for(int i = 0; i < 2; ++i) host({frame});
    };
    CHECK_THROWS_AS(useTwice(), Stopped);
}

TEST_CASE("the confidence filter stops the pipeline when the amplitude does not fit the depth") {
    const auto depth = frameWith(Depth(6, 6, uint16_t{100}), Type::RAW16);
    const auto amplitude = GENERATE_COPY(frameWith(Depth(6, 6, uint16_t{100}), Type::GRAY8), frameWith(Depth(6, 5, uint16_t{100}), Type::RAW16));
    ConfidenceFilter host([](auto&) {});
    CHECK_THROWS_AS(host({depth, amplitude}), Stopped);
}

TEMPLATE_TEST_CASE("a message that is not a picture gives no output", "", dai::node::ImageFilters, dai::node::ToFDepthConfidenceFilter) {
    constexpr size_t INPUTS = std::is_same_v<TestType, dai::node::ImageFilters> ? 1 : 2;
    for(size_t wrong = 0; wrong < INPUTS; ++wrong) {
        std::atomic<int> outputs{0};
        Host<TestType> host([](auto&) {});
        for(const auto& queue : host.out) queue->addCallback([&outputs] { ++outputs; });
        const auto picture = frameWith(Depth(2, 2, uint16_t{100}), Type::RAW16);
        for(size_t i = 0; i < host.in.size(); ++i) host.in[i]->send(i == wrong ? numbered(1) : picture);
        REQUIRE(soon([&] { return std::all_of(host.in.begin(), host.in.end(), [](auto* in) { return in->getSize() == 0; }); }));
        for(auto* in : host.in) in->close();
        host.node->wait();
        CHECK(outputs == 0);
    }
}

TEST_CASE("the confidence filter keeps the depths whose confidence reaches the threshold") {
    std::array<int, 2> compared{};
    for(unsigned seed = 0; seed < 20; ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        const auto amplitudeType = seed % 2 ? Type::RAW16 : Type::RAW8, depthType = seed % 4 < 2 ? Type::RAW16 : Type::RAW8;
        const int w = r.integer(1, 20), h = r.integer(1, 14);
        const cv::Size size(w, h);
        const auto depth = Surface(r, 20, depthType == Type::RAW16 ? 60000 : 255)(r, size), amplitude = Surface(r, 1, 255)(r, size);
        const auto a = frameWith(depth, depthType), b = frameWith(amplitude, amplitudeType);
        float threshold = static_cast<float>(r.real(100, 5000));
        ConfidenceFilter host([&](auto& node) { node.initialConfig->confidenceThreshold = threshold; });
        Depth confidence;
        for(int i = 0; i < 10; ++i) {
            const bool on = i % 5 != 4;
            if(i > 0) {
                const int x = r.integer(0, w - 1), y = r.integer(0, h - 1);
                dai::ToFDepthConfidenceFilterConfig c;
                c.confidenceThreshold = threshold = on ? std::max(1.F, static_cast<float>(confidence(y, x))) : 0;
                host.configure(c, a);
            }
            const auto out = host({a, b});
            if(!on) {
                CHECK(out == std::vector{a, b});
                continue;
            }
            for(const auto& f : out) {
                checkMetadata(*f, *a, Type::RAW16);
                REQUIRE(f->getData().size() == 2 * depth.total());
            }
            const auto filtered = depthOf(*out[0]);
            confidence = depthOf(*out[1]);
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w; ++x) {
                    const auto shown = static_cast<float>(confidence(y, x));
                    const bool keep = shown >= threshold, decidedByTheFraction = !keep && shown + 1 > threshold;
                    if(decidedByTheFraction) continue;
                    CHECK(filtered(y, x) == (keep ? depth(y, x) : 0));
                    ++compared[keep];
                }
        }
    }
    CHECK(std::min(compared[0], compared[1]) > 1000);
}

TEST_CASE("the confidence grows with the amplitude and falls with the distance") {
    Rand r(1);
    Depth depth(40, 40), amplitude(40, 40);
    for(int y = 0; y < 40; ++y)
        for(int x = 0; x < 40; ++x) {
            depth(y, x) = static_cast<uint16_t>(1 + y * y * 40);
            amplitude(y, x) = static_cast<uint16_t>(1 + x * x * 40);
        }
    ConfidenceFilter host([](auto& node) { node.initialConfig->confidenceThreshold = 1; });
    const auto confidence = depthOf(*host({frameWith(depth, Type::RAW16), frameWith(amplitude, Type::RAW16)})[1]);
    for(int i = 1; i < 40; ++i) {
        CHECK(cv::countNonZero(confidence.col(i) < confidence.col(i - 1)) == 0);
        CHECK(cv::countNonZero(confidence.row(i) > confidence.row(i - 1)) == 0);
    }
    constexpr int NEAR_ROW = 0, FAR_ROW = 39, DIM = 0, BRIGHT = 39;
    CHECK(confidence(FAR_ROW, BRIGHT) < confidence(NEAR_ROW, BRIGHT));
    CHECK(confidence(FAR_ROW, DIM) < confidence(FAR_ROW, BRIGHT));
}

TEST_CASE("a filter configuration is new filters or an update, not both") {
    const dai::FilterParams filter = Median::KERNEL_3x3;
    CHECK_THROWS_AS(Config().insertFilter(filter).updateFilterAtIndex(0, filter), std::runtime_error);
    CHECK_THROWS_AS(Config().updateFilterAtIndex(0, filter).insertFilter(filter), std::runtime_error);
}

TEST_CASE("build() connects a filter node and takes the preset, which replaces all filters") {
    std::set<std::vector<uint8_t>> pictures;
    std::set<float> thresholds;
    int changedAgain = 0;
    for(const auto preset : {Preset::TOF_LOW_RANGE, Preset::TOF_MID_RANGE, Preset::TOF_HIGH_RANGE}) {
        HostPipeline p;
        const auto first = p.create<dai::node::ImageFilters>()->build(preset), second = p.create<dai::node::ImageFilters>()->build(first->output, preset);
        const auto confidence = p.create<dai::node::ToFDepthConfidenceFilter>()->build(first->output, second->output, preset);
        first->setRunOnHost(true), second->setRunOnHost(true), confidence->setRunOnHost(true);
        const std::array outputs{first->output.createOutputQueue(), second->output.createOutputQueue(), confidence->confidence.createOutputQueue()};
        p.start();
        Filters byMessage([](auto& node) { node.initialConfig->insertFilter(Median::KERNEL_5x5); });
        Filters again([&](auto& node) { node.build(preset); });
        ConfidenceFilter alone([&](auto& node) { node.build(preset); });
        Config c;
        c.updateFilterAtIndex(1, Median::KERNEL_3x3).setProfilePreset(preset);
        const cv::Size size(20, 14);
        byMessage.configure(c, frameWith(Depth(size, uint16_t{0}), Type::RAW16));
        Rand r(1);
        const Surface surface(r, 300, 5000);
        for(int i = 0; i < 10; ++i) {
            const auto in = frameWith(surface(r, size), Type::RAW16);
            first->input.send(in);
            std::vector<Frame> out;
            for(const auto& queue : outputs) {
                bool timedOut = false;
                out.push_back(queue->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut));
                REQUIRE(out.back() != nullptr);
            }
            CHECK(maxAbs(depthOf(*out[0]), depthOf(*byMessage({in})[0])) == 0);
            CHECK(maxAbs(depthOf(*out[1]), depthOf(*again({out[0]})[0])) == 0);
            changedAgain += maxAbs(depthOf(*out[1]), depthOf(*out[0])) > 0;
            CHECK(maxAbs(depthOf(*out[2]), depthOf(*alone({out[0], out[1]})[1])) == 0);
            if(i == 9) pictures.insert(std::vector<uint8_t>(out[0]->getData().begin(), out[0]->getData().end()));
        }
        thresholds.insert(confidence->initialConfig->confidenceThreshold);
    }
    CHECK(pictures.size() == 3);
    CHECK(thresholds.size() == 3);
    CHECK(changedAgain > 0);
}
