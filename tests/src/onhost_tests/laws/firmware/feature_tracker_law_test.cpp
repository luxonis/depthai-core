#include <deque>
#include <map>
#include <set>

#include "../../../helpers/law_test.hpp"
#include "pipeline/node/FeatureTracker/FeatureTracker.hpp"

namespace {
enum class Flow { GOOD, UNSURE, DISAGREES };
struct Point {
    uint32_t score = 0;
    std::vector<cv::Point> at;
    std::vector<bool> visible;
    std::vector<Flow> flow;
    bool followed(int n) const {
        return n > 0 && visible[n - 1] && visible[n] && flow[n] == Flow::GOOD;
    }
};
struct Scene {
    int w = 0, h = 0;
    bool lowPass = false;
    std::vector<Point> points;
} scene;

std::array<uint8_t, 32> pixelsAround(const cv::Mat& picture, int x, int y) {
    std::array<uint8_t, 32> pixels{};
    for(int i = 0; i < 32; ++i) pixels[i] = picture.at<uint8_t>(std::min(y, picture.rows - 1), std::clamp(x - 16 + i, 0, picture.cols - 1));
    return pixels;
}
int windowOffset() {
    return scene.lowPass ? 20 : 18;
}
struct Unit {
    bool opened = false, ready = false;
};
}  // namespace

struct dai_device_corner : Unit {
    uint32_t threshold = 2000, used = UINT32_MAX;
    std::vector<dai::gate::FeaturePoint> points;
    void configure() {
        if(ready) used = threshold;
    }
};
struct dai_device_oflow : Unit {
    std::vector<int16_t> forward, backward;
    std::vector<uint8_t> confidence;
    void configure() {}
};
struct dai_device_descriptor : Unit {
    uint32_t count = 0, used = 0;
    std::vector<uint8_t> bytes;
    void configure() {
        if(ready) used = count;
    }
};
// NOLINTBEGIN(bugprone-macro-parentheses, performance-unnecessary-value-param)
#define FAKE_UNIT(Class, Handle)                                              \
    Class::Class() : handle(new Handle, [](Handle* unit) { delete unit; }) {} \
    Class::~Class() = default;                                                \
    int Class::Open() {                                                       \
        handle->opened = true;                                                \
        return 0;                                                             \
    }                                                                         \
    int Class::Init(std::shared_ptr<ImgFrame>, bool) {                        \
        handle->ready = handle->opened;                                       \
        return 0;                                                             \
    }                                                                         \
    int Class::Config() {                                                     \
        handle->configure();                                                  \
        return 0;                                                             \
    }                                                                         \
    int Class::Close() {                                                      \
        return 0;                                                             \
    }

namespace dai {
namespace gate {
FAKE_UNIT(CornerDetector, dai_device_corner)
FAKE_UNIT(OpticalFlow, dai_device_oflow)
FAKE_UNIT(DescriptorCalculator, dai_device_descriptor)
void CornerDetector::Run(std::shared_ptr<ImgFrame> frame) {
    const auto n = frame->getSequenceNum();
    handle->points.clear();
    for(const auto& p : scene.points) {
        if(!p.visible[n] || p.score < handle->used) continue;
        const uint32_t flags = (p.score % 16) << 28;
        handle->points.push_back({static_cast<uint16_t>(p.at[n].x), static_cast<uint16_t>(p.at[n].y), p.score | flags});
    }
}
void CornerDetector::setThreshold(uint32_t threshold) {
    handle->threshold = threshold;
}
void CornerDetector::setRobustness(uint8_t) {}
void CornerDetector::setGradientFilterShift(uint32_t) {}
const FeaturePoint* CornerDetector::points() const {
    return handle->points.data();
}
size_t CornerDetector::numPoints() const {
    return handle->points.size();
}
void OpticalFlow::Run(std::shared_ptr<ImgFrame> reference, std::shared_ptr<ImgFrame> current) {
    const auto from = reference->getSequenceNum(), to = current->getSequenceNum();
    const size_t pixels = static_cast<size_t>(scene.w) * scene.h;
    handle->forward.assign(2 * pixels, 0);
    handle->backward.assign(2 * pixels, 0);
    handle->confidence.assign(pixels, 0);
    if(!handle->ready) return;
    for(const auto& p : scene.points) {
        if(!p.visible[from]) continue;
        const cv::Point move = (p.at[to] - p.at[from]) * 16;
        const size_t i = static_cast<size_t>(p.at[from].y) * scene.w + p.at[from].x;
        const int fraction = p.score % 8, wrong = p.flow[to] == Flow::DISAGREES ? (p.score % 3 ? 16 : -16) * (9 + p.score % 40) : 0;
        const bool wrongX = p.score % 2;
        handle->forward[2 * i] = static_cast<int16_t>(move.x);
        handle->forward[2 * i + 1] = static_cast<int16_t>(move.y);
        handle->backward[2 * i] = static_cast<int16_t>(-move.x + fraction + (wrongX ? wrong : 0));
        handle->backward[2 * i + 1] = static_cast<int16_t>(-move.y + fraction + (wrongX ? 0 : wrong));
        handle->confidence[i] = static_cast<uint8_t>(p.visible[to] && p.flow[to] != Flow::UNSURE ? 140 + p.score % 116 : p.score % 60);
    }
}
const int16_t* OpticalFlow::forwardMotionVectors() const {
    return handle->forward.data();
}
const int16_t* OpticalFlow::backwardMotionVectors() const {
    return handle->backward.data();
}
const uint8_t* OpticalFlow::confidenceMap() const {
    return handle->confidence.data();
}
void DescriptorCalculator::Run(std::shared_ptr<ImgFrame> frame, const std::vector<DescriptorSearchPosition>& windows) {
    handle->bytes.assign(static_cast<size_t>(MAX_POINTS) * DESCRIPTOR_SIZE, 0xEE);
    const cv::Mat picture = frame->getFrame();
    for(size_t i = 0; i < std::min<size_t>({windows.size(), handle->used, MAX_POINTS}); ++i) {
        const auto pixels = pixelsAround(picture, windows[i].x + windowOffset(), windows[i].y + windowOffset());
        std::copy(pixels.begin(), pixels.end(), handle->bytes.begin() + i * DESCRIPTOR_SIZE);
    }
}
void DescriptorCalculator::setNumPoints(uint32_t count) {
    handle->count = count;
}
bool DescriptorCalculator::descriptorLowPassFilter() const {
    return scene.lowPass;
}
const uint8_t* DescriptorCalculator::descriptors() const {
    return handle->bytes.data();
}
}  // namespace gate
}  // namespace dai
// NOLINTEND(bugprone-macro-parentheses, performance-unnecessary-value-param)

namespace {
Point newPoint(Rand& r, int frames) {
    Point p;
    p.score = r.integer(2001, 0x0FFFFFFF);
    p.at.resize(frames);
    p.visible.assign(frames, true);
    p.flow.assign(frames, Flow::GOOD);
    return p;
}

void movingPointsWithSpaceAroundThem(Rand& r, int w, int h, size_t count, int frames) {
    constexpr int room = 28, pitch = 48;
    const int nx = w / pitch, ny = h / pitch;
    scene = {w, h, false, {}};
    std::vector<int> cells(nx * ny);
    for(int i = 0; i < nx * ny; ++i) {
        const int other = r.integer(0, i);
        cells[i] = cells[other];
        cells[other] = i;
    }
    cells.resize(std::min(cells.size(), count));
    const auto inside = [&] {
        const int kind = r.integer(0, 5), free = r.integer(0, room - 1);
        return kind == 0 ? 0 : kind == 1 ? room - 1 : free;
    };
    for(const int cell : cells) {
        auto p = newPoint(r, frames);
        for(auto& at : p.at) {
            at.x = cell % nx * (w - room) / (nx - 1) + inside();
            at.y = cell / nx * (h - room) / (ny - 1) + inside();
        }
        scene.points.push_back(p);
    }
}

dai::FeatureTrackerConfig configOf(bool motion, int limit, float distance = 20, float threshold = 0) {
    dai::FeatureTrackerConfig config;
    config.motionEstimator.enable = motion;
    config.cornerDetector.numMaxFeatures = limit;
    config.cornerDetector.thresholds.initialValue = threshold;
    config.featureMaintainer.minimumDistanceBetweenFeatures = distance;
    return config;
}

struct Rig {
    HostPipeline pipeline;
    std::shared_ptr<dai::gate::FeatureTracker> node;
    std::shared_ptr<dai::MessageQueue> features, passthrough;
    std::deque<std::shared_ptr<dai::ImgFrame>> sent;
    explicit Rig(const dai::FeatureTrackerConfig& config, bool waitForConfig = false) {
        auto properties = std::make_unique<dai::FeatureTrackerProperties>();
        properties->initialConfig = config;
        node = std::make_shared<dai::gate::FeatureTracker>(std::move(properties));
        node->setLogLevel(dai::LogLevel::CRITICAL);
        node->inputConfig.setWaitForMessage(waitForConfig);
        pipeline.add(node);
        features = node->outputFeatures.createOutputQueue();
        passthrough = node->passthroughInputImage.createOutputQueue();
        pipeline.start();
    }
    void configure(const dai::FeatureTrackerConfig& config) {
        node->inputConfig.send(std::make_shared<dai::FeatureTrackerConfig>(config));
    }
    void send(int n, const cv::Mat& picture) {
        auto frame = frameOf(picture);
        frame->setSequenceNum(n);
        frame->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::milliseconds(1000 + 33 * n)));
        frame->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::milliseconds(5000 + 34 * n)));
        sent.push_back(frame);
        node->inputImage.send(frame);
    }
    std::vector<dai::TrackedFeature> receive() {
        bool late = false;
        const auto message = features->get<dai::TrackedFeatures>(std::chrono::seconds(10), late);
        REQUIRE(message);
        const auto frame = sent.front();
        sent.pop_front();
        CHECK(message->getSequenceNum() == frame->getSequenceNum());
        CHECK(message->getTimestamp() == frame->getTimestamp());
        CHECK(message->getTimestampDevice() == frame->getTimestampDevice());
        CHECK(passthrough->get<dai::ImgFrame>(std::chrono::seconds(10), late) == frame);
        return message->trackedFeatures;
    }
    std::vector<dai::TrackedFeature> operator()(int n, const cv::Mat& picture = cv::Mat(scene.h, scene.w, CV_8UC1, cv::Scalar(0))) {
        send(n, picture);
        return receive();
    }
};

using Found = std::map<const Point*, dai::TrackedFeature>;
Found atTruePlaces(int n, const std::vector<dai::TrackedFeature>& features) {
    std::map<std::pair<float, float>, const Point*> places;
    for(const auto& p : scene.points)
        if(p.visible[n]) places[{p.at[n].x, p.at[n].y}] = &p;
    Found found;
    for(const auto& f : features) {
        const auto place = places.find({f.position.x, f.position.y});
        REQUIRE(place != places.end());
        REQUIRE(found.emplace(place->second, f).second);
    }
    return found;
}

struct Tracks {
    std::set<uint32_t> ids;
    Found before;
    Found operator()(int n, const std::vector<dai::TrackedFeature>& features) {
        const auto found = atTruePlaces(n, features);
        for(const auto& [p, f] : found) {
            CHECK(f.harrisScore == static_cast<float>(p->score));
            const auto old = before.find(p);
            const bool goesOn = old != before.end() && p->followed(n);
            CHECK(ids.insert(f.id).second == !goesOn);
            if(goesOn) {
                CHECK(f.id == old->second.id);
                CHECK(f.age == old->second.age + 1);
            } else {
                CHECK(f.age <= 1);
            }
        }
        return before = found;
    }
};

Found withOwnDescriptors(int n, const cv::Mat& picture, const std::vector<dai::TrackedFeature>& features) {
    const auto found = atTruePlaces(n, features);
    size_t right = 0;
    for(const auto& [p, f] : found) {
        const bool own = f.descriptor == pixelsAround(picture, std::max(p->at[n].x, windowOffset()), std::max(p->at[n].y, windowOffset()));
        CHECK((own || f.descriptor == std::array<uint8_t, 32>{}));
        right += own;
    }
    CHECK(right >= std::min<size_t>(features.size(), 1024));
    return found;
}
}  // namespace

TEST_CASE("a point keeps its id at its true place until its motion is not sure, and comes back only with a new id") {
    Rand r(seeds(12));
    constexpr int frames = 12;
    const int w = 128 * r.integer(2, 10), h = 32 * r.integer(4, 25);
    movingPointsWithSpaceAroundThem(r, w, h, 60, frames);
    std::map<int, int> endings;
    for(auto& p : scene.points) {
        for(int n = 0; n < frames; ++n) {
            const int kind = r.integer(0, 11);
            p.visible[n] = kind != 0;
            p.flow[n] = kind == 1 ? Flow::UNSURE : kind == 2 ? Flow::DISAGREES : Flow::GOOD;
            ++endings[kind];
        }
    }
    REQUIRE((endings[0] && endings[1] && endings[2]));
    Rig tracker(configOf(true, 0, static_cast<float>(r.integer(0, 20))));
    Tracks tracks;
    for(int n = 0; n < frames; ++n) {
        const auto found = tracks(n, tracker(n));
        for(const auto& p : scene.points) {
            if(!p.visible[n] || p.followed(n) || n == 0) CHECK(found.count(&p) == p.visible[n]);
        }
    }
}

TEST_CASE("the tracker uses all places up to the limit and never more, also after a new limit at run time") {
    const auto seed = seeds(9);
    Rand r(seed);
    const bool automatic = seed % 3;
    const int count = automatic ? r.integer(520, 880) : r.integer(60, 160);
    std::array<int, 2> limits{r.integer(20, 60), automatic ? -r.integer(0, 1) : r.integer(20, 60)};
    if(automatic) limits[0] = r.integer(120, 500);
    if(seed % 3 == 1) std::swap(limits[0], limits[1]);
    movingPointsWithSpaceAroundThem(r, automatic ? 1920 : 1280, automatic ? 1056 : 800, count, 8);
    const auto places = [](int limit) { return static_cast<size_t>(limit > 0 ? limit : 512); };
    Rig tracker(configOf(true, limits[0]));
    Tracks tracks;
    for(int n = 0; n < 8; ++n) {
        if(n == 4) tracker.configure(configOf(true, limits[1]));
        const auto found = tracks(n, tracker(n));
        if(n != 4) CHECK(found.size() == places(limits[n / 4]));
    }
}

TEST_CASE("a new point is taken only with enough distance to the points that are tracked") {
    const auto seed = seeds(10);
    Rand r(seed);
    constexpr int frames = 8, first = 2, leaves = 5;
    const int distance = r.integer(4, 40);
    scene = {1280, 640, false, {}};
    std::vector<cv::Point> shift(frames);
    for(auto& s : shift) s = {r.integer(0, 27), r.integer(0, 27)};
    std::vector<bool> isNear;
    for(int cell = 0; cell < 32; ++cell) {
        const bool near = cell % 2;
        cv::Point offset(cell == 0 ? distance : static_cast<int>(std::ceil(std::sqrt(distance))) - 1, 0);
        const auto fits = [&] { return near ? offset.dot(offset) < distance && offset.dot(offset) > 0 : offset.dot(offset) >= distance * distance; };
        for(bool ready = cell < 2; !ready; ready = fits()) {
            offset.x = r.integer(-distance - 6, distance + 6);
            offset.y = r.integer(-distance - 6, distance + 6);
        }
        REQUIRE(fits());
        auto old = newPoint(r, frames), added = newPoint(r, frames);
        const int x = r.integer(50, 60), y = r.integer(50, 60);
        for(int n = 0; n < frames; ++n) {
            old.at[n] = cv::Point(cell % 8 * 160 + x, cell / 8 * 160 + y) + shift[n];
            added.at[n] = old.at[n] + offset;
            old.visible[n] = n < leaves;
            added.visible[n] = n >= first;
        }
        scene.points.insert(scene.points.end(), {old, added});
        isNear.push_back(near);
    }
    const bool atRunTime = seed % 2;
    Rig tracker(configOf(true, 0, atRunTime ? 0.f : static_cast<float>(distance)));
    if(atRunTime) tracker.configure(configOf(true, 0, static_cast<float>(distance)));
    Tracks tracks;
    for(int n = 0; n < frames; ++n) {
        const auto found = tracks(n, tracker(n));
        for(size_t i = 0; i < isNear.size(); ++i) {
            CHECK(found.count(&scene.points[2 * i]) == (n < leaves));
            if(n != leaves && n != first) CHECK(found.count(&scene.points[2 * i + 1]) == (n > (isNear[i] ? leaves : first)));
        }
    }
}

TEST_CASE("without motion estimation each corner over the threshold has the descriptor of its own place") {
    const auto seed = seeds(12);
    Rand r(seed);
    constexpr int frames = 4;
    const int w = 128 * r.integer(2, 10), h = 32 * r.integer(4, 20), count = seed % 4 ? r.integer(2, 60) : r.integer(1200, 1500);
    scene = {w, h, r.integer(0, 1) == 1, {}};
    std::vector<std::set<std::pair<int, int>>> taken(frames);
    for(int i = 0; i < count; ++i) {
        auto p = newPoint(r, frames);
        for(int n = 0; n < frames; ++n) {
            do {
                p.at[n].x = i == 0 ? 0 : i == 1 ? w - 1 : r.integer(0, w - 1);
                p.at[n].y = i == 0 ? 0 : i == 1 ? h - 1 : r.integer(0, h - 1);
            } while(!taken[n].insert({p.at[n].x, p.at[n].y}).second);
        }
        scene.points.push_back(p);
    }
    const int limit = seed % 3 ? 2000 : r.integer(1, count);
    const auto someThreshold = [&] { return static_cast<float>(scene.points[r.integer(0, count - 1)].score); };
    const float first = seed % 2 ? someThreshold() : 0.f, second = someThreshold();
    Rig tracker(configOf(false, limit, 20, first));
    std::set<uint32_t> ids;
    for(int n = 0; n < frames; ++n) {
        if(n == 2) tracker.configure(configOf(false, limit, 20, second));
        const auto picture = randomImage(r, w, h);
        const auto found = withOwnDescriptors(n, picture, tracker(n, picture));
        for(const auto& [p, f] : found) CHECK(ids.insert(f.id).second);
        if(n == 2) continue;
        const auto over = [&](const Point& p) { return p.score >= static_cast<uint32_t>(n < 2 ? first : second); };
        for(const auto& [p, f] : found) CHECK(over(*p));
        CHECK(found.size() == std::min<size_t>(limit, std::count_if(scene.points.begin(), scene.points.end(), over)));
    }
}

TEST_CASE("motion estimation goes on and off at run time, and an id never goes on with another point that came to the old place") {
    const auto seed = seeds(6);
    Rand r(seed);
    constexpr int frames = 24, period = 4;
    movingPointsWithSpaceAroundThem(r, 640, 480, 40, frames);
    const auto points = scene.points;
    for(size_t i = 0; i < points.size(); ++i)
        for(int n = 0; n < frames; ++n) scene.points[i].at[n] = points[(i + (n + 2) / (2 * period)) % points.size()].at[0];
    const bool wait = seed % 2;
    Rig tracker(configOf(true, 0), wait);
    Tracks tracks;
    for(int n = 0; n < frames; ++n) {
        const bool on = n / period % 2 == 0, change = n % period == 0;
        if(wait || change) tracker.configure(configOf(on, 0));
        const auto picture = randomImage(r, scene.w, scene.h);
        const auto features = tracker(n, picture);
        if(change) {
            tracks.before.clear();
        } else {
            CHECK((on ? tracks(n, features) : withOwnDescriptors(n, picture, features)).size() == points.size());
        }
    }
}

TEST_CASE("with setWaitForMessage each picture takes one config, also when the pictures come first") {
    const auto seed = seeds(4);
    Rand r(seed);
    const bool motion = seed % 2;
    movingPointsWithSpaceAroundThem(r, 640, 480, 100, 4);
    Rig tracker(configOf(motion, 80), true);
    for(int n = 0; n < 4; ++n) tracker.send(n, cv::Mat(480, 640, CV_8UC1, cv::Scalar(0)));
    for(int n = 0; n < 4; n += 2) {
        const int limit = r.integer(20, 60);
        for(int i : {n, n + 1}) {
            CHECK(tracker.features->tryGet() == nullptr);
            tracker.configure(configOf(motion, limit));
            const auto found = atTruePlaces(i, tracker.receive());
            if(i > n) CHECK(found.size() == static_cast<size_t>(limit));
        }
    }
}

TEST_CASE("a picture size that the hardware cannot take, or a new size, ends the node without a result and the pipeline can stop") {
    const auto seed = seeds(14);
    Rand r(seed);
    const cv::Size smallest(128, 32), largest(1920, 1056), some{128 * r.integer(2, 14), 32 * r.integer(2, 32)};
    const cv::Size good = seed % 7 == 5 ? largest : seed % 7 == 6 ? smallest : some;
    const std::array<cv::Size, 7> wrong{cv::Size(good.width + (seed < 7 ? 64 : r.integer(1, 127)), good.height),
                                        cv::Size(good.width, good.height + (seed < 7 ? 16 : r.integer(1, 31))),
                                        cv::Size(2048, good.height),
                                        cv::Size(good.width, 1088),
                                        cv::Size(good.width + 128, good.height),
                                        cv::Size(good.width - 128, good.height),
                                        cv::Size(good.width, good.height + 32)};
    scene = {good.width, good.height, false, {newPoint(r, 3)}};
    Rig tracker(configOf(seed % 2, 0));
    const int before = seed < 4 ? 0 : 2;
    for(int n = 0; n < before; ++n) CHECK(atTruePlaces(n, tracker(n)).size() == 1);
    tracker.send(before, cv::Mat(wrong[seed % 7], CV_8UC1, cv::Scalar(0)));
    CHECK(soon([&] { return !tracker.node->isRunning(); }));
    CHECK(tracker.features->getSize() == 0);
    CHECK(tracker.passthrough->getSize() == 0);
}
