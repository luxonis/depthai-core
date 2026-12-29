#include <numeric>
#include <set>

#include "view.hpp"
using Catch::Matchers::ContainsSubstring;
using Algorithm = dai::SpatialLocationCalculatorAlgorithm;
using Config = dai::SpatialLocationCalculatorConfig;
using Roi = dai::SpatialLocationCalculatorConfigData;

static View randomView(Rand& r) {
    View v;
    if(r.integer(0, 1)) v.crop(r.integer(0, 30), r.integer(0, 20), r.integer(90, 120), r.integer(60, 80));
    if(r.integer(0, 1)) {
        const double s = r.real(0.7, 1.5);
        v.scale(s, s);
    }
    if(r.integer(0, 1)) v.flip();
    if(r.integer(0, 1)) v.turn(r.real(-180, 180));
    return v;
}
static double statistic(std::vector<int> v, Algorithm a) {
    if(v.empty()) return 0;
    std::sort(v.begin(), v.end());
    if(a == Algorithm::AVERAGE) return std::accumulate(v.begin(), v.end(), 0.) / v.size();
    if(a == Algorithm::MIN) return v.front();
    if(a == Algorithm::MAX) return v.back();
    if(a == Algorithm::MEDIAN) return v[v.size() / 2];
    int best = v[0], count = 0;  // MODE: the smallest of the most frequent values
    for(int x : std::set<int>(v.begin(), v.end())) {
        const int n = std::count(v.begin(), v.end(), x);
        if(n > count) best = x, count = n;
    }
    return best;
}
struct Calculator {
    HostPipeline p;
    std::shared_ptr<dai::node::SpatialLocationCalculator> node = p.create<dai::node::SpatialLocationCalculator>();
    std::shared_ptr<dai::InputQueue> depth, detections;
    std::shared_ptr<dai::MessageQueue> locations, boxes, passthrough;
    bool configs;
    Calculator(bool withBoxes,
               std::optional<Config> initial = std::nullopt)
        : configs(!initial) {  // Without an initial config, each picture needs a config message
        node->setRunOnHost(true);
        node->setLogLevel(dai::LogLevel::ERR);  // DEPTHAI_LEVEL can hide the error that a test reads
        if(configs) node->inputConfig.setWaitForMessage(true);
        if(initial) node->initialConfig = std::make_shared<Config>(*initial);
        depth = node->inputDepth.createInputQueue();
        if(withBoxes) detections = node->inputDetections.createInputQueue();
        locations = node->out.createOutputQueue();
        boxes = node->outputDetections.createOutputQueue();
        passthrough = node->passthroughDepth.createOutputQueue();
        p.start();
    }
    std::pair<std::vector<dai::SpatialLocations>, std::shared_ptr<dai::SpatialImgDetections>> operator()(
        const Config& c, const std::shared_ptr<dai::ImgFrame>& d, const std::shared_ptr<dai::ImgDetections>& n = nullptr) {
        if(configs) node->inputConfig.send(std::make_shared<Config>(c));
        depth->send(d);
        if(detections) detections->send(n);
        bool timedOut = false;
        auto a = locations->get<dai::SpatialLocationCalculatorData>(std::chrono::seconds(10), timedOut);
        auto b = boxes->get<dai::SpatialImgDetections>(std::chrono::seconds(10), timedOut);
        REQUIRE((a && b));
        CHECK(passthrough->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut) == d);
        CHECK(a->getSequenceNum() == d->getSequenceNum());
        if(n) CHECK((b->getSequenceNum() == n->getSequenceNum() && b->transformation->isAlignedTo(*n->transformation)));
        return {a->getSpatialLocations(), b};
    }
};
static std::shared_ptr<dai::ImgFrame> depthFrame(const cv::Mat& pixels, const View& v) {
    auto f = std::make_shared<dai::ImgFrame>();
    f->setCvFrame(pixels, dai::ImgFrame::Type::RAW16);
    f->transformation = v.t;
    return f;
}

struct Scene {
    View depthView, view;  // view: the picture of the detections
    cv::Mat depth, mask;
    Config config;
    std::shared_ptr<dai::ImgDetections> message = std::make_shared<dai::ImgDetections>();
    std::vector<double> z;                    // For each detection
    std::vector<std::vector<double>> pointZ;  // For each keypoint
    int empty = 0, valid = 0;
    float scale = 1;                     // Of the boxes. Not set: 1
    bool useMask, withPoints, withMask;  // The settings. Not read from the config: a setter can be wrong
};
// Nothing when a result depends on the rounding of float32 (1e-3 px): such a scene is drawn again
static std::optional<Scene> randomScene(Rand& r) {
    Scene s;
    s.depthView = randomView(r);
    const bool aligned = r.integer(0, 1);
    s.view = aligned ? s.depthView : randomView(r);
    if(!aligned && s.view.t.isAlignedTo(s.depthView.t)) return std::nullopt;  // They differ by a part of a pixel, and the node reads this as equal
    const Mat toDepth = s.depthView.m * s.view.m.inv();
    const int W = s.depthView.w, H = s.depthView.h, w = s.view.w, h = s.view.h;

    const int lo = r.integer(0, 1) ? 100 : r.integer(200, 900), hi = lo + (r.integer(0, 1) ? r.integer(100, 3000) : r.integer(5000, 60000));
    s.config.setDepthThresholds(lo, hi);
    s.config.setCalculationAlgorithm(Algorithm(r.integer(0, 4)));
    s.config.setStepSize(std::array{-1, 1, 2, 3}[r.integer(0, 3)]);
    s.config.setKeypointRadius(r.integer(1, 12));
    if(r.integer(0, 1)) s.config.setBoundingBoxScaleFactor(s.scale = static_cast<float>(r.real(0.3, 1)));
    s.config.setUseSegmentation(s.useMask = r.integer(0, 1));
    s.config.setSegmentationPassthrough(s.withMask = r.integer(0, 1));
    s.config.setCalculateSpatialKeypoints(s.withPoints = r.integer(0, 1));
    const auto algorithm = s.config.getCalculationAlgorithm();
    const int step = s.config.getStepSize() > 0 ? s.config.getStepSize() : algorithm == Algorithm::MODE || algorithm == Algorithm::MEDIAN ? 2 : 1;

    s.depth.create(H, W, CV_16U);
    std::array<int, 12> values{0, 0, lo, hi, 65535, lo + 1, hi - 1};
    for(int i = 7; i < 12; ++i) values[i] = r.integer(lo, hi);
    for(auto& d : cv::Mat_<uint16_t>(s.depth)) d = r.integer(0, 2) ? r.integer(lo, hi) : values[r.integer(0, 11)];

    const int count = r.integer(0, 5);
    const bool hasMask = r.integer(0, 3) != 0;
    s.mask = cv::Mat(h, w, CV_8U, cv::Scalar(255));
    for(int i = 0; i < 25; ++i) {
        const int x = r.integer(0, w - 2), y = r.integer(0, h - 2);
        s.mask(cv::Rect(x, y, std::min(w - x, r.integer(1, 40)), std::min(h - y, r.integer(1, 40)))) = r.integer(0, 5) * (i % 5 ? 1 : 51);
    }
    bool rounding = false;
    const auto inMask = [&](int x, int y, int index) {
        if(!hasMask || !s.useMask) return true;
        const Vec p = toDepth.inv() * Vec(x, y, 1);
        std::set<int> found;
        for(double e : aligned ? std::vector<double>{1e-6} : std::vector<double>{-1e-3, 1e-3})
            for(double f : aligned ? std::vector<double>{1e-6} : std::vector<double>{-1e-3, 1e-3}) {
                const int a = std::floor(p[0] + e), b = std::floor(p[1] + f);
                found.insert(a >= 0 && b >= 0 && a < w && b < h && s.mask.at<uint8_t>(b, a) == index);
            }
        rounding |= found.size() > 1;
        return *found.begin() == 1;
    };
    const auto nearInteger = [](double v) { return std::abs(v - std::round(v)) < 1e-3; };
    struct Planned {
        Outer box;
        std::vector<Vec> points;
    };
    std::vector<Planned> plan;
    for(int i = 0; i < count; ++i) {
        auto& d = s.message->detections.emplace_back();
        const double bw = r.real(3, 0.7 * w), bh = r.real(3, 0.7 * h), cx = r.real(-0.1, 1.1) * w, cy = r.real(-0.1, 1.1) * h,
                     angle = r.integer(0, 1) ? 0 : r.real(-180, 180);
        d.setBoundingBox({dai::Point2f(cx / w, cy / h, true), dai::Size2f(bw / w, bh / h, true), static_cast<float>(angle)}, w, h);
        d.label = r.integer(0, 99), d.confidence = r.real(0, 1), d.labelName = "label " + std::to_string(d.label);
        const Outer o = outer(toDepth, cx, cy, bw * s.scale, bh * s.scale, angle);
        for(double e : {o.x0, o.y0, o.x1, o.y1}) rounding |= nearInteger(e);
        rounding |= o.x0 >= W || o.y0 >= H;  // Completely outside. No rule: the product reads the last column or row
        plan.push_back({o, {}});
        std::vector<dai::Keypoint> points;
        for(int k = r.integer(0, 4); k > 0; --k) {
            const double px = r.real(0, w), py = r.real(0, h);
            points.emplace_back(dai::Point2f(px / w, py / h, true), static_cast<float>(r.real(0, 1)), static_cast<uint32_t>(k), "point");
            plan.back().points.push_back(toDepth * Vec(px, py, 1));
        }
        d.setKeypoints(points);
    }
    // The product does not read the last column and the last row of the circle of a keypoint. No depth there
    const double radius = s.config.getKeypointRadius();
    for(const auto& p : plan)
        for(const auto& c : p.points) {
            rounding |= nearInteger(c[0] + radius) || nearInteger(c[1] + radius);
            for(int y = std::max(0., c[1] - radius); y < std::min<double>(H, c[1] + radius + 1); ++y)
                for(int x = std::max(0., c[0] - radius); x < std::min<double>(W, c[0] + radius + 1); ++x)
                    if(x == std::floor(c[0] + radius) || y == std::floor(c[1] + radius)) s.depth.at<uint16_t>(y, x) = 0;
        }
    const auto read = [&](int x0, int y0, int x1, int y1, int by, const std::function<bool(int, int)>& use) {
        std::vector<int> v;
        for(int y = std::max(0, y0); y < std::min(H, y1); y += by)
            for(int x = std::max(0, x0); x < std::min(W, x1); x += by) {
                const int d = s.depth.at<uint16_t>(y, x);
                if(d > lo && d < hi && use(x, y)) v.push_back(d);
            }
        v.empty() ? ++s.empty : ++s.valid;
        return statistic(v, algorithm);
    };
    for(int i = 0; i < count; ++i) {
        const auto& o = plan[i].box;
        s.z.push_back(read(std::floor(o.x0), std::floor(o.y0), std::floor(o.x1), std::floor(o.y1), step, [&](int x, int y) { return inMask(x, y, i); }));
        s.pointZ.emplace_back();
        for(const auto& c : plan[i].points)
            s.pointZ.back().push_back(read(0, 0, W, H, 1, [&](int x, int y) {
                const double distance = std::hypot(x - c[0], y - c[1]);
                rounding |= std::abs(distance - radius) < 1e-3;
                return distance <= radius && inMask(x, y, i);
            }));
    }
    if(rounding) return std::nullopt;
    if(hasMask) s.message->setCvSegmentationMask(s.mask);
    s.message->transformation = s.view.t;
    s.message->setSequenceNum(r.integer(0, 1000));
    return s;
}
// A pixel (x, y) and its depth z give the point K^-1 * (x, y, 1) * z of the camera. Tolerance: 0.01 px, from the float32 matrices
static void checkPoint(const View& v, const Vec& pixel, double z, const dai::Point3f& p) {
    CHECK_THAT(p.z, WithinAbs(z, 1e-6 * z));
    const Vec ray = (v.m * K).inv() * pixel;
    CHECK_THAT(p.x, WithinAbs(ray[0] / ray[2] * z, 0.01 / 90 * z));
    CHECK_THAT(p.y, WithinAbs(ray[1] / ray[2] * z, 0.01 / 90 * z));
}

TEST_CASE("the depth of a box and of its keypoints is the statistic of exactly their valid pixels") {
    Calculator calculate(true);
    Rand r(1);
    int empty = 0, valid = 0;
    const auto enough = [&] { return empty > 15 && valid > 150; };
    for(int n = 0; n < 250 || (n < 5000 && !enough()); ++n) {  // Goes on until each kind of input was there
        std::optional<Scene> scene;
        while(!scene) scene = randomScene(r);
        const auto& s = *scene;
        CAPTURE(n, s.config.getCalculationAlgorithm(), s.config.getStepSize(), s.useMask, s.view.w, s.view.h);
        auto depth = depthFrame(s.depth, s.depthView);
        depth->setSequenceNum(n);
        const auto [none, out] = calculate(s.config, depth, s.message);
        CHECK(none.empty());
        REQUIRE(out->detections.size() == s.z.size());
        for(size_t i = 0; i < s.z.size(); ++i) {
            const auto& in = s.message->detections[i];
            const auto& d = out->detections[i];
            const auto box = in.getBoundingBox();
            CAPTURE(i);
            checkPoint(s.view, {box.center.x * s.view.w, box.center.y * s.view.h, 1}, s.z[i], d.spatialCoordinates);
            CHECK((d.label == in.label && d.labelName == in.labelName && d.confidence == in.confidence));
            CHECK(std::tuple(d.getCenterX(), d.getCenterY(), d.getWidth(), d.getHeight(), d.getAngle())
                  == std::tuple(in.getCenterX(), in.getCenterY(), in.getWidth(), in.getHeight(), in.getAngle()));
            CHECK(d.getOuterBoundingBox() == in.getOuterBoundingBox());
            const double scale = s.scale;
            const Outer roi = outer(
                Mat::eye(), box.center.x * s.view.w, box.center.y * s.view.h, box.size.width * s.view.w * scale, box.size.height * s.view.h * scale, box.angle);
            const auto& m = d.boundingBoxMapping;
            CHECK(std::max({std::abs(m.roi.x * s.view.w - roi.x0),
                            std::abs(m.roi.y * s.view.h - roi.y0),
                            std::abs((m.roi.x + m.roi.width) * s.view.w - roi.x1),
                            std::abs((m.roi.y + m.roi.height) * s.view.h - roi.y1)})
                  < 1e-3);
            CHECK(std::pair<int, int>(m.depthThresholds.lowerThreshold, m.depthThresholds.upperThreshold) == s.config.getDepthThresholds());
            CHECK(m.calculationAlgorithm == s.config.getCalculationAlgorithm());
            const auto points = d.getKeypoints();
            const auto before = in.getKeypoints();
            REQUIRE(points.size() == (s.withPoints ? before.size() : 0));
            for(size_t k = 0; k < points.size(); ++k) {
                CAPTURE(k);
                checkPoint(s.view,
                           {before[k].imageCoordinates.x * s.view.w, before[k].imageCoordinates.y * s.view.h, 1},
                           s.pointZ[i][k],
                           points[k].spatialCoordinates);
                CHECK(dist(points[k].imageCoordinates, before[k].imageCoordinates) == 0);
                CHECK((points[k].confidence == before[k].confidence && points[k].label == before[k].label && points[k].labelName == before[k].labelName));
            }
        }
        CHECK(out->getMaskData() == (s.withMask ? s.message->getMaskData() : std::nullopt));
        empty += s.empty, valid += s.valid;
    }
    CHECK(enough());
}

TEST_CASE("the record of a region is the statistic of exactly its valid pixels") {
    Calculator calculate(false);
    Rand r(1);
    int outside = 0;
    for(int n = 0; n < 100; ++n) {
        View v = randomView(r);
        if(r.integer(0, 1)) v.tilt(r.real(-1e-3, 1e-3));
        const int W = v.w, H = v.h;
        cv::Mat depth(H, W, CV_16U);
        const bool wide = r.integer(0, 1);
        for(auto& d : cv::Mat_<uint16_t>(depth)) d = r.integer(0, 3) * (wide ? 9000 : 500) + (r.integer(0, 1) ? r.integer(0, 499) : 0);
        std::vector<Roi> rois;
        std::vector<Outer> pixels;
        std::vector<bool> over;
        for(int i = r.integer(1, 4); i > 0; --i) {
            const int x0 = r.integer(0, W - 1), y0 = r.integer(0, H - 1), x1 = r.integer(x0 + 1, W), y1 = r.integer(y0 + 1, H);
            Roi roi;
            roi.roi = dai::Rect(x0, y0, x1 - x0, y1 - y0, false);
            if(r.integer(0, 1))
                roi.roi =
                    dai::Rect(static_cast<float>(x0) / W, static_cast<float>(y0) / H, static_cast<float>(x1 - x0) / W, static_cast<float>(y1 - y0) / H, true);
            roi.depthThresholds = {static_cast<uint32_t>(r.integer(0, 2) * 500),
                                   static_cast<uint32_t>(r.integer(0, 5) ? r.integer(1500, 30000) : 1001)};  // Equal to values of the picture
            roi.calculationAlgorithm = Algorithm(r.integer(0, 4));
            roi.stepSize = std::array{-1, 1, 2, 3}[r.integer(0, 3)];
            over.push_back(r.integer(0, 2) == 0);
            if(over.back()) {
                const bool right = r.integer(0, 1);  // Over the right or the bottom border
                (right ? roi.roi.width : roi.roi.height) = r.real(1.01, 3) * (roi.roi.isNormalized() ? 1 : right ? W : H);
            }
            rois.push_back(roi);
            pixels.push_back({static_cast<double>(x0), static_cast<double>(y0), static_cast<double>(x1), static_cast<double>(y1)});
        }
        Config config;
        config.setROIs({rois.begin(), rois.end() - 1});
        config.addROI(rois.back());
        const auto [records, boxes] = calculate(config, depthFrame(depth, v));
        CHECK(boxes->detections.empty());
        REQUIRE(records.size() == rois.size());
        for(size_t i = 0; i < rois.size(); ++i) {
            if(over[i]) {
                CHECK(dai::utility::serialize(records[i]) == dai::utility::serialize(dai::SpatialLocations()));
                ++outside;
                continue;
            }
            const auto a = rois[i].calculationAlgorithm;
            const int step = rois[i].stepSize > 0 ? rois[i].stepSize : a == Algorithm::MODE || a == Algorithm::MEDIAN ? 2 : 1;
            std::vector<int> valid;
            const Outer& o = pixels[i];
            for(int y = o.y0; y < o.y1; y += step)
                for(int x = o.x0; x < o.x1; x += step) {
                    const uint32_t d = depth.at<uint16_t>(y, x);
                    if(d > rois[i].depthThresholds.lowerThreshold && d < rois[i].depthThresholds.upperThreshold) valid.push_back(d);
                }
            const auto& s = records[i];
            CAPTURE(n, i, a, step, valid.size());
            CHECK(s.depthAveragePixelCount == valid.size());
            CHECK_THAT(s.depthAverage, WithinAbs(statistic(valid, Algorithm::AVERAGE), 1e-7 * 65535));  // float32
            CHECK(s.depthMin == statistic(valid, Algorithm::MIN));
            CHECK(s.depthMax == statistic(valid, Algorithm::MAX));
            CHECK(s.depthMedian == (a == Algorithm::MEDIAN ? statistic(valid, a) : 0));
            CHECK(s.depthMode == (a == Algorithm::MODE ? statistic(valid, a) : 0));
            checkPoint(v, {(o.x0 + o.x1) / 2, (o.y0 + o.y1) / 2, 1}, statistic(valid, a), s.spatialCoordinates);
            CHECK(dai::utility::serialize(s.config) == dai::utility::serialize(rois[i]));
        }
    }
    CHECK(outside > 10);
}

struct Flat {  // A 100 x 100 picture
    View v;
    Config config;
    Flat() {
        v.crop(0, 0, 100, 100);
        config.setCalculationAlgorithm(Algorithm::MAX);
        config.setDepthThresholds(0, 65535);
    }
    std::vector<dai::SpatialImgDetection> locate(const cv::Mat& depth, const std::vector<dai::ImgDetection>& detections) {
        return locate(depthFrame(depth, v), detections);
    }
    std::vector<dai::SpatialImgDetection> locate(const std::shared_ptr<dai::ImgFrame>& frame, const std::vector<dai::ImgDetection>& detections) {
        auto message = std::make_shared<dai::ImgDetections>();
        message->transformation = v.t;
        message->detections = detections;
        return Calculator(true)(config, frame, message).second->detections;
    }
};
static dai::ImgDetection box(float x0 = 0.4f, float y0 = 0.4f, float x1 = 0.6f, float y1 = 0.6f) {
    dai::ImgDetection d;
    d.setBoundingBox({dai::Rect(dai::Point2f(x0, y0), dai::Point2f(x1, y1), true)});
    return d;
}
static const cv::Mat flat(100, 100, CV_16U, cv::Scalar(1000));

TEST_CASE("the initial config is valid until a message comes, and the last message stays valid") {
    Config first, second;
    Roi a, b;
    a.roi = dai::Rect(0, 0, 10, 10, false), b.roi = dai::Rect(0, 0, 20, 30, false);
    a.stepSize = b.stepSize = 1;
    first.addROI(a), second.addROI(b);
    Calculator calculate(false, first);
    const auto pixels = [&] { return calculate(first, depthFrame(flat, Flat().v)).first.at(0).depthAveragePixelCount; };
    CHECK(pixels() == 100);
    CHECK(pixels() == 100);
    calculate.node->inputConfig.send(std::make_shared<Config>(second));
    pixels();  // The node can be in the wait for this picture already, with the old config
    CHECK(pixels() == 600);
    CHECK(pixels() == 600);
}
TEST_CASE("a depth picture with a camera model that is aligned gives the same result as one with an equal model") {
    Rand r(1);
    cv::Mat depth(100, 100, CV_16U);
    for(auto& d : cv::Mat_<uint16_t>(depth)) d = r.integer(500, 9000);
    auto d = box();
    d.setKeypoints(std::vector<dai::Keypoint>{dai::Keypoint(dai::Point2f(0.5f, 0.5f, true))});
    const auto result = [&](float shift) {  // Of the picture, in pixels. A box and a circle with their edges on whole pixels read other pixels after each shift
        Flat scene;
        scene.config.setCalculationAlgorithm(Algorithm::AVERAGE), scene.config.setKeypointRadius(5);
        const auto frame = depthFrame(depth, scene.v);
        frame->transformation.setIntrinsicMatrix({{{120, 0, 71 + shift}, {0, 90, 40}, {0, 0, 1}}});
        REQUIRE(scene.v.t.isAlignedTo(frame->transformation));
        return dai::utility::serialize(scene.locate(frame, {d}));
    };
    CHECK(result(0.1f) == result(0));
    CHECK(result(-0.1f) == result(0));
}

static float depthOfPoint(int x, int y) {  // Of a keypoint at (50, 50) with the radius 5. Only the pixel (x, y) has the depth 2000, all others 1000
    cv::Mat depth = flat.clone();
    depth.at<uint16_t>(y, x) = 2000;
    auto d = box();
    d.setKeypoints(std::vector<dai::Keypoint>{dai::Keypoint(dai::Point2f(0.5f, 0.5f, true))});
    Flat scene;
    scene.config.setKeypointRadius(5);
    return scene.locate(depth, {d}).at(0).getKeypoints().at(0).spatialCoordinates.z;
}
TEST_CASE("on its left and its upper side, the circle of a keypoint has the pixels up to the distance of the radius, and no others") {
    CHECK((depthOfPoint(45, 50) == 2000 && depthOfPoint(50, 45) == 2000 && depthOfPoint(47, 54) == 2000 && depthOfPoint(46, 47) == 2000));
    CHECK((depthOfPoint(45, 49) == 1000 && depthOfPoint(46, 46) == 1000));
}

TEST_CASE("a message of a wrong type is skipped") {
    Config config;
    Roi roi;
    roi.roi = dai::Rect(0, 0, 10, 10, false);
    config.addROI(roi);
    const auto good = depthFrame(flat, Flat().v);
    Calculator calculate(false, config);
    calculate.depth->send(numbered(1));
    calculate.depth->send(frameOf(cv::Mat(100, 100, CV_8U)));
    calculate.node->inputConfig.send(numbered(1));
    CHECK(calculate(config, good).first.size() == 1);
    Calculator waiting(false);
    waiting.node->inputConfig.send(numbered(1));  // The next picture uses the initial config, which has no region
    waiting.configs = false;
    CHECK(waiting(config, good).first.empty());
}
TEST_CASE("a step of half of the picture or a picture without a camera model stops the pipeline, and the error names the picture") {
    const dai::ImgTransformation unknown;
    const auto result = [](int w,
                           int h,
                           int step,
                           std::optional<int> boxes,
                           const dai::ImgTransformation* depthModel = nullptr,
                           const std::optional<dai::ImgTransformation>* boxModel = nullptr) {
        View v;
        v.crop(0, 0, w, h);
        Config config;
        Roi roi;
        roi.roi = dai::Rect(0, 0, 1, 1, true);
        roi.stepSize = step;
        config.setStepSize(step);
        if(!boxes) config.addROI(roi);
        const auto depth = depthFrame(flat(cv::Rect(0, 0, w, h)), v);
        if(depthModel) depth->transformation = *depthModel;
        const auto message = std::make_shared<dai::ImgDetections>();
        message->detections.assign(boxes.value_or(0), box());
        message->transformation = boxModel ? *boxModel : v.t;
        const auto [a, b] = Calculator(boxes.has_value())(config, depth, boxes ? message : nullptr);
        return a.size() + b->detections.size();
    };
    const auto boxes = GENERATE(std::optional<int>(), std::optional<int>(1));
    CHECK((result(8, 100, 3, boxes) == 1 && result(100, 8, 3, boxes) == 1));
    CHECK_THAT(errorOf([&] { result(8, 100, 4, boxes); }), ContainsSubstring("8x100"));
    CHECK_THAT(errorOf([&] { result(100, 8, 4, boxes); }), ContainsSubstring("100x8"));
    CHECK_THAT(errorOf([&] { result(100, 100, 1, boxes, &unknown); }), ContainsSubstring("DepthFrame"));
    CHECK_THAT(errorOf([&] { result(100, 100, 1, 0, &unknown); }), ContainsSubstring("DepthFrame"));
    for(const auto& model : {std::optional<dai::ImgTransformation>(), std::optional(unknown)})
        CHECK_THAT(errorOf([&] { result(100, 100, 1, 0, nullptr, &model); }), ContainsSubstring("ImgDetections"));
}

TEST_CASE("a setting outside of its range is refused and changes nothing") {
    Config c;
    c.setStepSize(7);
    const auto before = dai::utility::serialize(c);
    for(const int step : {0, -2}) CHECK_THROWS_AS(c.setStepSize(step), std::invalid_argument);
    CHECK_THROWS_AS(c.setKeypointRadius(0), std::invalid_argument);
    CHECK_THROWS_AS(c.setDepthThresholds(5, 5), std::invalid_argument);
    CHECK_THROWS_AS(c.setBoundingBoxScaleFactor(0), std::invalid_argument);
    CHECK(dai::utility::serialize(c) == before);
}
