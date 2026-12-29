#include <depthai/pipeline/datatype/ImgAnnotations.hpp>

#include "parser_law.hpp"
using namespace dai::beta;
using Points = dai::PointsAnnotationType;
using ColorOf = std::array<float, 4>;

static ColorOf color(const dai::Color& c) {
    return {c.r, c.g, c.b, c.a};
}
template <class M>
static M stamped(Rand& r, M m) {
    m.setSequenceNum(r.integer(1, 1 << 30));
    m.setTimestamp(std::chrono::steady_clock::time_point(std::chrono::microseconds(r.integer(1, 1 << 30))));
    m.setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::microseconds(r.integer(1, 1 << 30))));
    m.transformation = dai::ImgTransformation(r.integer(1, 2000), r.integer(1, 2000));
    return m;
}
template <class M>
static dai::ImgAnnotation drawing(const M& m) {
    const auto shown = std::get<std::shared_ptr<dai::ImgAnnotations>>(m.getVisualizationMessage());
    CHECK(shown->getSequenceNum() == m.getSequenceNum());
    CHECK(shown->getTimestamp() == m.getTimestamp());
    REQUIRE(shown->annotations.size() == 1);
    return shown->annotations[0];
}
static std::vector<std::array<float, 2>> random2d(Rand& r, size_t n) {
    std::vector<std::array<float, 2>> v(n);
    for(auto& p : v) p = {static_cast<float>(r.real(0, 1)), static_cast<float>(r.real(0, 1))};
    return v;
}
static std::vector<dai::Point2f> normalized(const std::vector<std::array<float, 2>>& v) {
    std::vector<dai::Point2f> points;
    for(const auto& p : v) points.emplace_back(p[0], p[1], true);
    return points;
}
static void check(const dai::PointsAnnotation& a, Points type, const std::vector<std::array<float, 2>>& points) {
    CHECK((a.type == type && a.thickness > 0 && a.outlineColor.a > 0));
    REQUIRE(a.points.size() == points.size());
    for(size_t i = 0; i < points.size(); ++i) CHECK((a.points[i].x == points[i][0] && a.points[i].y == points[i][1] && a.points[i].isNormalized()));
}

template <class M>
static void checkTexts(M m, const std::vector<std::string>& lines) {
    const double h = m.transformation->getSize().second;
    const auto a = drawing(m);
    CHECK((a.circles.empty() && a.points.empty()));
    REQUIRE(a.texts.size() == lines.size());
    for(size_t i = 0; i < lines.size(); ++i) {
        const auto& t = a.texts[i];
        CHECK(t.text == lines[i]);
        CHECK((t.fontSize > 0 && t.textColor.a > 0 && t.position.isNormalized()));
        if(i > 0) CHECK(t.position.y - a.texts[i - 1].position.y >= t.fontSize / h - 1e-6);  // Up to 8 roundings of 1.2e-7: float32 below 4
    }
    for(const auto& nowhere : {std::optional<dai::ImgTransformation>(), {dai::ImgTransformation(0, 5)}, {dai::ImgTransformation(5, 0)}}) {
        m.transformation = nowhere;
        CHECK(std::holds_alternative<std::monostate>(m.getVisualizationMessage()));
    }
}
TEST_CASE("classes and predictions are drawn as lines of text, one below the other: the best five classes, all predictions") {
    const unsigned seed = seeds(20);
    Rand r(seed);
    const auto format = [](const char* f, auto... values) {
        char text[64];
        std::snprintf(text, sizeof text, f, values...);
        return std::string(text);
    };
    auto classes = stamped(r, Classifications{});
    auto predictions = stamped(r, Predictions{});
    classes.scores = randomFloats(r, seed % 9, 0, 1);
    std::sort(classes.scores.rbegin(), classes.scores.rend());  // As the parsers emit them (Classifications.hpp)
    std::vector<std::string> best, all;
    for(const float score : classes.scores) {
        classes.classes.push_back("c" + std::to_string(all.size()));
        if(best.size() < 5) best.push_back(format("%s %.0f%%", classes.classes.back().c_str(), score * 100));
        predictions.predictions.emplace_back().prediction = static_cast<float>(r.real(-99, 99));
        all.push_back(format("%.2f", predictions.predictions.back().prediction));
    }
    checkTexts(classes, best);
    checkTexts(predictions, all);
    if(!all.empty()) return;
    CHECK_THROWS_AS(predictions.getFirstPrediction(), std::runtime_error);
    CHECK_THROWS_AS(classes.getTopClass(), std::runtime_error);
    CHECK_THROWS_AS(classes.getTopScore(), std::runtime_error);
}

TEST_CASE("keypoints, edges and lines are drawn where they are") {
    Rand r(seeds(20));
    const auto at = random2d(r, r.integer(2, 12));
    std::vector<dai::Keypoint> points;
    for(const auto& p : at) points.emplace_back().imageCoordinates = {p[0], p[1], 0};
    std::vector<dai::Edge> edges;
    auto lines = stamped(r, Lines{});
    for(uint32_t i = r.integer(1, static_cast<int>(at.size()) - 1); i > 0; --i) {
        edges.push_back({i, i - 1});
        lines.lines.emplace_back(), lines.lines.back().startPoint = {at[i][0], at[i][1], true},
                                    lines.lines.back().endPoint = {at[i - 1][0], at[i - 1][1], true};
    }
    Keypoints separate, together;
    separate.setKeypoints(points), separate.setEdges(edges);
    together.setKeypoints(points, edges);
    for(const auto& m : {stamped(r, separate), stamped(r, together)}) {
        CHECK(m.getEdges() == edges);
        const auto a = drawing(m).points, onlyLines = drawing(lines).points;
        REQUIRE((a.size() == 1 + edges.size() && onlyLines.size() == edges.size()));
        check(a[0], Points::POINTS, at);
        for(size_t i = 0; i < edges.size(); ++i)
            for(const auto& line : {a[1 + i], onlyLines[i]}) check(line, Points::LINE_STRIP, {at[edges[i][0]], at[edges[i][1]]});
    }
}

static cv::Mat palette(int map) {
    cv::Mat ramp(1, 256, CV_8U), colors;
    for(int i = 0; i < 256; ++i) ramp.at<uint8_t>(i) = static_cast<uint8_t>(i);
    cv::applyColorMap(ramp, colors, map);
    return colors;
}
TEST_CASE("clusters are drawn as points, each cluster in its own colour of the OpenCV rainbow") {
    const auto rainbow = palette(cv::COLORMAP_RAINBOW);
    std::set<ColorOf> all, used;
    for(int i = 0; i < 256; ++i) {
        const auto& bgr = rainbow.at<cv::Vec3b>(i);  // depthai-nodes gives the BGR colour of OpenCV as RGB
        all.insert({bgr[0] / 255.f, bgr[1] / 255.f, bgr[2] / 255.f, 1});
    }
    Rand r(1);
    const int n = GENERATE(0, 1, 2, 7, 127, 128, 255);
    auto m = stamped(r, Clusters{});
    std::vector<std::vector<std::array<float, 2>>> at(n);
    for(auto& points : at) m.clusters.emplace_back().points = normalized(points = random2d(r, r.integer(0, 5)));
    CHECK(std::get<std::shared_ptr<dai::ImgAnnotations>>(m.getVisualizationMessage())->getTimestampDevice() == m.getTimestampDevice());
    const auto a = drawing(m).points;
    REQUIRE(a.size() == size_t(n));
    size_t exact = 0;
    for(int i = 0; i < n; ++i) {
        check(a[i], Points::POINTS, at[i]);
        const auto got = color(a[i].outlineColor);
        CHECK(used.insert(got).second);
        CHECK(std::any_of(all.begin(), all.end(), [&](const ColorOf& c) {
            return std::equal(c.begin(), c.end(), got.begin(), [](float x, float y) { return std::abs(x - y) < 1.5f / 255; });
        }));
        exact += all.count(got);
    }
    CHECK(exact * 10 >= used.size() * 9);  // Some values are a half before they are rounded: there a CPU with FMA can give the next step
    m.clusters.resize(256);
    CHECK_THROWS_AS(m.getVisualizationMessage(), std::runtime_error);
}

TEST_CASE("a map is drawn with the OpenCV colours of its values, 0..1 or 0..255") {
    Rand r(seeds(20));
    const auto plasma = palette(cv::COLORMAP_PLASMA);
    const int w = r.integer(1, 30), h = r.integer(1, 30), kind = r.integer(0, 2);
    auto values = kind == 0 ? randomFloats(r, w * h, 0, 1) : randomFloats(r, w * h, 1, 256);
    if(kind == 1) values[0] = 1;
    if(kind == 2)
        for(const float special : {NAN, INFINITY, -INFINITY, 3e9f, -3e9f, 8.4e6f, -1.5f, 0.f, 1.f}) values[r.g() % values.size()] = special;
    const bool scaled = std::any_of(values.begin(), values.end(), [](float v) { return v < 1; });  // depthai-nodes: np.any(mask < 1)
    auto m = stamped(r, Map2D(values, w, h));
    const bool placed = r.integer(0, 1);
    if(!placed) m.transformation.reset();
    const auto frame = std::get<std::shared_ptr<dai::ImgFrame>>(m.getVisualizationMessage());
    CHECK((frame->getWidth() == unsigned(w) && frame->getHeight() == unsigned(h) && frame->getStride() == unsigned(3 * w)));
    CHECK(frame->getType() == dai::ImgFrame::Type::BGR888i);
    CHECK(
        (frame->getSequenceNum() == m.getSequenceNum() && frame->getTimestamp() == m.getTimestamp() && frame->getTimestampDevice() == m.getTimestampDevice()));
    CHECK(frame->transformation.getSize() == (placed ? *m.transformation : dai::ImgFrame().transformation).getSize());
    cv::Mat expected(h, w, CV_8UC3);
    for(int i = 0; i < w * h; ++i) {
        const double v = scaled ? values[i] * 255 : values[i];
        expected.at<cv::Vec3b>(i / w, i % w) =
            plasma.at<cv::Vec3b>(std::abs(v) < 2147483648. ? static_cast<int>(v) & 255 : 0);  // As NumPy converts float to uint8 on x86
    }
    const auto data = frame->getData();
    REQUIRE(data.size() == size_t(3 * w * h));
    CHECK(std::equal(data.begin(), data.end(), expected.datastart));
}

template <class M>
static M moved(M m, const dai::ImgTransformation& target) {
    M nowhere = m;
    nowhere.transformation.reset();
    CHECK_THROWS_AS(nowhere.transformTo(target), std::runtime_error);
    const auto before = dai::utility::serialize(m);
    const M out = m.transformTo(target);
    CHECK((out.transformation && out.transformation->isEqualTransformation(target)));
    CHECK((out.getSequenceNum() == m.getSequenceNum() && out.getTimestamp() == m.getTimestamp()));
    CHECK(dai::utility::serialize(m) == before);
    return out;
}
TEST_CASE("transformTo() moves the points of a message into the other image and keeps everything else") {
    Rand r(seeds(20));
    const int W = r.integer(200, 900), H = r.integer(200, 900), w = r.integer(50, W - 50), h = r.integer(50, H - 50), x0 = r.integer(1, W - w),
              y0 = r.integer(1, H - h);
    const dai::ImgTransformation source(W, H);
    auto target = source;
    target.addCrop(x0, y0, w, h).addScale(2, 3);
    const auto at = random2d(r, 6);
    // 4 roundings (p * W, the scale, the crop, the division) of at most 1.7e-4 px of the new image, which has 2 w x 3 h px and coordinates below 2700
    const auto same = [&](float x, float y, const std::array<float, 2>& p) {
        CHECK_THAT(x, WithinAbs((p[0] * W - x0) / w, 6.8e-4 / (2 * w)));
        CHECK_THAT(y, WithinAbs((p[1] * H - y0) / h, 6.8e-4 / (3 * h)));
    };
    const auto with = [&](auto m) { return m = stamped(r, m), m.transformation = source, m; };

    Clusters clusters;
    clusters.clusters.resize(2), clusters.clusters[1].points = normalized(at), clusters.clusters[1].label = 3;
    const auto c = moved(with(clusters), target);
    REQUIRE((c.clusters.size() == 2 && c.clusters[1].points.size() == at.size() && c.clusters[1].label == 3));
    Lines lines;
    Keypoints keypoints;
    std::vector<dai::Keypoint> points;
    for(const auto& p : at) {
        lines.lines.emplace_back(), lines.lines.back().startPoint = {p[0], p[1], true}, lines.lines.back().endPoint = {p[1], p[0], true};
        points.emplace_back().imageCoordinates = {p[0], p[1], 0};
    }
    keypoints.setKeypoints(points, {{0, 5}, {2, 1}});
    const auto l = moved(with(lines), target);
    const auto k = moved(with(keypoints), target);
    CHECK(k.getEdges() == keypoints.getEdges());
    for(size_t i = 0; i < at.size(); ++i) {
        same(c.clusters[1].points[i].x, c.clusters[1].points[i].y, at[i]);
        same(l.lines.at(i).startPoint.x, l.lines[i].startPoint.y, at[i]);
        same(l.lines[i].endPoint.x, l.lines[i].endPoint.y, {at[i][1], at[i][0]});
        same(k.getPoints2f().at(i).x, k.getPoints2f()[i].y, at[i]);
    }
    Classifications classes;
    classes.classes = {"a", "b"}, classes.scores = {.7f, .3f};
    const auto sameClasses = moved(with(classes), target);
    CHECK((sameClasses.classes == classes.classes && sameClasses.scores == classes.scores));
    Predictions predictions;
    predictions.predictions.emplace_back().prediction = 5;
    CHECK(moved(with(predictions), target).getFirstPrediction() == 5);
    CHECK(moved(with(Map2D({1, 2, 3}, 3, 1)), target).getMap() == Floats{1, 2, 3});
}
