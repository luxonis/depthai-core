#include "filter_model.hpp"

namespace {

struct Scene {
    Round in;
    Config config;
    std::optional<View> reference;
    Masks visible;
};

unsigned runs(unsigned n) {
    return n * fromEnvironment("LAW_SEEDS", 1);
}

View camera(Rand& r, bool random) {
    if(!random) return {64, 32, {{{32, 0, 32}, {0, 32, 16}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(0, 0, 0)};
    std::vector<float> distortion;
    if(r.integer(0, 2) == 0) {
        const float k1 = static_cast<float>(r.real(-.05, .3)), k2 = static_cast<float>(r.real(-.01, .05)), p1 = static_cast<float>(r.real(-.01, .01)),
                    p2 = static_cast<float>(r.real(-.01, .01));
        distortion = {k1, k2, p1, p2, static_cast<float>(r.real(0, .02))};
    }
    const double roll = r.integer(0, 2) ? r.real(-3.14, 3.14) : r.integer(0, 4) * std::acos(0.0);
    const bool back = r.integer(0, 9) == 0;
    const float fx = static_cast<float>(r.real(50, 70)), cx = static_cast<float>(r.real(40, 56)), fy = static_cast<float>(r.real(50, 70)),
                cy = static_cast<float>(r.real(25, 35));
    const double yaw = (back ? 3.14 : 0) + r.real(-.3, .3), pitch = r.real(-.3, .3);
    View v(97,
           61,
           {{{fx, 0, cx}, {0, fy, cy}, {0, 0, 1}}},
           dai::CameraModel::Perspective,
           distortion,
           pose(yaw, pitch, roll, static_cast<float>(r.real(-50, 50))));
    if(r.integer(0, 1)) {
        const int x = r.integer(0, 20), y = r.integer(-5, 10), w = r.integer(60, 100);
        v.addCrop(x, y, w, r.integer(40, 70));
    }
    if(r.integer(0, 1)) {
        const float sx = static_cast<float>(r.real(.5, 2));
        v.addScale(sx, static_cast<float>(r.real(.5, 2)));
    }
    return v;
}

Scene scene(Rand& r, bool randomCameras) {
    Scene s;
    const auto on = [&r] { return r.integer(0, 2) == 0; };
    const auto pick = [&r](const std::vector<float>& v) { return v[r.integer(0, static_cast<int>(v.size()) - 1)]; };
    const auto mode = static_cast<Mode>(r.integer(0, 2));
    const int best = r.integer(0, 9) ? 8 : 0;
    const View world = camera(r, false);
    if(randomCameras || r.integer(0, 1)) s.reference = camera(r, randomCameras);
    std::vector<Box> objects(r.integer(0, 5));
    std::vector<unsigned> labels;
    for(auto& o : objects) {
        const double w = 2 * r.integer(1, 10), h = 2 * r.integer(1, 8), x = r.integer(0, 64), y = r.integer(0, 32);
        const double angle = randomCameras ? (on() ? r.real(38, 44) : r.real(-400, 400)) : r.integer(0, 5) ? 90. * r.integer(-3, 3) : 45. * r.integer(-3, 3);
        o = {x, y, w, h, angle};
        if(&o != &objects[0] && on()) o = {objects[0].x + r.integer(0, 4), objects[0].y, w, objects[0].h, objects[0].angle};
        labels.push_back(r.integer(0, 3) / 2);
    }
    const auto& target = s.reference ? *s.reference : world;
    Expected unused;
    const int most = !randomCameras && r.integer(0, 39) == 0 ? 300 : 8;
    const int keys = r.integer(1, 3);
    for(int k = 0; k < keys; ++k) {
        const View view = randomCameras && r.integer(0, 5) ? camera(r, true) : target;
        const double w = view.getSize().first, h = view.getSize().second;
        const Path toCamera(target, view);
        auto message = std::make_shared<dai::ImgDetections>();
        message->setTransformation(view);
        for(int n = 0, count = objects.empty() ? 0 : r.integer(0, most); n < count; ++n) {
            const int which = r.integer(0, static_cast<int>(objects.size()) - 1);
            Box b = objects[which];
            if(on()) {
                const double dx = r.integer(-2, 2), dy = r.integer(-2, 2), dw = 2 * r.integer(0, 2);
                b = {b.x + dx, b.y + dy, b.w + dw, b.h, b.angle + (randomCameras ? r.real(-30, 30) : 0)};
            }
            if(randomCameras) {
                Quad q = corners(b);
                bool forward = true;
                for(auto& p : q) {
                    const auto mapped = toCamera(p);
                    forward = forward && mapped;
                    p = mapped.value_or(p);
                }
                if(forward) b = tightest(q, unused);
            }
            dai::ImgDetection d;
            d.label = labels[which];
            d.labelName = std::to_string(k) + ":" + std::to_string(n);
            d.confidence = r.integer(0, 20) ? r.integer(0, best) / 8.f : mode == Mode::AVERAGE || on() ? 1.5f : -1.f;
            const auto outer = bounds(corners(b));
            const int form = r.integer(0, 3);
            if(form == 0) {
                d.xmin = static_cast<float>(outer[0] / w), d.ymin = static_cast<float>(outer[1] / h), d.xmax = static_cast<float>(outer[2] / w),
                d.ymax = static_cast<float>(outer[3] / h);
            } else if(form == 1) {
                d.setBoundingBox({dai::Point2f(static_cast<float>(b.x), static_cast<float>(b.y), false),
                                  dai::Size2f(static_cast<float>(b.w), static_cast<float>(b.h), false),
                                  static_cast<float>(b.angle)});
            } else {
                d.setBoundingBox({dai::Point2f(static_cast<float>(b.x / w), static_cast<float>(b.y / h), true),
                                  dai::Size2f(static_cast<float>(b.w / w), static_cast<float>(b.h / h), true),
                                  static_cast<float>(b.angle)},
                                 static_cast<unsigned>(w),
                                 static_cast<unsigned>(h));
            }
            if(on()) {
                const float x = static_cast<float>(r.real(-4, 5));
                d.setKeypoints(std::vector<dai::Keypoint>{dai::Keypoint(x, static_cast<float>(r.real(0, 1)), 0, .5f),
                                                          dai::Keypoint(static_cast<float>(b.x / w), static_cast<float>(b.y / h), 0, .7f)});
            }
            message->detections.push_back(d);
        }
        if(on()) {
            const int mw = 1 << r.integer(0, 6), mh = randomCameras ? r.integer(1, 33) : 1 << r.integer(0, 5);
            std::vector<std::uint8_t> mask(static_cast<std::size_t>(mw) * mh);
            for(auto& m : mask) m = r.integer(0, 3) ? r.integer(0, static_cast<int>(message->detections.size()) + 1) : 255;
            message->setSegmentationMask(mask, mw, mh);
        }
        s.in.push_back(message);
    }
    if(keys > 1 && !s.reference) s.reference = world;
    auto& c = s.config;
    const auto limit = [&r] { return r.integer(0, 5) == 0; };
    const auto side = [&] { return (objects.empty() ? 8.f : static_cast<float>(r.integer(0, 1) ? objects[0].w : objects[0].h)) + (randomCameras ? .5f : 0); };
    if(limit()) {
        const std::size_t count = r.integer(0, 4) ? 1 : 0;
        c.labelsToKeep = std::vector<std::uint32_t>(count, r.integer(0, 1));
    }
    if(limit()) c.labelsToReject = std::vector<std::uint32_t>{static_cast<std::uint32_t>(r.integer(0, 5))};
    if(limit()) c.minConfidence = pick({.125f, .5f});
    if(limit()) c.maxConfidence = pick({.75f, .875f});
    if(limit()) c.minWidth = side();
    if(limit()) c.maxWidth = c.minWidth + side();
    if(limit()) c.minHeight = side();
    if(limit()) c.maxHeight = c.minHeight + side();
    if(limit()) c.minArea = side() * side();
    if(limit()) c.maxArea = c.minArea + side() * side();
    if(limit()) {
        const float x = static_cast<float>(r.integer(0, 20)), y = static_cast<float>(r.integer(0, 10)), w = static_cast<float>(r.integer(10, 60));
        c.regionOfInterest = dai::Rect(x, y, w, static_cast<float>(r.integer(10, 40)), false);
    }
    if(on()) c.maxDetections = r.integer(0, 4);
    c.sortByConfidence = on();
    c.suppressWithinInputs = on();
    c.overlapMode = mode;
    c.overlapIouThreshold = pick({0, .25f, .4f, .5f, 1, 1.5f});
    return s;
}

void addVisibility(Rand& r, Scene& s) {
    const View target = s.reference.value_or(*s.in[0]->transformation);
    for(std::size_t k = 0; k < s.in.size(); ++k) {
        s.visible.push_back(nullptr);
        if(r.integer(0, 3) == 0) continue;
        const int width = target.getSize().first, height = target.getSize().second, stride = width + r.integer(0, 9), offset = r.integer(0, 9);
        std::vector<std::uint8_t> data(offset + stride * height, 255);
        const double a = r.real(0, 6.28), limit = r.real(-10, 10);
        const bool sparse = r.integer(0, 1);
        for(int y = 0; y < height; ++y)
            for(int x = 0; x < width; ++x) {
                const bool on = sparse ? r.integer(0, 60) == 0 : std::cos(a) * (x - width * .5) + std::sin(a) * (y - height * .5) > limit;
                data[offset + y * stride + x] = on ? r.integer(1, 255) : 0;
            }
        auto mask = std::make_shared<dai::ImgFrame>();
        mask->setType(dai::ImgFrame::Type::GRAY8).setWidth(width).setHeight(height).setStride(stride).setData(data);
        mask->fb.p1Offset = offset;
        mask->setTransformation(target);
        s.visible.back() = mask;
    }
}

}  // namespace

TEST_CASE("the filter keeps, joins, limits, counts and sorts detections exactly as its documentation says") {
    Pool pool;
    int averaged = 0, suppressed = 0, refused = 0, kept = 0, skipped = 0;
    for(unsigned seed = 0; seed < runs(350); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        const auto s = scene(r, false);
        if(!s.reference && !s.config.hasGeometryFilters() && !(s.config.suppressWithinInputs && s.config.overlapMode != Mode::OFF)) {
            for(const auto& m : s.in) m->transformation.reset();
            for(auto& d : s.in[0]->detections) d.boundingBox.reset(), d.xmin = d.ymin = d.xmax = d.ymax = 0;
        }
        const auto e = compare(pool, s.in, s.config, s.reference, {}, 1e-4);
        const bool compared = e.margin >= 1e-4;
        skipped += !compared;
        averaged += compared && e.averaged > 0, suppressed += compared && e.suppressed > 0, refused += compared && e.refused > 0;
        kept += compared && !e.items.empty();
    }
    UNSCOPED_INFO(averaged << " " << suppressed << " " << refused << " " << kept << " " << skipped);
    REQUIRE((averaged > 5 && suppressed > 18 && refused > 44 && kept > 66 && skipped < static_cast<int>(runs(70))));
}

TEST_CASE("boxes, keypoints and masks of rotated, cropped, scaled and distorted cameras are filtered in the picture of the reference") {
    Pool pool;
    int averaged = 0, suppressed = 0, refused = 0, kept = 0, skipped = 0, behind = 0;
    for(unsigned seed = 0; seed < runs(200); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        const auto s = scene(r, true);
        const auto e = compare(pool, s.in, s.config, s.reference, {}, 5e-3);
        const bool compared = e.margin >= 5e-3;
        skipped += !compared;
        averaged += compared && e.averaged > 0, suppressed += compared && e.suppressed > 0, refused += compared && e.refused > 0;
        kept += compared && !e.items.empty(), behind += compared && e.behind > 0;
    }
    UNSCOPED_INFO(averaged << " " << suppressed << " " << refused << " " << kept << " " << skipped << " " << behind);
    REQUIRE((averaged > 0 && suppressed > 3 && refused > 15 && kept > 13 && skipped < static_cast<int>(runs(150)) && behind > 6));
}

TEST_CASE("the visible share of a box removes it, selects the leader and is a weight of the average") {
    Pool pool;
    int hidden = 0, kept = 0, skipped = 0;
    for(unsigned seed = 0; seed < runs(80); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        auto s = scene(r, seed % 2);
        addVisibility(r, s);
        const auto e = compare(pool, s.in, s.config, s.reference, s.visible, 1e-3);
        const bool compared = e.margin >= 1e-3;
        skipped += !compared;
        hidden += compared && e.hidden > 0, kept += compared && !e.items.empty();
    }
    UNSCOPED_INFO(hidden << " " << kept << " " << skipped);
    REQUIRE((hidden > 6 && kept > 6 && skipped < static_cast<int>(runs(55))));
}

TEST_CASE("boxes with the smallest confidence are averaged with their visible share as the weight") {
    Pool pool;
    Rand r(0);
    const View view = camera(r, false);
    Scene s;
    for(const int x : {30, 36}) {
        s.in.push_back(std::make_shared<dai::ImgDetections>());
        s.in.back()->setTransformation(view);
        s.in.back()->detections = {
            dai::ImgDetection({{static_cast<float>(x), 16, false}, {20, 12, false}, 0}, std::to_string(x), std::numeric_limits<float>::denorm_min(), 0)};
        cv::Mat seen(32, 64, CV_8UC1, cv::Scalar(0));
        seen(cv::Rect(0, 0, x == 30 ? 64 : 40, 32)).setTo(1);
        s.visible.push_back(frameOf(seen));
        s.visible.back()->setTransformation(view);
    }
    s.config.overlapMode = Mode::AVERAGE;
    const auto e = compare(pool, s.in, s.config, view, s.visible, 1e-3);
    REQUIRE((e.averaged == 1 && e.margin > 1e-3));
}

TEST_CASE("the average describes each box with the angle that is nearest to the angle of the leader") {
    Pool pool;
    const View view = View(512, 256, {{{256, 0, 256}, {0, 256, 128}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(0, 0, 0));
    for(const float leader : {-43.f, -20.f, 20.f, 43.f}) {
        for(const float member : {-43.f, -20.f, 20.f, 43.f}) {
            CAPTURE(leader, member);
            Round in;
            for(const float angle : {leader, member}) {
                dai::ImgDetection d(
                    {{200, 100, false}, {angle == leader ? 40.f : 60.f, 50, false}, angle}, in.empty() ? "leader" : "member", in.empty() ? .75f : .25f, 0);
                in.push_back(std::make_shared<dai::ImgDetections>());
                in.back()->setTransformation(view);
                in.back()->detections = {d};
            }
            Config c;
            c.overlapMode = Mode::AVERAGE;
            const auto e = compare(pool, in, c, view, {}, 1e-3);
            REQUIRE((e.margin > 1e-3 && e.averaged == 1));
            if(leader == 43 && member == -43) REQUIRE_THAT(e.items[0].box.angle, WithinAbs(44, 1e-9));
        }
    }
}

TEST_CASE("a running filter gives each round the result of a new filter with the same config and reference") {
    for(unsigned seed = 0; seed < runs(6); ++seed) {
        Rand r(seed);
        Scene s = scene(r, true);
        for(auto& m : s.in) {
            if(m->getMaskData()) continue;
            std::vector<std::uint8_t> mask(static_cast<std::size_t>(16 * 8));
            for(auto& v : mask) v = r.integer(0, 3) ? r.integer(0, static_cast<int>(m->detections.size()) + 1) : 255;
            m->setSegmentationMask(mask, 16, 8);
        }
        Filter running(s.in.size(), s.config, s.reference);
        for(const int change : {0, 1, 2, 3, 4, 5, 6, 7, 0}) {
            CAPTURE(seed, change);
            Round in;
            for(const auto& m : s.in) {
                in.push_back(std::make_shared<dai::ImgDetections>(*m));
                const std::size_t w = m->getSegmentationMaskWidth(), h = m->getSegmentationMaskHeight();
                if(w && change == 1) in.back()->setSegmentationMask(std::vector<std::uint8_t>(w * h, r.integer(0, 2)), w, h);
                if(w && change == 2) in.back()->setSegmentationMask(*m->getMaskData(), h, w);
                if(w && change == 3) in.back()->setData(std::vector<std::uint8_t>(w * h / 2, 0));
                if(change == 4) in.back()->transformation->addTransformation({{{1, 0, 1e-6f}, {0, 1, 0}, {0, 0, 1}}});
                if(change == 5)
                    for(auto& d : in.back()->detections) d.confidence = r.integer(0, 8) / 8.f;
                if(change == 6) in.back()->transformation->addCrop(1, 0, 90, 60);
                if(change == 7) in.back()->transformation->setDistortionCoefficients({.1f, 0, 0, 0, 0});
            }
            const auto got = running(in);
            REQUIRE(bytesOf({got}) == bytesOf({filtered(in, s.config, s.reference)}));
        }
    }

    Rand r(0);
    View source = camera(r, false), reference = source;
    auto m = std::make_shared<dai::ImgDetections>();
    m->detections = {dai::ImgDetection({{32, 16, false}, {20, 20, false}, 0}, "", 1, 0)};
    std::vector<std::uint8_t> mask(static_cast<std::size_t>(64 * 32));
    for(auto& v : mask) v = r.integer(0, 1) ? 0 : 255;
    m->setSegmentationMask(mask, 64, 32);
    Filter running(1, {}, reference);
    std::set<std::vector<std::uint8_t>> pictures;
    for(int turn = 0; turn < 5; ++turn) {
        CAPTURE(turn);
        if(turn > 0) (turn % 2 ? source : reference).setExtrinsics(pose(0, 0, turn * turn));
        auto next = std::make_shared<Config>();
        next->reference = reference;
        running.node->inputConfig.send(next);
        m->setTransformation(source);
        const auto got = running({m});
        REQUIRE(bytesOf({got}) == bytesOf({filtered({m}, {}, reference)}));
        pictures.insert(got->getMaskData().value());
    }
    REQUIRE(pictures.size() == 5);
}

TEST_CASE("the mask shows only the output detections 0 to 254") {
    Pool pool;
    Rand r(0);
    const View view = camera(r, false);
    for(const bool sorted : {false, true}) {
        for(const int count : {254, 255, 300}) {
            CAPTURE(sorted, count);
            Round in;
            for(const int k : {0, 1}) {
                in.push_back(std::make_shared<dai::ImgDetections>());
                in.back()->setTransformation(view);
                for(int i = 0; i < (k ? 1 : count); ++i)
                    in.back()->detections.push_back(
                        dai::ImgDetection({{32, 16, false}, {8, 8, false}, 0}, key(k) + std::to_string(i), k ? .9f : i / 1000.f, 0));
                std::vector<std::uint8_t> mask(static_cast<std::size_t>(64 * 32));
                for(std::size_t p = 0; p < mask.size(); ++p) mask[p] = static_cast<std::uint8_t>(k ? p % 2 : p % 256);
                in.back()->setSegmentationMask(mask, 64, 32);
            }
            Config c;
            c.overlapMode = Mode::OFF;
            c.sortByConfidence = sorted;
            REQUIRE(compare(pool, in, c, view, {}, 1e-4).items.size() == static_cast<std::size_t>(count) + 1);
        }
    }
}

TEST_CASE("a keypoint whose ray does not reach the reference keeps its place with the confidence 0") {
    Pool pool;
    const auto view = [](double yaw) {
        return View(512, 512, {{{256, 0, 256}, {0, 256, 256}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(yaw, 0, 0));
    };
    auto m = std::make_shared<dai::ImgDetections>();
    m->setTransformation(view(std::acos(0.0) * 2 / 3));
    m->detections = {dai::ImgDetection({{100, 256, false}, {80, 80, false}, 0}, "", .9f, 0)};
    m->detections[0].setKeypoints(std::vector<dai::Keypoint>{dai::Keypoint(100.f / 512, .5f, 0, .9f), dai::Keypoint(480.f / 512, .5f, 0, .8f)});
    REQUIRE(compare(pool, {m}, {}, view(0), {}, 1e-3).lost == 1);
}

TEST_CASE("a mask with too few bytes shows only the pixels that its bytes reach, also in a running filter") {
    const View reference(8, 4, {{{4, 0, 4}, {0, 4, 2}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(0, 0, 0));
    View source = reference;
    source.addCrop(2, 0, 4, 4);
    auto m = std::make_shared<dai::ImgDetections>();
    m->setTransformation(source);
    m->detections = {dai::ImgDetection({{2, 2, false}, {4, 4, false}, 0}, "", .9f, 0)};
    const std::vector<std::uint8_t> row = {255, 255, 0, 0, 0, 0, 255, 255}, none(8, 255);
    std::vector<std::uint8_t> full, partial = {255, 255, 0, 0, 255, 255, 255, 255};
    for(int i = 0; i < 4; ++i) full.insert(full.end(), row.begin(), row.end());
    for(int i = 0; i < 3; ++i) partial.insert(partial.end(), none.begin(), none.end());
    Filter running(1, {}, reference);
    for(const bool shortPayload : {false, true, false}) {
        CAPTURE(shortPayload);
        m->setSegmentationMask(std::vector<std::uint8_t>(16, 0), 4, 4);
        if(shortPayload) m->setData(std::vector<std::uint8_t>{0, 0});
        REQUIRE(running({m})->getMaskData().value() == (shortPayload ? partial : full));
    }
}

TEST_CASE("suppression within inputs with the mode OFF needs no transformation") {
    Pool pool;
    auto m = std::make_shared<dai::ImgDetections>();
    m->detections = {dai::ImgDetection({{100, 100, false}, {64, 64, false}, 0}, "a", .5f, 0),
                     dai::ImgDetection({{100, 100, false}, {64, 64, false}, 0}, "b", .75f, 0)};
    Config c;
    c.suppressWithinInputs = true;
    c.overlapMode = Mode::OFF;
    REQUIRE(compare(pool, {m}, c, std::nullopt, {}, 1e-4).items.size() == 2);
}

TEST_CASE("a turned box whose outer rectangle touches the picture but the box does not is removed") {
    Pool pool;
    const View full(512, 512, {{{256, 0, 256}, {0, 256, 256}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(0, 0, 0));
    View reference = full;
    reference.addCrop(200, 200, 312, 312);
    auto m = std::make_shared<dai::ImgDetections>();
    m->setTransformation(full);
    m->detections = {dai::ImgDetection({{170, 170, false}, {60, 60, false}, 30}, "a", .9f, 5),
                     dai::ImgDetection({{195, 195, false}, {60, 60, false}, 30}, "b", .8f, 5)};
    const auto e = compare(pool, {m}, {}, reference, {}, 1e-3);
    REQUIRE((e.margin >= 1e-3 && e.items.size() == 1 && e.items[0].source.labelName == "b"));
}

TEST_CASE("the model of this file gives the values that were calculated by hand") {
    const auto view = [](double yaw, double roll) {
        return View(512, 512, {{{256, 0, 256}, {0, 256, 256}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(yaw, 0, roll));
    };
    const double right = std::acos(0.0);
    Expected unused;
    Quad q = corners({300, 200, 100, 40, 0});
    for(auto& p : q) p = Path(view(0, right), view(0, 0))(p).value();
    REQUIRE_THAT(maxCornerDistance(tightest(q, unused), {312, 300, 40, 100, 0}), WithinAbs(0, 1e-4));
    REQUIRE_THAT(Path(view(right * 2 / 3, 0), view(0, 0))({100, 256}).value()[0], WithinAbs(395.8246, 1e-3));
    REQUIRE_THAT(commonArea({5, 5, 10, 10, 0}, {5, 5, 10, 10, 45}), WithinAbs(82.8427, 1e-4));
}
