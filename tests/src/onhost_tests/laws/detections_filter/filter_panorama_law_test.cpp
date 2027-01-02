#include "filter_model.hpp"

namespace {

const double PI = std::acos(-1.0);

View panorama(dai::CameraModel model, float focal = static_cast<float>(180 / PI)) {
    return {360, 180, {{{focal, 0, 180}, {0, focal, 90}, {0, 0, 1}}}, model, {}, pose(0, 0, 0)};
}

void checkLimits(const Round& in, Config c, const View& reference, const Masks& visible, const dai::ImgDetections& all) {
    std::vector<int> best(all.detections.size());
    std::iota(best.begin(), best.end(), 0);
    std::stable_sort(best.begin(), best.end(), [&all](int a, int b) { return all.detections[a].confidence > all.detections[b].confidence; });
    Filter running(in.size(), c, reference, visible);
    c.reference = reference;
    for(std::size_t count = best.size(); count-- > 0; count /= 2) {
        CAPTURE(count, best.size());
        c.maxDetections = static_cast<std::uint32_t>(count);
        running.node->inputConfig.send(std::make_shared<Config>(c));
        const auto out = running(in);
        const std::set<int> kept(best.begin(), best.begin() + count);
        REQUIRE(out->detections.size() == count);
        std::vector<std::uint8_t> index(256, 255);
        std::size_t next = 0;
        for(const int i : kept) {
            REQUIRE(dai::utility::serialize(out->detections[next]) == dai::utility::serialize(all.detections[i]));
            index[i] = static_cast<std::uint8_t>(next++);
        }
        auto mask = all.getMaskData();
        if(mask)
            for(auto& m : *mask) m = index[m];
        REQUIRE((out->getMaskData() == mask));
    }
}

View camera(Rand& r, const dai::Extrinsics& e, bool distorted) {
    std::vector<float> lens;
    if(distorted) {
        const float k1 = static_cast<float>(r.real(-.15, .2)), k2 = static_cast<float>(r.real(-.02, .05)), p1 = static_cast<float>(r.real(-.01, .01));
        lens = {k1, k2, p1, static_cast<float>(r.real(-.01, .01)), 0};
    }
    const float fx = static_cast<float>(r.real(380, 460)), cx = static_cast<float>(r.real(280, 360)), fy = static_cast<float>(r.real(380, 460)),
                cy = static_cast<float>(r.real(170, 230));
    return {640, 400, {{{fx, 0, cx}, {0, fy, cy}, {0, 0, 1}}}, dai::CameraModel::Perspective, lens, e};
}
std::shared_ptr<dai::ImgDetections> message(const View& view, const std::vector<Box>& boxes) {
    auto m = std::make_shared<dai::ImgDetections>();
    m->setTransformation(view);
    for(const auto& b : boxes) {
        dai::ImgDetection d;
        d.labelName = std::to_string(m->detections.size());
        d.confidence = .5f;
        d.setBoundingBox({dai::Point2f(static_cast<float>(b.x / 640), static_cast<float>(b.y / 400), true),
                          dai::Size2f(static_cast<float>(b.w / 640), static_cast<float>(b.h / 400), true),
                          static_cast<float>(b.angle)},
                         640,
                         400);
        m->detections.push_back(d);
    }
    return m;
}

struct Panorama {
    const View &from, &to;
    double period = 0, poles[2] = {}, middle = 0;
    bool cylinder;
    P pixel(double longitude, double latitude) const {
        const V3 v = times(to.getMatrix(), times(to.getSourceIntrinsicMatrix(), {longitude, latitude, 1}));
        return {v[0] / v[2], v[1] / v[2]};
    }
    Panorama(const View& from, const View& to) : from(from), to(to), cylinder(to.getDistortionModel() == dai::CameraModel::Cylindrical) {
        period = std::abs(pixel(2 * PI, 0)[0] - pixel(0, 0)[0]);
        middle = pixel(0, 0)[0];
        for(int i = 0; i < 2; ++i) {
            poles[i] = pixel(0, i ? PI / 2 : -PI / 2)[1];
            if(cylinder) poles[i] = poles[i] < pixel(0, 0)[1] ? 0 : to.getSize().second;
        }
    }
    P operator()(P p) const {
        p = withoutLens(from.getDistortionCoefficients(), solve(from.getSourceIntrinsicMatrix(), solve(from.getMatrix(), p)));
        const V3 ray = times(to.getExtrinsics().rotationMatrix, times(from.getExtrinsics().rotationMatrix, {p[0], p[1], 1}), true);
        const double radius = std::hypot(ray[0], ray[2]);
        if(cylinder && radius == 0) return {NAN, NAN};
        return pixel(std::atan2(ray[0], ray[2]), cylinder ? ray[1] / radius : std::atan2(ray[1], radius));
    }
    bool sees(int pole, const Box& box) const {
        const V3 ray = times(from.getExtrinsics().rotationMatrix, times(to.getExtrinsics().rotationMatrix, {0, pole ? 1. : -1., 0}), true);
        if(ray[2] <= 0) return false;
        const P u{ray[0] / ray[2], ray[1] / ray[2]};
        if(std::hypot(u[0], u[1]) > 1.25 && !from.getDistortionCoefficients().empty()) return false;
        const P p = lens(from.getDistortionCoefficients(), u);
        const V3 v = times(from.getMatrix(), times(from.getSourceIntrinsicMatrix(), {p[0], p[1], 1}));
        const Quad q = corners(box);
        bool inside = true;
        for(int i = 0; i < 4; ++i) inside = inside && cross(q[i], q[(i + 1) % 4], {v[0] / v[2], v[1] / v[2]}) > 0;
        return inside;
    }
    std::array<double, 4> limits(const Box& box, int points) const {
        const Quad q = corners(box);
        std::array<double, 4> b{1e30, 1e30, -1e30, -1e30};
        double x = (*this)(q[0])[0];
        for(int i = 0; i < 4 * points; ++i) {
            const double t = static_cast<double>(i % points) / points;
            const P a = q[i / points], c = q[(i / points + 1) % 4], p = (*this)({a[0] + t * (c[0] - a[0]), a[1] + t * (c[1] - a[1])});
            x += std::remainder(p[0] - x, period);
            b = {std::min(b[0], x), std::min(b[1], p[1]), std::max(b[2], x), std::max(b[3], p[1])};
        }
        for(int pole = 0; pole < 2; ++pole)
            if(sees(pole, box)) b = {middle - period / 2, std::min(b[1], poles[pole]), middle + period / 2, std::max(b[3], poles[pole])};
        return b;
    }
};

std::shared_ptr<dai::ImgDetections> cutObject(const View& reference, double keypoint, const Config& c = {}) {
    const View source(640, 400, {{{400, 0, 320}, {0, 400, 200}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(PI, 0, 0));
    auto m = message(source, {{320, 200, 100, 100, 0}});
    m->detections[0].setKeypoints(std::vector<dai::Keypoint>{dai::Keypoint(static_cast<float>(keypoint / 640), .5f, 0, .9f)});
    return filtered({m}, c, reference);
}

}  // namespace

TEST_CASE("a box in an upright panorama is the bound of its rays, cut at the longitude join") {
    int cut = 0, poles = 0, compared = 0, keypoints = 0, lost = 0, slivers = 0, narrow = 0;
    Filter running(1, {}, panorama(dai::CameraModel::Equirectangular));
    for(unsigned seed = 0; seed < 200 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        View reference = panorama(r.integer(0, 1) ? dai::CameraModel::Equirectangular : dai::CameraModel::Cylindrical);
        const double heading = r.real(-3, 3);
        reference.setExtrinsics(pose(heading, 0, 0));
        const int size = r.integer(1, 2);
        const float factor = static_cast<float>(size) * (r.integer(0, 1) ? 1.f : -1.f);
        if(r.integer(0, 1)) reference.addTransformation({{{factor, 0, 0}, {0, factor, 0}, {0, 0, factor}}});
        if(r.integer(0, 3) == 0) reference.addFlipHorizontal();
        if(r.integer(0, 3) == 0) reference.addFlipVertical();
        if(r.integer(0, 1)) {
            const int x = r.integer(0, 100), y = r.integer(0, 40), w = r.integer(150, 360);
            reference.addCrop(x, y, w, r.integer(100, 180));
        }
        if(r.integer(0, 1)) {
            const float sx = static_cast<float>(r.real(.5, 2));
            reference.addScale(sx, static_cast<float>(r.real(.5, 2)));
        }
        const int kind = r.integer(0, 5);
        const double yaw = heading + (kind == 0 ? PI : r.integer(0, 1) ? PI + r.real(-.3, .3) : r.real(-3, 3));
        const double pitch = kind == 0 ? 0 : kind == 1 ? r.real(1.2, 1.6) : kind == 2 ? r.real(-1.6, -1.2) : r.real(-.6, .6);
        const double roll = r.real(-3.14, 3.14);
        const bool distorted = kind > 0 && r.integer(0, 1);
        const View source = camera(r, pose(yaw, pitch, roll), distorted);
        const double largest = kind == 1 || kind == 2 ? 400 : 200;
        const double bx = r.real(100, 540), by = r.real(80, 320), bw = r.real(2, largest), bh = r.real(2, largest);
        Box box{bx, by, bw, bh, r.real(-90, 90)};
        if(kind == 0) {
            const double dx = r.real(-5, 5), w = r.real(3, 16);
            box = {wide(source.getIntrinsicMatrix()[0][2]) + dx, wide(source.getIntrinsicMatrix()[1][2]), w, r.real(20, 40), 0};
        }

        const Panorama map(source, reference);
        const auto fine = map.limits(box, 512), coarse = map.limits(box, 16);
        const double w = reference.getSize().first, h = reference.getSize().second, left = map.middle - map.period / 2, right = map.middle + map.period / 2;
        double tolerance = 0, margin = 1e30, widest = 0;
        for(int i = 0; i < 4; ++i) tolerance = std::max(tolerance, std::abs(fine[i] - coarse[i]));
        tolerance += 5e-3 + 1e-5 * std::max({std::abs(fine[0]), std::abs(fine[1]), std::abs(fine[2]), std::abs(fine[3])});
        std::vector<std::array<double, 2>> parts;
        const bool pole = map.sees(0, box) || map.sees(1, box);
        for(int k = pole ? 0 : -2; k <= (pole ? 0 : 2); ++k) {
            const double x0 = std::max(left, fine[0] + k * map.period), x1 = std::min(right, fine[2] + k * map.period);
            margin = std::min(margin, std::abs(x1 - x0));
            if(x1 > x0) parts.push_back({x0, x1}), widest = std::max(widest, x1 - x0);
        }
        const bool split = parts.size() > 1;
        bool sliver = false;
        for(std::size_t i = 0; i < parts.size() && parts.size() > 1; ++i) {
            const double width = parts[i][1] - parts[i][0];
            margin = std::min(margin, std::abs(width - 1));
            sliver = sliver || width < std::min(1., widest);
            if(width < std::min(1., widest)) parts.erase(parts.begin() + i--);
        }
        for(std::size_t i = 0; i < parts.size(); ++i) {
            const double x = std::min(w, parts[i][1]) - std::max(0., parts[i][0]), y = std::min(h, fine[3]) - std::max(0., fine[1]);
            margin = std::min({margin, std::abs(x), std::abs(y)});
            if(x <= 0 || y <= 0) parts.erase(parts.begin() + i--);
        }
        if(margin < 2 * tolerance || tolerance > 1 || !std::isfinite(tolerance + margin)) continue;
        ++compared;
        poles += pole, cut += split, slivers += sliver;
        for(const auto& part : parts) narrow += split && part[1] - part[0] < 2;

        const Quad q = corners(box);
        const double s = r.real(0, 1), t = r.real(0, 1);
        const P point{q[0][0] + s * (q[1][0] - q[0][0]) + t * (q[3][0] - q[0][0]), q[0][1] + s * (q[1][1] - q[0][1]) + t * (q[3][1] - q[0][1])};
        const P at = map(point), beside = map({point[0] + .01, point[1] + .01});
        const double error = 5e-3 + std::hypot(std::remainder(beside[0] - at[0], map.period), beside[1] - at[1]);
        const auto in = message(source, {box});
        in->detections[0].setKeypoints(
            std::vector<dai::Keypoint>{dai::Keypoint(static_cast<float>(point[0] / 640), static_cast<float>(point[1] / 400), 0, .9f)});
        auto next = std::make_shared<Config>();
        next->reference = reference;
        running.node->inputConfig.send(next);
        const auto before = dai::utility::serialize(*in);
        const auto out = running({in});
        REQUIRE(dai::utility::serialize(*in) == before);
        REQUIRE(out->detections.size() == parts.size());
        for(std::size_t i = 0; i < parts.size(); ++i) {
            const auto& d = out->detections[i];
            const auto b = bounds(corners(pixelBox(d, reference.getSize())));
            REQUIRE((d.boundingBox->angle == 0 && d.boundingBox->isNormalized()));
            CAPTURE(tolerance, b[0], b[1], b[2], b[3], parts[i][0], fine[1], parts[i][1], fine[3]);
            REQUIRE(std::max({std::abs(b[0] - parts[i][0]), std::abs(b[1] - fine[1]), std::abs(b[2] - parts[i][1]), std::abs(b[3] - fine[3])}) < tolerance);
            REQUIRE(std::max({std::abs(wide(d.xmin) * w - b[0]),
                              std::abs(wide(d.ymin) * h - b[1]),
                              std::abs(wide(d.xmax) * w - b[2]),
                              std::abs(wide(d.ymax) * h - b[3])})
                    < 1e-3);
            const auto keypoint = d.getKeypoints()[0];
            const double depth = std::min(at[0] - parts[i][0], parts[i][1] - at[0]);
            if(std::abs(depth) < tolerance + error) continue;
            REQUIRE(keypoint.confidence == (depth > 0 ? .9f : 0));
            ++(depth > 0 ? keypoints : lost);
            if(depth > 0) REQUIRE(std::hypot(wide(keypoint.imageCoordinates.x) * w - at[0], wide(keypoint.imageCoordinates.y) * h - at[1]) < error);
        }
    }
    UNSCOPED_INFO(compared << " " << cut << " " << poles << " " << keypoints << " " << lost << " " << slivers << " " << narrow);
    REQUIRE((compared > 87 && cut > 24 && poles > 2 && keypoints > 54 && lost > 10 && slivers > 1 && narrow > 4));
}

TEST_CASE("the panorama model of this file gives the values that were calculated by hand") {
    const View source(512, 512, {{{256, 0, 256}, {0, 256, 256}, {0, 0, 1}}}, dai::CameraModel::Perspective, {}, pose(0, 0, 0));
    const auto sphere = panorama(dai::CameraModel::Equirectangular), cylinder = panorama(dai::CameraModel::Cylindrical);
    const auto s = Panorama(source, sphere)({384, 384}), c = Panorama(source, cylinder)({384, 384});
    REQUIRE_THAT(s[0], WithinAbs(180 + 26.56505, 1e-3));
    REQUIRE_THAT(s[1], WithinAbs(90 + 24.09484, 1e-3));
    REQUIRE_THAT(c[1], WithinAbs(90 + 25.62353, 1e-3));
}

TEST_CASE("exactly one part of a cut object has a keypoint") {
    for(const double x : {271., 300., 319., 321., 340., 369.}) {
        CAPTURE(x);
        const auto out = cutObject(panorama(dai::CameraModel::Equirectangular), x);
        REQUIRE(out->detections.size() == 2);
        std::vector<int> owners;
        for(int i = 0; i < 2; ++i)
            if(out->detections[i].getKeypoints()[0].confidence != 0) owners.push_back(i);
        REQUIRE(owners == std::vector<int>{x < 320});
    }
}

TEST_CASE("size limits and a region of interest apply to the whole cut object and not to its parts") {
    const std::vector<std::array<int, 3>> rows = {{0, 360, 2}, {0, 180, 0}, {180, 180, 0}};
    for(const auto& row : rows) {
        Config c;
        c.regionOfInterest = dai::Rect(static_cast<float>(row[0]), 0, static_cast<float>(row[1]), 180, false);
        REQUIRE(static_cast<int>(cutObject(panorama(dai::CameraModel::Equirectangular), 320, c)->detections.size()) == row[2]);
    }
    const std::vector<std::pair<std::function<void(Config&)>, std::size_t>> limits = {{[](Config& c) { c.minWidth = 10; }, 2},
                                                                                      {[](Config& c) { c.maxWidth = 10; }, 0},
                                                                                      {[](Config& c) { c.minArea = 150; }, 2},
                                                                                      {[](Config& c) { c.maxArea = 150; }, 0}};
    for(std::size_t i = 0; i < limits.size(); ++i) {
        CAPTURE(i);
        Config c;
        limits[i].first(c);
        REQUIRE(cutObject(panorama(dai::CameraModel::Equirectangular), 320, c)->detections.size() == limits[i].second);
    }
}

TEST_CASE("a turn of all cameras only moves the detections along the panorama and cuts them at the join") {
    const int width = 180, height = 90;
    int cut = 0, joined = 0, checked = 0;
    for(unsigned seed = 0; seed < 32 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        View reference = panorama(r.integer(0, 1) ? dai::CameraModel::Equirectangular : dai::CameraModel::Cylindrical);
        reference.addScale(.5f, .5f);
        Config c;
        c.overlapMode = static_cast<Mode>(std::min(2, r.integer(0, 3)));
        c.overlapIouThreshold = static_cast<float>(r.real(.1, .6));
        c.suppressWithinInputs = r.integer(0, 1);
        c.sortByConfidence = r.integer(0, 1);
        if(r.integer(0, 4) == 0) c.minWidth = static_cast<float>(r.real(3, 6));
        if(r.integer(0, 4) == 0) c.maxWidth = static_cast<float>(r.real(7, 10));
        if(r.integer(0, 4) == 0) c.maxArea = static_cast<float>(r.real(25, 75));
        const int turn = r.integer(86, 94);
        Round round[2];
        Masks visible[2];
        const double objectW = r.real(60, 160);
        const Box object{320, 200, objectW, r.real(60, 120), 0};
        std::vector<std::uint8_t> seen(static_cast<std::size_t>(width * height), 255);
        const bool limited = c.overlapMode != Mode::AVERAGE && r.integer(0, 2), side = r.integer(0, 1);
        for(int i = 0, limit = width - turn + r.integer(-2, 2); i < width * height; ++i)
            if(limited && (i % width < limit) == side) seen[i] = 0;
        std::vector<std::uint8_t> seenAfter(seen.size());
        for(int i = 0; i < width * height; ++i) seenAfter[i / width * width + (i % width + turn) % width] = seen[i];
        for(int k = 0, keys = r.integer(1, 3); k < keys; ++k) {
            const double yaw = r.real(-.1, .1), pitch = r.real(-.2, .2), roll = r.real(-.1, .1);
            const bool upsideDown = r.integer(0, 1);
            View source = camera(r, {}, false);
            std::vector<Box> boxes;
            for(int i = r.integer(1, 4); i > 0; --i) {
                const double x = object.x + r.real(-30, 30), y = object.y + r.real(-15, 15);
                boxes.push_back({x, y, object.w * r.real(.8, 1.2), object.h, 0});
            }
            std::vector<std::uint8_t> mask(static_cast<std::size_t>(64 * 40), 255);
            for(int i = 0; i < 64 * 40; ++i) {
                const int column = i % 64, row = i / 64;
                for(std::size_t b = 0; b < boxes.size(); ++b)
                    if(std::abs(column * 10 + 5 - boxes[b].x) < boxes[b].w / 2 - 5 && std::abs(row * 10 + 5 - boxes[b].y) < boxes[b].h / 2 - 5)
                        mask[i] = static_cast<std::uint8_t>(b);
            }
            for(int after = 0; after < 2; ++after) {
                source.setExtrinsics(pose(yaw + after * turn * PI / 90, pitch, roll + (after && upsideDown ? PI : 0)));
                if(after && upsideDown) {
                    const auto m = source.getIntrinsicMatrix();
                    for(auto& b : boxes) b = {2 * wide(m[0][2]) - b.x, 2 * wide(m[1][2]) - b.y, b.w, b.h, 0};
                }
                round[after].push_back(message(source, boxes));
                if(!upsideDown) round[after].back()->setSegmentationMask(mask, 64, 40);
                for(std::size_t i = 0; i < boxes.size(); ++i) {
                    auto& d = round[after].back()->detections[i];
                    d.labelName = std::to_string(k) + ":" + std::to_string(i);
                    d.confidence = static_cast<float>(3 + (i * 5 + static_cast<std::size_t>(k) * 3) % 11) / 16.f;
                }
                auto frame = std::make_shared<dai::ImgFrame>();
                frame->setType(dai::ImgFrame::Type::GRAY8).setWidth(width).setHeight(height).setData(after ? seenAfter : seen);
                frame->setTransformation(reference);
                if(limited) visible[after].push_back(frame);
            }
        }
        const auto a = filtered(round[0], c, reference, visible[0]);
        const auto b = filtered(round[1], c, reference, visible[1]);
        checkLimits(round[0], c, reference, visible[0], *a);
        checkLimits(round[1], c, reference, visible[1], *b);
        Round flat;
        Config off;
        off.overlapMode = Mode::OFF;
        bool sliver = false;
        for(const auto& m : round[0]) {
            flat.push_back(filtered({m}, off, reference));
            for(const auto& d : flat.back()->detections) {
                const auto box = pixelBox(d, {width, height});
                for(const double edge : {box.x - box.w / 2, box.x + box.w / 2}) sliver = sliver || std::abs(std::remainder(edge + turn, width)) < 1.5;
            }
        }
        if(limited && sliver) continue;
        const auto expected = model(flat, c, reference, visible[0]);
        if(expected.margin > 1e-3) {
            std::vector<std::string> names, expectedNames;
            for(const auto& d : a->detections) names.push_back(d.labelName);
            for(const auto& i : expected.items) expectedNames.push_back(i.source.labelName);
            REQUIRE(names == expectedNames);
        }
        checked += expected.margin > 1e-3;
        if(!c.hasGeometryFilters() && !limited) {
            for(const auto& m : round[0]) joined += static_cast<int>(m->detections.size());
            joined -= static_cast<int>(a->detections.size());
        }

        std::size_t next = 0;
        std::vector<std::array<int, 2>> indices;
        for(const auto& d : a->detections) {
            const auto one = pixelBox(d, {width, height});
            std::vector<std::array<double, 2>> parts;
            for(const int shift : {-width, 0})
                parts.push_back({std::max(0., one.x - one.w / 2 + turn + shift), std::min<double>(width, one.x + one.w / 2 + turn + shift)});
            const double widest = std::max(parts[0][1] - parts[0][0], parts[1][1] - parts[1][0]);
            cut += parts[0][1] > parts[0][0] && parts[1][1] > parts[1][0];
            indices.push_back({-1, -1});
            for(const auto& part : parts) {
                const double from = part[0], to = part[1];
                if(to - from < std::min(1., widest)) continue;
                int pixels = 0;
                for(int i = 0; i < width * height; ++i) {
                    const int column = i % width, row = i / width;
                    pixels += seenAfter[i] && column + .5 > from && column + .5 < to && std::abs(row + .5 - one.y) < one.h / 2;
                }
                if(pixels == 0) continue;
                CAPTURE(d.labelName, from, to);
                REQUIRE(next < b->detections.size());
                const auto& got = b->detections[next];
                const auto piece = pixelBox(got, {width, height});
                REQUIRE((got.labelName == d.labelName && got.confidence == d.confidence));
                const Box wanted{(from + to) / 2, one.y, to - from, one.h, 0};
                REQUIRE(maxCornerDistance(piece, wanted) < .02);
                indices.back()[from + to > width] = static_cast<int>(next++);
            }
        }
        REQUIRE(next == b->detections.size());
        if(!a->getMaskData()) continue;
        const auto before = *a->getMaskData(), after = *b->getMaskData();
        int wrong = 0;
        for(int i = 0; i < width * height; ++i) {
            const int x = (i % width + turn) % width, value = after[i / width * width + x];
            const int index = before[i] == 255 ? 255 : indices[before[i]][x >= width / 2];
            wrong += index >= 0 && value != index;
        }
        REQUIRE(wrong == 0);
    }
    UNSCOPED_INFO(cut << " " << joined << " " << checked);
    REQUIRE((cut > 10 && joined > 0 && checked > 8));
}
