#include "../../../helpers/law_test.hpp"

namespace {
struct Chain {
    dai::ImgTransformation from, to;
    cv::Matx33d toTarget = cv::Matx33d::eye();
    double w, h;

    Chain(int width, int height)
        : from(static_cast<size_t>(width),
               static_cast<size_t>(height),
               Mat3{{{900, 0, static_cast<float>(width) / 2}, {0, 910, static_cast<float>(height) / 2}, {0, 0, 1}}}),
          w(width),
          h(height) {
        from.setExtrinsics({{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A});
        to = from;
    }
    void scale(double x, double y) {
        to.addScale(static_cast<float>(x), static_cast<float>(y));
        toTarget = cv::Matx33d(x, 0, 0, 0, y, 0, 0, 0, 1) * toTarget;
        w = std::floor(w * x);
        h = std::floor(h * y);
    }
    void crop(int x, int y, int width, int height) {
        to.addCrop(x, y, width, height);
        toTarget = cv::Matx33d(1, 0, -x, 0, 1, -y, 0, 0, 1) * toTarget;
        w = width;
        h = height;
    }
    void randomScale(Rand& r) {
        const double x = r.integer(32, 128) / 64.0, y = r.integer(32, 128) / 64.0;
        scale(x, y);
    }
    void randomCrop(Rand& r) {
        const int x = r.integer(-50, 50), y = r.integer(-50, 50), width = r.integer(200, 1500), height = r.integer(200, 1500);
        crop(x, y, width, height);
    }
    void rotateClockwiseAboutCentre(double degrees) {
        to.addRotation(static_cast<float>(degrees), dai::Point2f(static_cast<float>(w / 2), static_cast<float>(h / 2), false));
        const double c = std::cos(degrees * CV_PI / 180), s = std::sin(degrees * CV_PI / 180);
        toTarget = cv::Matx33d(c, -s, w / 2 - c * w / 2 + s * h / 2, s, c, h / 2 - s * w / 2 - c * h / 2, 0, 0, 1) * toTarget;
    }
    void flip(bool horizontal) {
        horizontal ? to.addFlipHorizontal() : to.addFlipVertical();
        toTarget = (horizontal ? cv::Matx33d(-1, 0, w, 0, 1, 0, 0, 0, 1) : cv::Matx33d(1, 0, 0, 0, -1, h, 0, 0, 1)) * toTarget;
    }
};
cv::Point2d map(const cv::Matx33d& matrix, dai::Point2f p) {
    const cv::Vec3d q = matrix * cv::Vec3d(static_cast<double>(p.x), static_cast<double>(p.y), 1);
    return {q[0], q[1]};
}
double distance(cv::Point2d a, dai::Point2f b) {
    return std::hypot(a.x - static_cast<double>(b.x), a.y - static_cast<double>(b.y));
}
float distance(const dai::RotatedRect& a, const dai::RotatedRect& b) {
    return std::max({dist(a.center, b.center), std::abs(a.size.width - b.size.width), std::abs(a.size.height - b.size.height), std::abs(a.angle - b.angle)});
}
dai::RotatedRect box(double x, double y, double w, double h, double angle) {
    return {dai::Point2f(static_cast<float>(x), static_cast<float>(y), false),
            dai::Size2f(static_cast<float>(w), static_cast<float>(h), false),
            static_cast<float>(angle)};
}
using BoxMap = std::function<dai::RotatedRect(const dai::RotatedRect&)>;
void checkMappedBox(const Chain& c, const dai::RotatedRect& b) {
    const std::pair<BoxMap, cv::Matx33d> maps[] = {{[&](const dai::RotatedRect& a) { return c.from.remapRectTo(c.to, a); }, c.toTarget},
                                                   {[&](const dai::RotatedRect& a) { return c.from.projectRectTo(c.to, a, 1000); }, c.toTarget},
                                                   {[&](const dai::RotatedRect& a) { return c.to.transformRect(a); }, c.toTarget},
                                                   {[&](const dai::RotatedRect& a) { return c.to.invTransformRect(a); }, c.toTarget.inv()}};
    for(const auto& [f, matrix] : maps) {
        const auto result = f(b);
        for(const auto& corner : b.getPoints()) {
            double nearest = 1e9;
            for(const auto& q : result.getPoints()) nearest = std::min(nearest, distance(map(matrix, corner), q));
            CHECK(nearest < 0.05);
        }
        CHECK(std::abs(result.angle - b.angle) < 45.1f);
    }
}
using PointMap = std::function<dai::Point2f(dai::Point2f)>;
}  // namespace

TEST_CASE("a normalized point or box is the pixel one divided by the size of its frame, and a pixel box stays a pixel box") {
    int outside = 0;
    for(unsigned seed = 0; seed < 200 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        Rand r(seed);
        CAPTURE(seed);
        const int w = r.integer(300, 2000), h = r.integer(200, 1100);
        Chain c(w, h);
        c.randomScale(r);
        c.rotateClockwiseAboutCentre(r.real(-180, 180));
        c.randomCrop(r);
        if(r.integer(0, 1)) c.flip(r.integer(0, 1) == 1);

        const double px = r.real(-0.3, 1.3) * w, py = r.real(-0.3, 1.3) * h;
        const dai::Point2f p(static_cast<float>(px), static_cast<float>(py), false), n(static_cast<float>(px / w), static_cast<float>(py / h), true);
        const PointMap pointMaps[] = {[&](dai::Point2f a) { return c.from.remapPointTo(c.to, a); },
                                      [&](dai::Point2f a) { return c.to.remapPointFrom(c.from, a); },
                                      [&](dai::Point2f a) { return c.from.projectPointTo(c.to, a, 1000); }};
        for(const auto& f : pointMaps) {
            const auto normalized = f(n);
            CHECK(normalized.isNormalized());
            CHECK(distance(map(c.toTarget, p), f(p)) < 0.02);
            CHECK(
                distance(map(c.toTarget, p),
                         dai::Point2f(static_cast<float>(static_cast<double>(normalized.x) * c.w), static_cast<float>(static_cast<double>(normalized.y) * c.h)))
                < 0.02);
            outside += normalized.x < 0 || normalized.x > 1;
        }

        const double bw = r.real(0.02, 1) * w, bh = r.real(0.02, 1) * h, angle = r.real(-180, 360);
        const auto b = box(px, py, bw, bh, angle);
        const auto bn = b.normalize(static_cast<unsigned>(w), static_cast<unsigned>(h));
        CHECK(std::max({std::abs(bn.center.x * w - p.x),
                        std::abs(bn.center.y * h - p.y),
                        std::abs(bn.size.width * w - b.size.width),
                        std::abs(bn.size.height * h - b.size.height)})
              < 1e-3f);
        CHECK(distance(bn.denormalize(static_cast<unsigned>(w), static_cast<unsigned>(h)), b) < 1e-3f);
        CHECK(distance(bn.normalize(static_cast<unsigned>(w), static_cast<unsigned>(h)), bn) == 0);
        CHECK(distance(b.denormalize(static_cast<unsigned>(w), static_cast<unsigned>(h)), b) == 0);
        const std::pair<BoxMap, std::pair<unsigned, unsigned>> boxMaps[] = {
            {[](const dai::RotatedRect& a) { return a; }, {static_cast<unsigned>(w), static_cast<unsigned>(h)}},
            {[&](const dai::RotatedRect& a) { return c.from.remapRectTo(c.to, a); }, {static_cast<unsigned>(c.w), static_cast<unsigned>(c.h)}},
            {[&](const dai::RotatedRect& a) { return c.from.projectRectTo(c.to, a, 1000); }, {static_cast<unsigned>(c.w), static_cast<unsigned>(c.h)}}};
        for(const auto& [f, size] : boxMaps) {
            const unsigned W = size.first, H = size.second;
            const auto pixels = f(b), normalized = f(bn);
            CHECK(!pixels.isNormalized());
            CHECK(normalized.isNormalized());
            CHECK(distance(normalized.denormalize(W, H), pixels) < 0.05f);
            CHECK(pixels.getOuterRectInFrame(W, H) == pixels.getOuterRect());
            const auto outer = pixels.getOuterRect(), outerNormalized = normalized.getOuterRectInFrame(W, H);
            for(size_t i = 0; i < 4; ++i) CHECK_THAT(static_cast<double>(outerNormalized[i]) * (i % 2 ? H : W), WithinAbs(static_cast<double>(outer[i]), 0.05));
            for(const auto& corner : pixels.getPoints()) CHECK((corner.hasNormalized && !corner.isNormalized()));
            for(const auto& corner : normalized.getPoints()) CHECK((corner.hasNormalized && corner.isNormalized()));
        }
    }
    CHECK(outside > 50);
    Chain quarter(800, 500), fourTimes(200, 125);
    quarter.scale(0.25, 0.25);
    fourTimes.scale(4, 4);
    const auto twoPixels = box(400, 250, 2, 2, 0);
    CHECK_FALSE(quarter.from.remapRectTo(quarter.to, twoPixels).isNormalized());
    CHECK_FALSE(quarter.from.projectRectTo(quarter.to, twoPixels, 1000).isNormalized());
    CHECK_FALSE(quarter.to.transformRect(twoPixels).isNormalized());
    CHECK_FALSE(fourTimes.to.invTransformRect(twoPixels).isNormalized());
}

TEST_CASE("a scaled frame and a denormalized Rect have whole pixel sizes, and a Rect without a flag takes its unit from its values") {
    for(unsigned seed = 0; seed < 200 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        Rand r(seed);
        CAPTURE(seed);
        const int w = r.integer(300, 2000), h = r.integer(200, 1100);
        Chain c(w, h);
        if(seed < 2) {
            c.scale(0.5 + 1.5 * seed, 2 - 1.5 * seed);
        } else {
            c.randomScale(r);
        }
        CHECK(c.to.getSize().first == static_cast<size_t>(c.w));
        CHECK(c.to.getSize().second == static_cast<size_t>(c.h));
        const int x = r.integer(-9, w), y = r.integer(-9, h), rw = r.integer(1, w), rh = r.integer(1, h);
        const float part = std::array<float, 3>{0.f, 0.3f, 0.6f}[static_cast<size_t>(r.integer(0, 2))];
        const dai::Rect rect =
            dai::Rect(static_cast<float>(x) + part, static_cast<float>(y), static_cast<float>(rw), static_cast<float>(rh) + part, false).normalize(w, h);
        CHECK(rect.isNormalized());
        CHECK(rect.normalize(w, h).width == rect.width);
        CHECK_THAT(static_cast<double>(rect.x) * w, WithinAbs(x + static_cast<double>(part), 1e-3));
        CHECK_THAT(static_cast<double>(rect.height) * h, WithinAbs(rh + static_cast<double>(part), 1e-3));
        const auto back = rect.denormalize(w, h);
        CHECK(!back.isNormalized());
        CHECK((back.x == static_cast<float>(x) + static_cast<float>(part > 0.5f) && back.y == static_cast<float>(y) && back.width == static_cast<float>(rw)
               && back.height == static_cast<float>(rh) + static_cast<float>(part > 0.5f)));
        const auto outer = dai::RotatedRect(back).getOuterRect();
        CHECK(
            std::max(
                {std::abs(outer[0] - back.x), std::abs(outer[1] - back.y), std::abs(outer[2] - back.x - back.width), std::abs(outer[3] - back.y - back.height)})
            < 1e-3f);
        const float left = static_cast<float>(std::abs(x)) + 10 + part, top = static_cast<float>(std::abs(y)) + 10;
        const dai::Rect unflagged(left, top, static_cast<float>(rw), static_cast<float>(rh)), flagged = unflagged.normalize(3 * w, 3 * h);
        const dai::Rect unflaggedSmall(flagged.x, flagged.y, flagged.width, flagged.height), again = unflaggedSmall.denormalize(3 * w, 3 * h);
        CHECK((!unflagged.isNormalized() && unflaggedSmall.isNormalized()));
        CHECK_THAT(static_cast<double>(flagged.x) * 3 * w, WithinAbs(static_cast<double>(left), 1e-3));
        CHECK((again.x == std::round(left) && again.y == top && again.width == static_cast<float>(rw) && again.height == static_cast<float>(rh)));
    }
    CHECK(dai::Rect(0.25f, 0.25f, 0.75f, 0.75f).isNormalized());
    CHECK_FALSE(dai::Rect(0.25f, 0.25f, 0.8f, 0.5f).isNormalized());
    CHECK_FALSE(dai::Rect(0.25f, 0.25f, 0.5f, 0.8f).isNormalized());
}

TEST_CASE("a mapped box has the mapped corners and the angle nearest to the source") {
    static const double angles[] = {-0.001, 0, 0.001, 30, 45, 89, 90, 91, 170, 350}, turns[] = {-0.001, 0, 0.001, 90, -90, 180, 270};
    for(unsigned seed = 0; seed < 210 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        Rand r(seed);
        CAPTURE(seed);
        const bool special = seed < 140;
        const int width = r.integer(500, 1500), height = r.integer(400, 1000);
        Chain c(width, height);
        if(!special) {
            const double s = r.integer(32, 128) / 64.0;
            c.scale(s, s);
            c.randomCrop(r);
        }
        const double turn = special ? turns[seed / 10 % 7] : r.real(-180, 180), angle = special ? angles[seed % 10] : r.real(-180, 360);
        c.rotateClockwiseAboutCentre(turn);
        if(special ? seed >= 70 : r.integer(0, 1) == 1) c.flip(special || r.integer(0, 1) == 1);
        const double x = r.real(0, 1500), y = r.real(0, 1000), side = r.real(20, 400), other = seed % 7 ? r.real(20, 400) : side;
        checkMappedBox(c, box(x, y, side, other, angle));
    }
    for(const double turn : {-0.001, 0.001, 90.0}) {
        CAPTURE(turn);
        Chain centred(800, 500);
        centred.rotateClockwiseAboutCentre(turn);
        checkMappedBox(centred, box(400, 250, 200, 100, 0));
    }
}
