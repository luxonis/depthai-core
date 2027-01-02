#include "../../../helpers/law_test.hpp"
#include "depthai/utility/ImageManipImpl.hpp"

namespace {

using Points = std::vector<std::array<float, 2>>;

constexpr double PIXEL_TOLERANCE = 5e-3;
constexpr double NO_LIMIT = std::numeric_limits<double>::infinity();

double f64(float v) {
    return static_cast<double>(v);
}

double smallestAreaWithOneSideThroughTwoPoints(const Points& pts, double& largestPerimeter) {
    double smallest = NO_LIMIT;
    bool different = false;
    largestPerimeter = 0;
    for(const auto& p : pts) {
        for(const auto& q : pts) {
            const double len = std::hypot(f64(q[0]) - f64(p[0]), f64(q[1]) - f64(p[1]));
            if(len == 0) continue;
            different = true;
            double lo[2] = {NO_LIMIT, NO_LIMIT}, hi[2] = {-NO_LIMIT, -NO_LIMIT};
            for(const auto& s : pts) {
                const double ux = f64(q[0]) - f64(p[0]), uy = f64(q[1]) - f64(p[1]);
                const double sx = f64(s[0]), sy = f64(s[1]);
                const double along = (sx * ux + sy * uy) / len, across = (sy * ux - sx * uy) / len;
                lo[0] = std::min(lo[0], along), hi[0] = std::max(hi[0], along);
                lo[1] = std::min(lo[1], across), hi[1] = std::max(hi[1], across);
            }
            smallest = std::min(smallest, (hi[0] - lo[0]) * (hi[1] - lo[1]));
            largestPerimeter = std::max(largestPerimeter, hi[0] - lo[0] + hi[1] - lo[1]);
        }
    }
    return different ? smallest : 0;
}

bool isLikeOpenCv(const std::vector<cv::Point2f>& in) {
    Points pts;
    for(const auto& p : in) pts.push_back({p.x, p.y});
    const auto rect = dai::impl::getOuterRotatedRect(pts);
    auto expected = in.empty() ? cv::RotatedRect() : cv::minAreaRect(in);
    while(expected.angle < 0) {
        expected.angle += 90;
        std::swap(expected.size.width, expected.size.height);
    }
    while(expected.angle >= 90) {
        expected.angle -= 90;
        std::swap(expected.size.width, expected.size.height);
    }
    const float angleOfFloat32DegreesAt90 = 2e-5f;
    const auto isClose = [](float a, float b) { return std::abs(a - b) <= 1e-4f * (1 + std::abs(b)); };
    return isClose(rect.center.x, expected.center.x) && isClose(rect.center.y, expected.center.y) && isClose(rect.size.width, expected.size.width)
           && isClose(rect.size.height, expected.size.height) && std::abs(rect.angle - expected.angle) <= angleOfFloat32DegreesAt90;
}

}  // namespace

TEST_CASE("the outer rotated rectangle has all points and the smallest area") {
    const auto seed = seeds(400);
    Rand r(seed);
    Points pts(static_cast<size_t>(r.integer(1, 12)));
    for(auto& p : pts) {
        const float x = static_cast<float>(r.real(0, 1000)), y = static_cast<float>(r.real(0, 700));
        p = {x, y};
        if(seed % 4 == 0) {
            const float gridX = static_cast<float>(r.integer(0, 3)), gridY = static_cast<float>(r.integer(0, 3));
            p = {gridX, gridY};
        }
    }
    const auto rect = dai::impl::getOuterRotatedRect(pts);
    const double a = f64(rect.angle) * CV_PI / 180;
    for(const auto& p : pts) {
        const double dx = f64(p[0]) - f64(rect.center.x), dy = f64(p[1]) - f64(rect.center.y);
        CHECK(std::abs(dx * std::cos(a) + dy * std::sin(a)) <= f64(rect.size.width) / 2 + PIXEL_TOLERANCE);
        CHECK(std::abs(dy * std::cos(a) - dx * std::sin(a)) <= f64(rect.size.height) / 2 + PIXEL_TOLERANCE);
    }
    CHECK(rect.angle < 90);
    double perimeter = 0;
    const double smallest = smallestAreaWithOneSideThroughTwoPoints(pts, perimeter);
    CHECK_THAT(f64(rect.size.width) * f64(rect.size.height), WithinAbs(smallest, 1e-9 + 2 * PIXEL_TOLERANCE * perimeter));
}

TEST_CASE("the outer rotated rectangle is the one of OpenCV, also when more than one has the smallest area") {
    int wrong = 0;
    for(int n : {0, 3, 4}) {
        const int side = 8 - n;
        const int choices = static_cast<int>(std::pow(side * side, n));
        for(int k = 0; k < choices; ++k) {
            std::vector<cv::Point2f> in(static_cast<size_t>(n));
            int code = k;
            for(auto& p : in) {
                p = {static_cast<float>(code % side), static_cast<float>(code / side % side)};
                code /= side * side;
            }
            wrong += !isLikeOpenCv(in);
        }
    }
    CHECK(wrong == 0);
    for(unsigned seed = 0; seed < 2000; ++seed) {
        Rand r(seed);
        std::vector<cv::Point2f> in(static_cast<size_t>(r.integer(1, 9)));
        const int reach = seed % 2 ? 4 : 900;
        for(auto& p : in) {
            const float x = static_cast<float>(r.integer(0, reach)), y = static_cast<float>(r.integer(0, reach));
            p = {x, y};
        }
        if(seed % 5 == 0) {
            in.resize(4);
            cv::RotatedRect(cv::Point2f(500, 400), cv::Size2f(200, seed % 10 ? 200 : 100), 15.f * static_cast<float>(r.integer(0, 12))).points(in.data());
        }
        wrong += !isLikeOpenCv(in);
    }
    CHECK(wrong == 0);
    for(const auto& size : {dai::Size2f(1, 200), dai::Size2f(0.5f, 300), dai::Size2f(200, 1), dai::Size2f(300, 0.5f)}) {
        CAPTURE(size.width, size.height);
        const dai::RotatedRect thinBox(dai::Point2f(500, 400), size, 30);
        CHECK_FALSE(thinBox.isNormalized());
        std::vector<cv::Point2f> in;
        for(const auto& p : thinBox.getPoints()) in.emplace_back(p.x, p.y);
        CHECK(isLikeOpenCv(in));
    }
}
