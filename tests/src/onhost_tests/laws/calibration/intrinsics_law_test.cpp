#include "rig.hpp"

namespace {
constexpr double FIXED_POINT_OF_RESIZE = -0.5;
cv::Vec2d project(const Rows& k, const cv::Vec3d& p) {
    return {(static_cast<double>(k[0][0]) * p[0] + static_cast<double>(k[0][1]) * p[1]) / p[2] + k[0][2], static_cast<double>(k[1][1]) * p[1] / p[2] + k[1][2]};
}
dai::CalibrationHandler camera(const Rows& k, int w, int h) {
    dai::CalibrationHandler c;
    c.setCameraIntrinsics(S::CAM_A, k, w, h);
    return c;
}
}  // namespace

TEST_CASE("a point is projected to the pixel where resize and crop move it") {
    int sidesCropped = 0;
    for(unsigned seed = 0; seed < 300 * fromEnvironment("LAW_SEEDS", 1); ++seed) {
        Rand r(seed);
        const bool wide = seed % 4 == 0;
        const int W = r.integer(500, 4096), H = wide ? static_cast<int>(W / r.real(1.51, 1.77)) : r.integer(320, 4096);
        const int h = r.integer(160, 4096), w = wide ? static_cast<int>(h * r.real(0.4, 1.33)) : r.integer(64, 4096);
        if(!wide && W < 1.79 * H && W > 1.49 * H && w < 1.35 * h) continue;
        const auto pixels = [&](double lo, double hi) { return static_cast<float>(r.real(lo, hi)); };
        const Rows k = {{pixels(200, 3000), pixels(0, 2), pixels(0.3, 0.7) * static_cast<float>(W)},
                        {0, pixels(200, 3000), pixels(0.3, 0.7) * static_cast<float>(H)},
                        {0, 0, 1}};
        const auto c = camera(k, W, H);
        const cv::Vec3d point{r.real(-1, 1), r.real(-1, 1), r.real(1, 3)};
        const cv::Vec2d u = project(k, point), origin{static_cast<double>(r.integer(0, 30)), static_cast<double>(r.integer(0, 30))};
        const dai::Point2f from(static_cast<float>(origin[0]), static_cast<float>(origin[1])), to(60, 60), zero;
        const double sx = static_cast<double>(w) / W, sy = static_cast<double>(h) / H, s = wide ? std::min(sx, sy) : std::max(sx, sy);
        const double float32 = 1e-6 * std::max({sx, sy, 1.0}) * 4 * (W + H);
        const auto isAt = [&](const Rows& m, const cv::Vec2d& pixel) { CHECK(cv::norm(project(m, point) - pixel) <= float32); };
        const cv::Vec2d fixed(FIXED_POINT_OF_RESIZE, FIXED_POINT_OF_RESIZE), v = u - fixed;
        const cv::Vec2d stretched = cv::Vec2d(v[0] * sx, v[1] * sy) + fixed, cropped = s * (v - cv::Vec2d(W, H) / 2) + cv::Vec2d(w, h) / 2 + fixed;
        CAPTURE(seed, W, H, w, h, wide);
        isAt(c.getCameraIntrinsics(S::CAM_A), u);
        isAt(c.getCameraIntrinsics(S::CAM_A, w, h, zero, zero, false), stretched);
        isAt(c.getCameraIntrinsics(S::CAM_A, -1, -1, from, to), u - origin);
        isAt(c.getCameraIntrinsics(S::CAM_A, w, h, from, to, false), stretched - origin);
        const auto both = c.getCameraIntrinsics(S::CAM_A, w, h, from, to);
        const bool sides = !wide && sx < sy,
                   heightRoundsUp = sides && static_cast<float>(h) / static_cast<float>(H) * static_cast<float>(H) > static_cast<float>(h);
        if(!heightRoundsUp) {
            isAt(c.getCameraIntrinsics(S::CAM_A, w, h), cropped);
            isAt(both, cropped - origin);
            sidesCropped += sides;
        }
        CHECK(c.getCameraIntrinsics(S::CAM_A, dai::Size2f(static_cast<float>(w), static_cast<float>(h)), from, to) == both);
        CHECK(c.getCameraIntrinsics(S::CAM_A, std::make_tuple(w, h), from, to) == both);
        CHECK(c.getCameraIntrinsics(S::CAM_A, w, -1) == c.getCameraIntrinsics(S::CAM_A, w, H * w / W));
        CHECK(c.getCameraIntrinsics(S::CAM_A, -1, h) == c.getCameraIntrinsics(S::CAM_A, W * h / H, h));
        CHECK_THAT(2 * k[0][0] * std::tan(c.getFov(S::CAM_A, false) * CV_PI / 360), WithinAbs(W, 1e-5 * W));

        const auto crop = [&](int width, int height, dai::Point2f start, int right, int bottom) {
            return c.getCameraIntrinsics(S::CAM_A, width, height, start, dai::Point2f(static_cast<float>(right), static_cast<float>(bottom)));
        };
        CHECK_NOTHROW(crop(w, h, zero, w, h));
        CHECK_NOTHROW(crop(-1, -1, zero, W, H));
        for(const auto& [right, bottom] : {std::pair{1, 0}, {0, 1}}) {
            CHECK_THROWS_AS(crop(w, h, zero, w + right, h + bottom), std::runtime_error);
            CHECK_THROWS_AS(crop(-1, -1, zero, W + right, H + bottom), std::runtime_error);
            CHECK_THROWS_AS(crop(w, h, dai::Point2f(61.f * static_cast<float>(right), 61.f * static_cast<float>(bottom)), 60, 60), std::runtime_error);
        }
        CHECK_THROWS_AS(c.getCameraIntrinsics(S::CAM_A, -w, -h), std::runtime_error);
    }
    CHECK(sidesCropped > 60);
}

TEST_CASE("a wide camera is shown in full width at 4:3 and narrower, and all other images are filled") {
    std::vector<std::array<int, 4>> sizes = {{4056, 3040, 1280, 720}, {1920, 1200, 640, 400}};
    for(const auto& [W, H] : {std::pair{1920, 1200}, {1280, 800}, {1920, 1080}, {1280, 720}, {3840, 2160}})
        for(const auto& [w, h] : {std::pair{640, 480}, {1280, 960}, {300, 300}}) sizes.push_back({W, H, w, h});
    for(const auto& [W, H, w, h] : sizes) {
        CAPTURE(W, H, w, h);
        const float x = static_cast<float>(W) / 2, y = static_cast<float>(H) / 2;
        const double sx = static_cast<double>(w) / W, sy = static_cast<double>(h) / H, s = W == 4056 ? std::max(sx, sy) : std::min(sx, sy);
        const auto k = camera({{1000, 0, x}, {0, 1000, y}, {0, 0, 1}}, W, H).getCameraIntrinsics(S::CAM_A, w, h);
        CHECK_THAT(k[0][0], WithinAbs(1000 * s, 1e-3));
        CHECK_THAT(k[1][1], WithinAbs(1000 * s, 1e-3));
        CHECK_THAT(k[0][2], WithinAbs(w / 2. + FIXED_POINT_OF_RESIZE * (1 - s), 1e-3));
        CHECK_THAT(k[1][2], WithinAbs(h / 2. + FIXED_POINT_OF_RESIZE * (1 - s), 1e-3));
    }
}
