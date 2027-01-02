#include <opencv2/calib3d.hpp>

#include "../../../helpers/law_test.hpp"
#include "resize_convention.hpp"

namespace {

using Model = dai::CameraModel;
using Rows = std::vector<std::vector<float>>;

const std::vector<float> REAL_WIDE_LENS = {
    16.4373f, -17.9428f, -0.0151889f, 0.000856088f, 2.0713f, 15.9861f, -16.6793f, 1.12197f, 0, 0, 0, 0, -0.00642639f, 0.00643043f};
const std::vector<float> STRONG_FISHEYE_LENS = {0.5f, -0.11f, 0.331f, -0.0001f};

float f32(double v) {
    return static_cast<float>(v);
}

double f64(float v) {
    return static_cast<double>(v);
}

struct Camera {
    cv::Matx33d intrinsics;
    std::vector<float> lens;
    Model model = Model::Perspective;
    dai::ImgTransformation t;
    bool hasLens() const {
        return std::any_of(lens.begin(), lens.end(), [](float v) { return v != 0; });
    }
    cv::Point2d project(const cv::Point3d& p) const {
        std::vector<cv::Point2d> out;
        const std::vector<cv::Point3d> in = {p};
        const auto coefficients = hasLens() ? std::vector<double>(lens.begin(), lens.end()) : std::vector<double>();
        if(model == Model::Fisheye && hasLens()) {
            cv::fisheye::projectPoints(in, out, cv::Vec3d(), cv::Vec3d(), intrinsics, coefficients);
        } else {
            cv::projectPoints(in, cv::Vec3d(), cv::Vec3d(), intrinsics, coefficients, out);
        }
        return out[0];
    }
    cv::Point2d projectRayThrough(const dai::Point2f& idealPixel) const {
        return project({(f64(idealPixel.x) - intrinsics(0, 2)) / intrinsics(0, 0), (f64(idealPixel.y) - intrinsics(1, 2)) / intrinsics(1, 1), 1});
    }
};

Camera randomCamera(Rand& r, unsigned seed) {
    Camera c;
    const double fx = r.real(800, 1000), cx = r.real(600, 680), fy = r.real(800, 1000), cy = r.real(380, 420);
    c.intrinsics = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
    c.model = seed % 7 == 6 ? Model::Fisheye : Model::Perspective;
    const size_t counts[7] = {0, 4, 5, 8, 12, 14, 4};
    const double limit[14] = {0.1, 0.03, 0.002, 0.002, 0.01, 0.05, 0.02, 0.005, 0.005, 0.005, 0.005, 0.005, 0.02, 0.02};
    for(size_t i = 0; i < counts[seed % 7]; ++i) {
        const double size = r.real(0.3, 1);
        const double sign = r.integer(0, 1) ? 1 : -1;
        c.lens.push_back(f32(size * limit[i] * sign));
    }
    if(seed % 14 == 5) c.lens = REAL_WIDE_LENS;
    if(seed % 14 == 13) c.lens = STRONG_FISHEYE_LENS;
    if(seed % 28 == 26) c.lens[static_cast<size_t>(r.integer(12, 13))] = 0;
    if(seed % 28 == 20) c.lens.assign(static_cast<size_t>(r.integer(0, 1)) * 4, 0.f);
    if(seed % 14 == 7) {
        c.model = Model::RadialDivision;
        c.lens.assign(static_cast<size_t>(r.integer(0, 1)), 0.f);
    }
    const float k = c.model == Model::Fisheye ? 1.f : static_cast<float>(r.integer(1, 3));
    const Mat3 matrix = {{{k * f32(fx), 0, k * f32(cx)}, {0, k * f32(fy), k * f32(cy)}, {0, 0, k}}};
    c.t = dai::ImgTransformation(1280, 800, matrix, c.model, c.lens);
    return c;
}

Camera realWideCamera() {
    Camera cam;
    cam.intrinsics = {857.48296979, 0, 968.06224829, 0, 876.71824265, 556.37145899, 0, 0, 1};
    cam.lens = REAL_WIDE_LENS;
    cam.t = dai::ImgTransformation(1920, 1080, {{{857.48296979f, 0, 968.06224829f}, {0, 876.71824265f, 556.37145899f}, {0, 0, 1}}}, cam.model, cam.lens);
    return cam;
}

bool hasRayFor(const Camera& cam, int x, int y) {
    const auto& k = cam.intrinsics;
    const double dx = (x - k(0, 2)) / k(0, 0), dy = (y - k(1, 2)) / k(1, 1);
    const double needed = 1.01 * std::hypot(x - k(0, 2), y - k(1, 2));
    double reach = -1, next = 0;
    for(double s = 0.05; next > reach && next <= needed; s += 0.05) {
        const auto p = cam.project({s * dx, s * dy, 1});
        reach = next;
        next = std::hypot(p.x - k(0, 2), p.y - k(1, 2));
    }
    return next > needed;
}

}  // namespace

TEST_CASE("a 3D point goes to the pixel that OpenCV calculates, moved by the crop and the scale of the frame") {
    const auto seed = seeds(140);
    Rand r(seed);
    auto cam = randomCamera(r, seed);
    const int x0 = r.integer(-20, 100), y0 = r.integer(-20, 100);
    const double sx = r.integer(8, 32) / 16.0, sy = r.integer(8, 32) / 16.0;
    cam.t.addCrop(x0, y0, 960, 640).addScale(f32(sx), f32(sy));
    const double px = r.real(-700, 700), py = r.real(-400, 400);
    const cv::Point3d p = seed % 5 ? cv::Point3d(px, py, 1000) : cv::Point3d(0, 0, 1000);
    const auto pixel = cam.project(p);
    const dai::Point2f expected(f32(sx * (pixel.x - x0)), f32(sy * (pixel.y - y0)), false);
    const float onTheSameRay = f32(r.real(0.01, 10));
    CHECK(dist(cam.t.project3DPoint({f32(p.x), f32(p.y), f32(p.z)}), expected) < 5e-3f);
    CHECK(dist(cam.t.project3DPoint({f32(p.x) * onTheSameRay, f32(p.y) * onTheSameRay, f32(p.z) * onTheSameRay}), expected) < 5e-3f);
    CHECK_THROWS_AS(cam.t.project3DPoint({0, 0, 0}), std::runtime_error);
    CHECK_THROWS_AS(cam.t.project3DPoint({0, 0, -1}), std::runtime_error);

    const auto k = cam.t.getIntrinsicMatrix();
    const double z = f64(k[2][2]);
    const auto& source = cam.intrinsics;
    CHECK_THAT(f64(k[0][0]) / z, WithinAbs(sx * source(0, 0), 1e-3));
    CHECK_THAT(f64(k[1][1]) / z, WithinAbs(sy * source(1, 1), 1e-3));
    CHECK_THAT(f64(k[0][2]) / z, WithinAbs(sx * (source(0, 2) - x0) + FIXED_POINT_OF_RESIZE * (1 - sx), 1e-3));
    CHECK_THAT(f64(k[1][2]) / z, WithinAbs(sy * (source(1, 2) - y0) + FIXED_POINT_OF_RESIZE * (1 - sy), 1e-3));
    CHECK((k[0][1] == 0 && k[1][0] == 0 && k[2][0] == 0 && k[2][1] == 0));
}

TEST_CASE("undistort and distort bring each pixel back, also at the border") {
    const auto seed = seeds(70);
    Rand r(seed);
    const auto cam = randomCamera(r, seed);
    const dai::ImgTransformation ideal(1280, 800, cam.t.getSourceIntrinsicMatrix());
    double moved = 0;
    int checked = 0;
    for(int x : {0, 3, 320, 641, 1277, 1280}) {
        for(int y : {0, 2, 200, 399, 798, 800}) {
            const bool inner = (x == 320 || x == 641) && (y == 200 || y == 399);
            if(inner) REQUIRE(hasRayFor(cam, x, y));
            if(!hasRayFor(cam, x, y)) continue;
            ++checked;
            const dai::Point2f px(static_cast<float>(x), static_cast<float>(y), false);
            auto u = cam.t.remapPointTo(ideal, px);
            u.hasNormalized = true;
            const auto back = cam.projectRayThrough(u);
            CHECK(std::hypot(back.x - x, back.y - y) < 0.01);
            CHECK(dist(ideal.remapPointTo(cam.t, u), px) < 0.01f);
            moved = std::max(moved, f64(dist(u, px)));
        }
    }
    if(!cam.hasLens()) CHECK(checked == 36);
    if(cam.hasLens()) CHECK(moved > 0.5);
}

TEST_CASE("a pixel stays in its place without a lens, on the axis of a lens and next to the axis") {
    const Mat3 identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const std::vector<float> none(4, 0), lens = {0.1f, 0.01f};
    for(auto model : {Model::Perspective, Model::Fisheye}) {
        for(const auto& row : {std::pair{none, 0.5f}, {none, 1e25f}, {lens, 0.f}, {lens, 5e-9f}}) {
            const float x = row.second;
            CAPTURE(static_cast<int>(model), x);
            const auto out =
                dai::ImgTransformation(1280, 800, identity, model, row.first).remapPointTo(dai::ImgTransformation(1280, 800, identity), {x, 0, false});
            CHECK((out.x == x && out.y == 0));
        }
    }
}

TEST_CASE("a pixel of a panorama is the documented angle of the ray of the camera") {
    Rand r(seeds(50));
    const dai::ImgTransformation cam(1280, 800, {{{800, 0, 600}, {0, 900, 420}, {0, 0, 1}}});
    const double f = r.real(300, 900);
    const float k = static_cast<float>(r.integer(1, 3));
    const Mat3 matrix = {{{k * f32(f), 0, k * 1000}, {0, k * f32(f * 1.1), k * 500}, {0, 0, k}}};
    const float u = f32(r.real(0, 1280));
    const float v = f32(r.real(0, 800));
    const dai::Point2f px(u, v, false);
    const double x = (f64(px.x) - 600) / 800, y = (f64(px.y) - 420) / 900, xz = std::hypot(x, 1);
    for(auto model : {Model::Equirectangular, Model::Cylindrical}) {
        const dai::ImgTransformation pano(2000, 1000, matrix, model, {});
        const double height = model == Model::Cylindrical ? y / xz : std::atan2(y, xz);
        const auto out = cam.remapPointTo(pano, px);
        CHECK(dist(out, {f32(f * std::atan2(x, 1) + 1000), f32(f * 1.1 * height + 500), false}) < 2e-3f);
        CHECK(dist(pano.remapPointTo(cam, out), px) < 5e-3f);
        CHECK(std::isnan(pano.remapPointTo(cam, {f32(1000 + 2 * f), 500, false}).x));
        CHECK_THROWS_AS(pano.project3DPoint({0, 0, 1}), std::invalid_argument);
    }
    const dai::ImgTransformation division(1280, 800, cam.getSourceIntrinsicMatrix(), Model::RadialDivision, {0.1f});
    CHECK_THROWS_AS(division.project3DPoint({0, 0, 1}), std::invalid_argument);
    CHECK_THROWS_AS(division.remapPointTo(cam, px), std::invalid_argument);
}

TEST_CASE("a ray that a camera cannot see has no pixel, and a pixel without a ray stays in its place as in OpenCV") {
    const Mat3 matrix = {{{512, 0, 640}, {0, 512, 400}, {0, 0, 1}}};
    const auto camera = [&](Model model, const std::vector<float>& lens, const Rows& rotation) {
        return dai::ImgTransformation(1280, 800, matrix, model, lens, dai::Extrinsics(rotation, {0, 0, 0}, dai::CameraBoardSocket::CAM_A));
    };
    const Rows front = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, up = {{1, 0, 0}, {0, 0, 1}, {0, -1, 0}}, side = {{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}};
    const auto from = camera(Model::Perspective, {}, front);
    const auto centreHasNoPixelIn = [&](const dai::ImgTransformation& to) {
        const auto p = from.remapPointTo(to, {640, 400, false});
        CHECK((std::isnan(p.x) && std::isnan(p.y)));
    };
    for(auto model : {Model::Equirectangular, Model::Cylindrical}) centreHasNoPixelIn(camera(model, {}, up));
    for(auto model : {Model::Perspective, Model::Fisheye}) {
        for(const auto& rotation : {up, side}) centreHasNoPixelIn(camera(model, {0.1f, 0.01f}, rotation));
    }

    const dai::Point2f behindTheFold(640 + 768, 400, false);
    std::vector<cv::Point2d> reference;
    cv::undistortPoints(std::vector<cv::Point2d>{{f64(behindTheFold.x), f64(behindTheFold.y)}},
                        reference,
                        cv::Matx33d(512, 0, 640, 0, 512, 400, 0, 0, 1),
                        std::vector<double>{-1, 0, 0, 0});
    const dai::Point2f expected(f32(512 * reference[0].x + 640), f32(512 * reference[0].y + 400), false);
    CHECK(dist(camera(Model::Perspective, {-1, 0, 0, 0}, front).remapPointTo(from, behindTheFold), expected) == 0);
}

TEST_CASE("undistort brings the pixels of a real 1920x1080 camera back that need many or damped steps") {
    const auto cam = realWideCamera();
    const dai::ImgTransformation ideal(1920, 1080, cam.t.getSourceIntrinsicMatrix());
    const std::pair<int, int> pixels[] = {{1918, 1077},
                                          {1917, 1079},
                                          {1917, 1077},
                                          {1916, 1077},
                                          {1918, 5},
                                          {1916, 1079},
                                          {120, 1040},
                                          {3, 540},
                                          {120, 780},
                                          {120, 840},
                                          {180, 120},
                                          {180, 960},
                                          {240, 1080},
                                          {1680, 1080},
                                          {1740, 960},
                                          {1800, 240},
                                          {1800, 840},
                                          {1595, 201}};
    for(const auto& px : pixels) {
        CAPTURE(px.first, px.second);
        const auto back = cam.projectRayThrough(cam.t.remapPointTo(ideal, {static_cast<float>(px.first), static_cast<float>(px.second), false}));
        CHECK(std::hypot(back.x - px.first, back.y - px.second) < 0.01);
    }
    CHECK(dist(cam.t.remapPointTo(cam.t, {1712, 1064, false}), {1712, 1064, false}) == 0);
}
