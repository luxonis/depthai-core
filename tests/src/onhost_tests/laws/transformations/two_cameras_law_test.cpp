#include <opencv2/calib3d.hpp>

#include "../../../helpers/law_test.hpp"

namespace {

using Unit = dai::LengthUnit;

const std::pair<Unit, double> MILLIMETRES_PER_UNIT[] = {
    {Unit::METER, 1000}, {Unit::CENTIMETER, 10}, {Unit::MILLIMETER, 1}, {Unit::INCH, 25.4}, {Unit::FOOT, 304.8}};
constexpr float SOLVER_LIMIT_ON_BOTH_SIDES_PX = 0.02f;
constexpr float PX = SOLVER_LIMIT_ON_BOTH_SIDES_PX;
const dai::Size2f SMALL_BOX(0.2f, 0.2f, false);

float f32(double v) {
    return static_cast<float>(v);
}

double f64(float v) {
    return static_cast<double>(v);
}

dai::Point3f toPoint(const cv::Vec3d& v) {
    return {f32(v[0]), f32(v[1]), f32(v[2])};
}

struct Camera {
    cv::Matx33d rotation, intrinsics;
    cv::Vec3d t, spec;
    std::vector<double> lens;
    int x0, y0;
    double s;
    dai::ImgTransformation tf;
    Camera(Rand& r, const cv::Matx33d& rotationToOrigin, const cv::Vec3d& millimetresToOrigin) : rotation(rotationToOrigin), t(millimetresToOrigin) {
        x0 = r.integer(0, 40);
        y0 = r.integer(0, 40);
        s = r.integer(8, 32) / 16.0;
        const double fx = r.real(800, 1000), cx = r.real(600, 680), fy = r.real(800, 1000), cy = r.real(380, 420);
        intrinsics = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
        const double k1 = r.real(-0.1, 0.1), k2 = r.real(-0.02, 0.02), p1 = r.real(-0.002, 0.002), p2 = r.real(-0.002, 0.002);
        lens = {k1, k2, p1, p2, 0.01};
        const double sx = r.real(-200, 200), sy = r.real(-200, 200), sz = r.real(-200, 200);
        spec = {sx, sy, sz};
        const auto unit = MILLIMETRES_PER_UNIT[r.integer(0, 4)];
        const double mm = unit.second;
        std::vector<std::vector<float>> pose(4, {0, 0, 0, 1});
        Mat3 k;
        for(size_t i = 0; i < 9; ++i) {
            pose[i / 3][i % 3] = f32(rotation.val[i]);
            k[i / 3][i % 3] = f32(intrinsics.val[i]);
        }
        for(size_t i = 0; i < 3; ++i) pose[i][3] = f32(t[static_cast<int>(i)] / mm);
        dai::Extrinsics e(pose, dai::CameraBoardSocket::CAM_A, unit.first);
        e.setTranslationVector(toPoint(spec / mm), unit.first, true);
        std::vector<float> coefficients;
        coefficients.reserve(lens.size());
        for(const double c : lens) coefficients.push_back(f32(c));
        tf = dai::ImgTransformation(1280, 800, k, dai::CameraModel::Perspective, coefficients, e);
        tf.addCrop(x0, y0, 1200, 720).addScale(f32(s), f32(s));
    }
    dai::Point2f pixel(const cv::Vec3d& p) const {
        std::vector<cv::Point2d> out;
        cv::projectPoints(std::vector<cv::Point3d>{p}, cv::Vec3d(), cv::Vec3d(), intrinsics, lens, out);
        return {f32(s * (out[0].x - x0)), f32(s * (out[0].y - y0)), false};
    }
};

cv::Matx33d randomRotation(Rand& r, double maxAngle) {
    const double x = r.real(-1, 1), y = r.real(-1, 1), z = r.real(-1, 1);
    const cv::Vec3d v(x, y, z);
    const double angle = r.real(0.05, maxAngle);
    cv::Matx33d result;
    cv::Rodrigues(v * (angle / cv::norm(v)), result);
    return result;
}

cv::Vec3d randomVector(Rand& r, double reach) {
    const double x = r.real(-reach, reach), y = r.real(-reach, reach), z = r.real(-reach, reach);
    return {x, y, z};
}

cv::Vec3d pointInFront(Rand& r, double depthFrom, double depthTo) {
    const double x = r.real(-400, 400), y = r.real(-250, 250), z = r.real(depthFrom, depthTo);
    return {x, y, z};
}

const cv::Matx33d TURN_AROUND(-1, 0, 0, 0, 1, 0, 0, 0, -1);

}  // namespace

TEST_CASE("each way between two cameras gives the pixel of the same 3D point") {
    Rand r(seeds(150));
    const auto rotationA = randomRotation(r, 3);
    const cv::Vec3d tA = randomVector(r, 200), shift = randomVector(r, 200);
    const Camera first(r, rotationA, tA);
    const auto rotationB = rotationA * randomRotation(r, 0.5);
    const Camera second(r, rotationB, tA + shift);
    const cv::Vec3d pA = pointInFront(r, 900, 3000);
    const cv::Vec3d pB = second.rotation.t() * (first.rotation * pA + first.t - second.t);
    const auto a = first.pixel(pA), b = second.pixel(pB);
    const auto z = f32(pA[2]);

    auto from = a;
    CHECK(dist(first.tf.projectPointTo(second.tf, from, z), b) < PX);
    const auto [wa, ha] = first.tf.getSize();
    const auto [wb, hb] = second.tf.getSize();
    dai::Point2f norm(a.x / static_cast<float>(wa), a.y / static_cast<float>(ha), true);
    const auto out = first.tf.projectPointTo(second.tf, norm, z);
    CHECK(out.isNormalized());
    CHECK(dist({out.x * static_cast<float>(wb), out.y * static_cast<float>(hb), false}, b) < PX);
    const auto rect = first.tf.projectRectTo(second.tf, {a, SMALL_BOX, 0}, z);
    CHECK(dist(rect.center, b) < 2 * PX);
    auto resizedA = first.tf, resizedB = second.tf;
    resizedA.setSize(1024, 512), resizedB.setSize(256, 2048);
    const dai::RotatedRect box(a, {8, 4, false}, 0), boxB = resizedA.projectRectTo(resizedB, box, z),
                                                     normB = resizedA.projectRectTo(resizedB, box.normalize(1024, 512), z);
    CHECK(normB.isNormalized());
    const auto same = normB.denormalize(256, 2048);
    CHECK((dist(same.center, boxB.center) == 0 && same.size.width == boxB.size.width && same.size.height == boxB.size.height && same.angle == boxB.angle));

    const cv::Vec3d centimetresA = pA / 10, centimetresB = pB / 10;
    const auto p = toPoint(centimetresA);
    CHECK(dist(first.tf.remap3DPointTo(second.tf, p), toPoint(centimetresB)) < 1e-3f);
    CHECK(dist(second.tf.remap3DPointFrom(first.tf, p), toPoint(centimetresB)) < 1e-3f);
    CHECK(dist(first.tf.project3DPointTo(second.tf, p), b) < PX);
    CHECK(dist(second.tf.project3DPointFrom(first.tf, p), b) < PX);

    const auto rotationAToB = first.tf.getRotationMatrixTo(second.tf);
    for(const auto& unit : MILLIMETRES_PER_UNIT) {
        for(bool spec : {false, true}) {
            const auto t = first.tf.getTranslationVectorTo(second.tf, spec, unit.first);
            const cv::Vec3d expected = second.rotation.t() * ((spec ? first.spec : first.t) - (spec ? second.spec : second.t));
            for(size_t i = 0; i < 3; ++i) CHECK_THAT(f64(t[i]) * unit.second, WithinAbs(expected[static_cast<int>(i)], 1e-3));
        }
    }
    const auto expectedRotation = second.rotation.t() * first.rotation;
    for(size_t i = 0; i < 9; ++i) CHECK_THAT(f64(rotationAToB[i / 3][i % 3]), WithinAbs(expectedRotation.val[i], 1e-6));

    CHECK_THROWS_AS(first.tf.projectPointTo(second.tf, from, 0), std::runtime_error);
    const Camera lookingBackwards(r, rotationA * TURN_AROUND, tA);
    CHECK_THROWS_AS(first.tf.projectPointTo(lookingBackwards.tf, from, z), std::runtime_error);
}

TEST_CASE("without a translation the depth has no effect, and remap gives the pixel of the other camera, also in a turned frame") {
    Rand r(seeds(100));
    const auto rotationA = randomRotation(r, 3);
    const cv::Vec3d t = randomVector(r, 200);
    const Camera first(r, rotationA, t);
    const auto rotationB = rotationA * randomRotation(r, 0.5);
    const Camera second(r, rotationB, t);
    const cv::Vec3d pA = pointInFront(r, 1000, 1000);
    const auto a = first.pixel(pA), b = second.pixel(second.rotation.t() * first.rotation * pA);
    auto from = a;
    for(float z : {100.f, 1e4f}) CHECK(dist(first.tf.projectPointTo(second.tf, from, z), b) < PX);
    CHECK(dist(first.tf.remapPointTo(second.tf, a), b) < PX);
    CHECK(dist(first.tf.remapPointFrom(second.tf, b), a) < PX);
    const auto [wa, ha] = first.tf.getSize();
    const auto [wb, hb] = second.tf.getSize();
    const auto norm = first.tf.remapPointTo(second.tf, {a.x / static_cast<float>(wa), a.y / static_cast<float>(ha), true});
    CHECK(norm.isNormalized());
    CHECK(dist({norm.x * static_cast<float>(wb), norm.y * static_cast<float>(hb), false}, b) < PX);
    const auto rect = first.tf.remapRectTo(second.tf, {a, SMALL_BOX, 0});
    CHECK_FALSE(rect.isNormalized());
    CHECK(dist(rect.center, b) < 2 * PX);
    const auto normRect = first.tf.remapRectTo(second.tf, dai::RotatedRect(a, SMALL_BOX, 0).normalize(wa, ha));
    CHECK(normRect.isNormalized());
    CHECK(dist(normRect.denormalize(wb, hb).center, b) < 2 * PX);
    CHECK(dist(first.tf.remapRectFrom(second.tf, {b, SMALL_BOX, 0}).center, a) < 2 * PX);

    auto turned = second.tf;
    turned.addRotation(90, {600, 360});
    const dai::Point2f bTurned(600 - (b.y - 360), 360 + (b.x - 600), false);
    CHECK(dist(first.tf.remapPointTo(turned, a), bTurned) < PX);
    CHECK(dist(turned.remapPointTo(first.tf, bTurned), a) < PX);

    dai::ImgFrame fa, fb;
    fa.transformation = first.tf, fb.transformation = turned;
    fb.setInstanceNum(1);
    CHECK(dist(dai::ImgFrame::remapPointBetweenFrames(a, fa, fb), bTurned) < PX);
    CHECK(dist(dai::ImgFrame::remapPointBetweenFrames(bTurned, fb, fa), a) < PX);
    const Camera lookingBackwards(r, rotationA * TURN_AROUND, t);
    CHECK(std::isnan(first.tf.remapPointTo(lookingBackwards.tf, a).x));
}

TEST_CASE("two frames with one instance number have the same sensor") {
    const auto frame = [](unsigned w, unsigned h, float fx, float fy) {
        dai::ImgFrame f;
        f.setSourceSize(w, h).setSize(w, h).setInstanceNum(3);
        f.transformation = dai::ImgTransformation(w, h, {{{fx, 0, 320}, {0, fy, 240}, {0, 0, 1}}});
        return f;
    };
    const auto a = frame(640, 480, 500, 510);
    const dai::Rect rect(100, 50, 40, 30, false);
    CHECK_NOTHROW(dai::ImgFrame::remapPointBetweenFrames({100, 50, false}, a, a));
    CHECK_NOTHROW(dai::ImgFrame::remapRectBetweenFrames(rect, a, a));
    for(auto b : {frame(641, 480, 500, 510), frame(640, 481, 500, 510), frame(640, 480, 505, 510), frame(640, 480, 500, 515)}) {
        for(bool swap : {false, true}) {
            const auto& from = swap ? b : a;
            const auto& to = swap ? a : b;
            CHECK_THROWS_AS(dai::ImgFrame::remapPointBetweenFrames({100, 50, false}, from, to), std::runtime_error);
            CHECK_THROWS_AS(dai::ImgFrame::remapRectBetweenFrames(rect, from, to), std::runtime_error);
        }
        b.setInstanceNum(4);
        CHECK_NOTHROW(dai::ImgFrame::remapPointBetweenFrames({100, 50, false}, a, b));
        CHECK_NOTHROW(dai::ImgFrame::remapRectBetweenFrames(rect, a, b));
    }
}
