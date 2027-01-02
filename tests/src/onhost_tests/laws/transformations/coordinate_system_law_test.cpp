#include <functional>
#include <opencv2/calib3d.hpp>

#include "../../../helpers/law_test.hpp"
#include "resize_convention.hpp"

namespace {

using S = dai::CameraBoardSocket;
using Unit = dai::LengthUnit;
using T = dai::ImgTransformation;

constexpr double CENTIMETRE_TOLERANCE = 2e-3;
const std::pair<Unit, double> CENTIMETRES_PER_UNIT[] = {
    {Unit::METER, 100}, {Unit::CENTIMETER, 1}, {Unit::MILLIMETER, 0.1}, {Unit::INCH, 2.54}, {Unit::FOOT, 30.48}};

T camera(const std::string& device = "a", S socket = S::CAM_A) {
    dai::Extrinsics e({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {1, 2, 3}, socket);
    e.toDeviceId = device;
    return T(640, 480, {{{500, 0, 320}, {0, 510, 240}, {0, 0, 1}}}, dai::CameraModel::Perspective, {0.1f, 0.2f}, e);
}

void changeIntrinsic(T& t, size_t i, float v) {
    auto k = t.getSourceIntrinsicMatrix();
    k[i / 3][i % 3] += v;
    t.setIntrinsicMatrix(k);
}

void changePose(T& t, const std::function<void(dai::Extrinsics&)>& change) {
    auto e = t.getExtrinsics();
    change(e);
    t.setExtrinsics(e);
}

struct Pose {
    cv::Matx33d rotation;
    cv::Vec3d t;
    dai::Extrinsics e;
    Pose(Rand& r, const std::string& device, S socket) {
        const double x = r.real(-1, 1), y = r.real(-1, 1), z = r.real(-1, 1);
        const cv::Vec3d v(x, y, z);
        const double angle = r.real(0.01, 3.14);
        cv::Rodrigues(v * (angle / cv::norm(v)), rotation);
        const double tx = r.real(-300, 300), ty = r.real(-300, 300), tz = r.real(-300, 300);
        t = {tx, ty, tz};
        const auto unit = CENTIMETRES_PER_UNIT[r.integer(0, 4)];
        std::vector<std::vector<float>> rot(3, std::vector<float>(3));
        for(size_t i = 0; i < 9; ++i) rot[i / 3][i % 3] = static_cast<float>(rotation.val[i]);
        const dai::Point3f inUnit(static_cast<float>(t[0] / unit.second), static_cast<float>(t[1] / unit.second), static_cast<float>(t[2] / unit.second));
        e = dai::Extrinsics(rot, inUnit, socket, unit.first);
        e.toDeviceId = device;
    }
    cv::Vec3d operator()(const cv::Vec3d& p) const {
        return rotation * p + t;
    }
};

T scaledAndCropped(const Pose& p) {
    auto t = T(640, 480, {{{500, 0, 330}, {0, 510, 250}, {0, 0, 1}}}, dai::CameraModel::Perspective, {0.1f, -0.2f}, p.e);
    return t.addScale(2, 1.5f).addCrop(10, 20, 300, 200);
}

bool mapsTo(const Mat4& m, const cv::Vec3d& p, const cv::Vec3d& expected) {
    const auto out = dai::matrix::transformPoint3f(m, {static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
    return cv::norm(cv::Vec3d(static_cast<double>(out.x), static_cast<double>(out.y), static_cast<double>(out.z)) - expected) < CENTIMETRE_TOLERANCE;
}

bool sameCrops(const T& a, const T& b) {
    const auto x = a.getSrcCrops(), y = b.getSrcCrops();
    if(x.size() != y.size()) return false;
    for(size_t i = 0; i < x.size(); ++i) {
        if(dist(x[i].center, y[i].center) != 0 || x[i].size.width != y[i].size.width || x[i].size.height != y[i].size.height || x[i].angle != y[i].angle)
            return false;
    }
    return !x.empty();
}

}  // namespace

TEST_CASE("two origins are the same for equal devices and equal sockets, and AUTO is a joker without a pose") {
    int compatible = 0;
    for(std::string d1 : {"", "a", "b"}) {
        for(auto s1 : {S::AUTO, S::CAM_A, S::CAM_B}) {
            for(std::string d2 : {"", "a", "b"}) {
                for(auto s2 : {S::AUTO, S::CAM_A, S::CAM_B}) {
                    CAPTURE(d1, s1, d2, s2);
                    const auto x = camera(d1, s1), y = camera(d2, s2);
                    const bool known = s1 != S::AUTO && s2 != S::AUTO, same = d1 == d2 && (!known || s1 == s2);
                    CHECK(x.getExtrinsics().hasCompatibleCoordinateSystem(y.getExtrinsics()) == same);
                    CHECK(x.isAlignedTo(y) == same);
                    CHECK(x.isEqualTransformation(y) == (d1 == d2 && s1 == s2));
                    if(same && known) {
                        CHECK_NOTHROW(x.getExtrinsicsTransformationMatrixTo(y));
                    } else {
                        CHECK_THROWS_AS(x.getExtrinsicsTransformationMatrixTo(y), std::runtime_error);
                    }
                    if(same) {
                        CHECK(dist(x.remapPointTo(y, {10, 20, false}), {10, 20, false}) < 1e-3f);
                    } else if(known) {
                        CHECK_THROWS_AS(x.remapPointTo(y, {10, 20, false}), std::runtime_error);
                    }
                    compatible += same;
                }
            }
        }
    }
    CHECK(compatible == 21);
    const T replayed(640, 480);
    auto known = replayed;
    changePose(known, [](dai::Extrinsics& e) {
        e.toDeviceId = "a";
        e.toCameraSocket = S::CAM_A;
    });
    CHECK_FALSE(known.getExtrinsics().hasCompatibleCoordinateSystem(replayed.getExtrinsics()));
    CHECK_FALSE(known.isAlignedTo(replayed));
    CHECK(dist(replayed.remapPointTo(known, {10, 20, false}), {10, 20, false}) < 1e-3f);
}

TEST_CASE("a change of one field is a different transformation, and an unaligned one when the pixels move") {
    struct Row {
        const char* field;
        bool equal;
        int aligned;
        std::function<void(T&)> change;
    };
    static constexpr int ALIGNMENT_IGNORES_THE_POSE = -1;
    const float cxAfterScale = static_cast<float>(160 + FIXED_POINT_OF_RESIZE / 2), cyAfterScale = static_cast<float>(120 + FIXED_POINT_OF_RESIZE / 2);
    const Row rows[] = {
        {"nothing", true, true, [](T&) {}},
        {"fx", false, false, [](T& t) { changeIntrinsic(t, 0, 5); }},
        {"fy", false, false, [](T& t) { changeIntrinsic(t, 4, 5); }},
        {"cx", false, false, [](T& t) { changeIntrinsic(t, 2, 5); }},
        {"cy", false, false, [](T& t) { changeIntrinsic(t, 5, 5); }},
        {"fx in the calibration noise", false, true, [](T& t) { changeIntrinsic(t, 0, 0.5f); }},
        {"width", false, false, [](T& t) { t.setSize(639, 480); }},
        {"height", false, false, [](T& t) { t.setSize(640, 479); }},
        {"source width", false, true, [](T& t) { t.setSourceSize(639, 480); }},
        {"source height", false, true, [](T& t) { t.setSourceSize(640, 479); }},
        {"scale in the matrix and not in K",
         false,
         true,
         [&](T& t) { t.addScale(2, 2).setSize(640, 480).setIntrinsicMatrix({{{250, 0, cxAfterScale}, {0, 255, cyAfterScale}, {0, 0, 1}}}); }},
        {"matrix", false, false, [](T& t) { t.addFlipHorizontal(); }},
        {"rotation of the image", false, false, [](T& t) { t.addRotation(1, {320, 240}); }},
        {"camera model", false, false, [](T& t) { t.setDistortionModel(dai::CameraModel::Fisheye); }},
        {"coefficient", false, false, [](T& t) { t.setDistortionCoefficients({0.1f, 0.21f}); }},
        {"last coefficient is not there", false, false, [](T& t) { t.setDistortionCoefficients({0.1f}); }},
        {"more coefficients of zero", false, true, [](T& t) { t.setDistortionCoefficients({0.1f, 0.2f, 0, 0, 0}); }},
        {"one more coefficient", false, false, [](T& t) { t.setDistortionCoefficients({0.1f, 0.2f, 0, 0, 0.01f}); }},
        {"rotation", false, ALIGNMENT_IGNORES_THE_POSE, [](T& t) { changePose(t, [](auto& e) { e.rotationMatrix = {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}; }); }},
        {"translation x", false, ALIGNMENT_IGNORES_THE_POSE, [](T& t) { changePose(t, [](auto& e) { e.setTranslationVector({1.1f, 2, 3}); }); }},
        {"translation y", false, ALIGNMENT_IGNORES_THE_POSE, [](T& t) { changePose(t, [](auto& e) { e.translation.y += 0.1f; }); }},
        {"translation z", false, ALIGNMENT_IGNORES_THE_POSE, [](T& t) { changePose(t, [](auto& e) { e.translation.z += 0.1f; }); }},
        {"translation in another unit", true, true, [](T& t) { changePose(t, [](auto& e) { e = e.withLengthUnit(Unit::METER); }); }},
        {"unit without a conversion", false, ALIGNMENT_IGNORES_THE_POSE, [](T& t) { changePose(t, [](auto& e) { e.lengthUnit = Unit::METER; }); }},
    };
    for(const auto& row : rows) {
        CAPTURE(row.field);
        const auto base = camera();
        auto t = base;
        row.change(t);
        CHECK(base.isEqualTransformation(t) == row.equal);
        CHECK(t.isEqualTransformation(base) == row.equal);
        if(row.aligned == ALIGNMENT_IGNORES_THE_POSE) continue;
        CHECK(base.isAlignedTo(t) == static_cast<bool>(row.aligned));
        CHECK(t.isAlignedTo(base) == static_cast<bool>(row.aligned));
    }
}

TEST_CASE("a rebase puts the second rigid transform after the first one, and changes only the extrinsics") {
    Rand r(seeds(100));
    const Pose local(r, "local", S::CAM_A), other(r, "local", S::CAM_A), bridge(r, "global", S::CAM_B), world(r, "world", S::CAM_C);
    const auto before = scaledAndCropped(local);
    auto t = before, u = scaledAndCropped(other);
    CHECK(&t.rebaseExtrinsics(bridge.e) == &t);
    u.rebaseExtrinsics(bridge.e);
    const double px = r.real(-300, 300), py = r.real(-300, 300), pz = r.real(30, 300);
    const cv::Vec3d p(px, py, pz);
    const auto e = t.getExtrinsics();
    CHECK(mapsTo(e.getTransformationMatrix(), p, bridge(local(p))));
    CHECK(e.toDeviceId == "global");
    CHECK(e.toCameraSocket == S::CAM_B);
    CHECK(e.lengthUnit == Unit::CENTIMETER);
    CHECK(mapsTo(t.getExtrinsicsTransformationMatrixTo(u), p, other.rotation.t() * (local(p) - other.t)));
    t.rebaseExtrinsics(world.e);
    CHECK(mapsTo(t.getExtrinsics().getTransformationMatrix(), p, world(bridge(local(p)))));

    CHECK(t.getMatrix() == before.getMatrix());
    CHECK(sameCrops(t, before));
    t.setExtrinsics(before.getExtrinsics());
    CHECK(t.isEqualTransformation(before));
}

TEST_CASE("a rebase refuses extrinsics without a complete rigid pose, and then changes nothing") {
    Rand r(1);
    const Pose local(r, "local", S::CAM_A), bridge(r, "global", S::CAM_B);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::pair<const char*, std::function<void(dai::Extrinsics&)>> errors[] = {
        {"no device", [](auto& e) { e.toDeviceId = ""; }},
        {"no socket", [](auto& e) { e.toCameraSocket = S::AUTO; }},
        {"no unit", [](auto& e) { e.lengthUnit = Unit::CUSTOM; }},
        {"no rotation", [](auto& e) { e.rotationMatrix.clear(); }},
        {"scaled rotation",
         [](auto& e) {
             for(auto& row : e.rotationMatrix) {
                 for(auto& v : row) v *= 1.01f;
             }
         }},
        {"mirror",
         [](auto& e) {
             for(auto& row : e.rotationMatrix) row[0] *= -1;
         }},
        {"x is not a number", [nan](auto& e) { e.translation.x = nan; }},
        {"y is not finite", [](auto& e) { e.translation.y = std::numeric_limits<float>::infinity(); }},
        {"z is not a number", [nan](auto& e) { e.translation.z = nan; }},
    };
    for(int socket = 0; socket <= static_cast<int>(S::CBA); ++socket) {
        auto a = local, b = bridge;
        a.e.toCameraSocket = b.e.toCameraSocket = static_cast<S>(socket);
        CHECK_NOTHROW(scaledAndCropped(a).rebaseExtrinsics(b.e));
    }
    for(const auto& error : errors) {
        CAPTURE(error.first);
        auto a = local.e, b = bridge.e;
        error.second(a);
        error.second(b);
        auto t = scaledAndCropped(local);
        CHECK_THROWS_AS(t.rebaseExtrinsics(b), std::invalid_argument);
        CHECK(t.isEqualTransformation(scaledAndCropped(local)));
        t.setExtrinsics(a);
        CHECK_THROWS_AS(t.rebaseExtrinsics(bridge.e), std::invalid_argument);
    }
}
