#include <opencv2/calib3d.hpp>
#include <set>

#include "../../../helpers/law_test.hpp"

namespace {

namespace m = dai::matrix;
using Vec = std::vector<std::vector<float>>;
using Quad = std::array<dai::Point2f, 4>;

constexpr double POSE_TOLERANCE = 1e-7;

float f32(double v) {
    return static_cast<float>(v);
}

double f64(float v) {
    return static_cast<double>(v);
}

cv::Vec3d randomVector(Rand& r, double lo, double hi) {
    const double x = r.real(lo, hi), y = r.real(lo, hi), z = r.real(lo, hi);
    return {x, y, z};
}

Mat4 randomPose(Rand& r, double maxTranslation) {
    const cv::Vec3d axis = randomVector(r, -1, 1);
    const double angle = r.real(0.1, 3.14);
    const cv::Vec3d v = axis * (angle / cv::norm(axis));
    const double tx = r.real(1, maxTranslation), ty = r.real(1, maxTranslation), tz = r.real(1, maxTranslation);
    return m::createTransformationMatrix(m::rvecToRotationMatrix(v.val), {f32(tx), f32(ty), f32(tz)});
}

Vec randomMatrix(Rand& r, size_t rows, size_t cols) {
    Vec a(rows, std::vector<float>(cols));
    for(auto& row : a) {
        for(auto& v : row) v = f32(r.real(-9, 9));
    }
    return a;
}

cv::Mat toCv(const Vec& a) {
    cv::Mat_<double> c(static_cast<int>(a.size()), static_cast<int>(a[0].size()));
    for(int i = 0; i < c.rows; ++i) {
        for(int j = 0; j < c.cols; ++j) c(i, j) = f64(a[static_cast<size_t>(i)][static_cast<size_t>(j)]);
    }
    return c;
}

cv::Matx33d turn(const cv::Vec3d& v) {
    cv::Matx33d rotation;
    cv::Rodrigues(v, rotation);
    return rotation;
}

void isPose(const dai::TransformData& t, const cv::Matx33d& rotation, const cv::Vec3d& p) {
    for(int i = 0; i < 16; ++i) {
        const int row = i / 4, col = i % 4;
        double expected = row == 3 && col == 3 ? 1 : 0;
        if(row < 3) expected = col == 3 ? p[row] : rotation(row, col);
        CHECK_THAT(t.transform.matrix[static_cast<size_t>(row)][static_cast<size_t>(col)], WithinAbs(expected, POSE_TOLERANCE));
    }
    const auto out = t.getTranslation();
    CHECK((out.x == p[0] && out.y == p[1] && out.z == p[2]));
}

dai::Point2f mapThrough(const Mat3& h, const dai::Point2f& p) {
    const double px = f64(p.x), py = f64(p.y);
    const double z = f64(h[2][0]) * px + f64(h[2][1]) * py + f64(h[2][2]);
    const double x = (f64(h[0][0]) * px + f64(h[0][1]) * py + f64(h[0][2])) / z;
    const double y = (f64(h[1][0]) * px + f64(h[1][1]) * py + f64(h[1][2])) / z;
    return {f32(x), f32(y), false};
}

dai::Point2f applyOpenCvAroundFirstCorners(const Quad& src, const Quad& dst, const dai::Point2f& p) {
    std::vector<cv::Point2f> a, b;
    for(size_t i = 0; i < 4; ++i) {
        a.emplace_back(src[i].x - src[0].x, src[i].y - src[0].y);
        b.emplace_back(dst[i].x - dst[0].x, dst[i].y - dst[0].y);
    }
    const cv::Matx33d h = cv::getPerspectiveTransform(a, b);
    const auto q = h * cv::Vec3d(f64(p.x) - f64(src[0].x), f64(p.y) - f64(src[0].y), 1);
    return {f32(q[0] / q[2] + f64(dst[0].x)), f32(q[1] / q[2] + f64(dst[0].y)), false};
}

float homographyTolerance(const Quad& from, const Quad& to) {
    float reach = 1, side = INFINITY, target = 0;
    for(size_t i = 0; i < 4; ++i) {
        reach = std::max({reach, from[i].x, from[i].y});
        side = std::min(side, dist(from[i], from[(i + 1) % 4]));
        target = std::max({target, dist(to[i], to[(i + 1) % 4]), to[i].x, to[i].y});
    }
    return 4e-6f * target * reach / side;
}

}  // namespace

TEST_CASE("a rotation vector and its matrix agree with Rodrigues in both directions, from 0 to 180 degrees") {
    Rand r(seeds(50));
    for(double angle : {0., 1e-7, 1e-3, 1., 3.0, CV_PI - 1e-4, CV_PI}) {
        CAPTURE(angle);
        cv::Vec3d v = randomVector(r, -1, 1);
        v *= angle / cv::norm(v);
        cv::Matx33d expected;
        cv::Rodrigues(v, expected);
        const auto rotation = m::rvecToRotationMatrix(v.val);
        for(size_t i = 0; i < 9; ++i) CHECK_THAT(rotation[i / 3][i % 3], WithinAbs(expected.val[i], 1.2e-7));
        CHECK_NOTHROW(m::validateRotationMatrix3x3(rotation));

        const auto back = m::rotationMatrixToVector(rotation);
        REQUIRE(back.size() == 3);
        double plus = 0, minus = 0;
        for(size_t i = 0; i < 3; ++i) {
            plus = std::max(plus, std::abs(f64(back[i]) - v[static_cast<int>(i)]));
            minus = std::max(minus, std::abs(f64(back[i]) + v[static_cast<int>(i)]));
        }
        const bool halfTurnHasTwoVectors = angle == CV_PI;
        CHECK((halfTurnHasTwoVectors ? std::min(plus, minus) : plus) < (angle < 0.01 ? 1e-9 + 1e-6 * angle : 2e-6));
    }
}

TEST_CASE("a rigid transform or a matrix times its inverse is the identity") {
    Rand r(seeds(50));
    const Mat3 identity3 = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const Mat4 identity4 = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}}, pose = randomPose(r, 300);
    auto rows = m::toVecMatrix4x4(pose);
    const double tol = 1e-4;
    CHECK(maxDiff(m::matMul(m::invertSe3Matrix4x4(pose), pose), identity4) < tol);
    CHECK(maxDiff(m::matMul(pose, m::invertSe3Matrix4x4(pose)), identity4) < tol);
    const auto inverted = m::invertSe3(m::extractRotationMatrix(rows), m::extractTranslationVector(rows));
    const auto& t = inverted.second;
    CHECK(maxDiff(m::matMul(m::createTransformationMatrix(inverted.first, {t[0], t[1], t[2]}), pose), identity4) < tol);
    const auto original = rows;
    m::invertSe3Matrix4x4InPlace(rows);
    CHECK(m::isIdentity4x4(m::matMul(rows, original), f32(tol)));
    CHECK_FALSE(m::isIdentity4x4(original, f32(tol)));

    Mat3 general;
    for(size_t i = 0; i < 9; ++i) general[i / 3][i % 3] = f32(r.real(-1, 1) + (i % 4 ? 0 : 4));
    CHECK(maxDiff(m::matMul(general, m::getMatrixInverse(general)), identity3) < 2e-6);
    auto a = m::matrix3x3ToVectorMatrix(general);
    Vec inverse;
    REQUIRE(m::matInv(a, inverse));
    CHECK(maxDiff(m::vectorMatrixToMatrix3x3(m::matMul(a, inverse)), identity3) < 2e-6);
    const std::array<std::array<float, 2>, 2> upperLeft = {{{general[0][0], general[0][1]}, {general[1][0], general[1][1]}}},
                                              inverse2 = m::getMatrixInverse(upperLeft);
    CHECK_THAT(f64(upperLeft[0][0] * inverse2[0][0] + upperLeft[0][1] * inverse2[1][0]), WithinAbs(1, 1e-6));
    CHECK_THAT(f64(upperLeft[0][0] * inverse2[0][1] + upperLeft[0][1] * inverse2[1][1]), WithinAbs(0, 1e-6));
    CHECK_THAT(f64(upperLeft[1][0] * inverse2[0][0] + upperLeft[1][1] * inverse2[1][0]), WithinAbs(0, 1e-6));
    CHECK_THROWS_AS(m::getMatrixInverse(Mat3{{{1, 2, 3}, {2, 4, 6}, {0, 0, 1}}}), std::runtime_error);
    CHECK_THROWS_AS(m::getMatrixInverse(std::array<std::array<float, 2>, 2>{{{1, 2}, {2, 4}}}), std::runtime_error);
}

TEST_CASE("a product has the elements of OpenCV for each size, and one other element is another matrix") {
    Rand r(seeds(30));
    const auto n = static_cast<size_t>(r.integer(1, 5)), k = static_cast<size_t>(r.integer(1, 5)), q = static_cast<size_t>(r.integer(1, 5));
    const auto a = randomMatrix(r, n, k), b = randomMatrix(r, k, q);
    constexpr double tol = 1e-4;
    CHECK(maxAbs(toCv(m::matMul(a, b)), toCv(a) * toCv(b)) < tol);
    CHECK(m::mateq(a, a));
    CHECK(m::mateq(Vec{}, Vec{}));
    CHECK_FALSE(m::mateq(a, randomMatrix(r, n + 1, k)));
    CHECK_FALSE(m::mateq(a, randomMatrix(r, n, k + 1)));
    for(size_t i = 0; i < n * k; ++i) {
        auto other = a;
        other[i / k][i % k] += 0.01f;
        CHECK_FALSE(m::mateq(a, other));
        CHECK_FALSE(m::mateq(other, a));
    }
    const Mat4 first = randomPose(r, 9), second = randomPose(r, 9);
    CHECK(maxAbs(toCv(m::toVecMatrix4x4(m::matMul(first, second))), toCv(m::toVecMatrix4x4(first)) * toCv(m::toVecMatrix4x4(second))) < tol);
    std::array<float, 4> x{};
    for(auto& v : x) v = f32(r.real(1, 9));
    const auto h = m::dehomogenizePoint4(x);
    const auto h3 = m::dehomogenizePoint3({x[0], x[1], x[2]});
    for(size_t i = 0; i < 4; ++i) CHECK_THAT(f64(h[i]), WithinAbs(f64(x[i]) / f64(x[3]), 1e-6));
    for(size_t i = 0; i < 3; ++i) CHECK_THAT(f64(h3[i]), WithinAbs(f64(x[i]) / f64(x[2]), 1e-6));
}

TEST_CASE("a matrix with a missing row, one more row or a short row is refused, and a point at infinity too") {
    Rand r(1);
    Vec identity = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    const std::vector<float> t = {1, 2, 3};
    const auto three = randomMatrix(r, 3, 3), fourColumns = randomMatrix(r, 3, 4);
    CHECK(m::extractRotationMatrix(three) == three);
    CHECK(m::extractTranslationVector(fourColumns) == std::vector<float>{fourColumns[0][3], fourColumns[1][3], fourColumns[2][3]});
    for(size_t rows = 0; rows <= 4; ++rows) {
        for(size_t cols = 2; cols <= 4; ++cols) {
            for(size_t shortRow = 0; shortRow < rows; ++shortRow) {
                CAPTURE(rows, cols, shortRow);
                auto damaged = randomMatrix(r, rows, 3);
                damaged[shortRow].resize(cols, 1);
                if(cols != 4) CHECK_THROWS_AS(m::extractTranslationVector(damaged), std::invalid_argument);
                if(rows < 3 || (cols < 3 && shortRow < 3)) CHECK_THROWS_AS(m::extractRotationMatrix(damaged), std::invalid_argument);
                CHECK_THROWS_AS(m::invertSe3Matrix4x4InPlace(damaged), std::invalid_argument);
                if(cols != 3 && rows > 1) CHECK_THROWS_AS(m::matMul(damaged, identity), std::runtime_error);
                if(cols != 3 && rows == 4) CHECK_THROWS_AS(m::matMul(identity, damaged), std::runtime_error);
                if(rows == 3 && cols == 3) continue;
                CHECK_THROWS_AS(m::createTransformationMatrix(damaged, {}), std::invalid_argument);
                CHECK_THROWS_AS(m::rotationMatrixToVector(damaged), std::invalid_argument);
                CHECK_THROWS_AS(m::vectorMatrixToMatrix3x3(damaged), std::invalid_argument);
                CHECK_THROWS_AS(m::invertSe3(damaged, t), std::invalid_argument);
            }
        }
    }
    identity.push_back(identity[0]);
    CHECK_THROWS_AS(m::invertSe3Matrix4x4InPlace(identity), std::invalid_argument);
    CHECK_THROWS_AS(m::matMul(randomMatrix(r, 2, 2), randomMatrix(r, 3, 2)), std::runtime_error);
    CHECK_THROWS_WITH(m::matMul(Vec{t, {1, 2}}, randomMatrix(r, 3, 2)), Catch::Matchers::ContainsSubstring("rows of the matrix A"));
    CHECK_THROWS_AS(m::matMul({}, identity), std::runtime_error);
    CHECK_THROWS_AS(m::matMul(identity, {}), std::runtime_error);
    CHECK_THROWS_AS(m::dehomogenizePoint4({1, 2, 3, 0}), std::runtime_error);
    CHECK_THROWS_AS(m::dehomogenizePoint3({1, 2, 0}), std::runtime_error);
}

TEST_CASE("only an orthonormal 3x3 matrix with determinant 1 is a rotation") {
    Rand r(seeds(20));
    const auto rotation = m::extractRotationMatrix(m::toVecMatrix4x4(randomPose(r, 2)));
    const auto changed = [&](const std::function<void(Vec&)>& change) {
        auto x = rotation;
        change(x);
        return x;
    };
    const auto isRefused = [](const Vec& x) { CHECK_THROWS_AS(m::validateRotationMatrix3x3(x), std::runtime_error); };
    CHECK_NOTHROW(m::validateRotationMatrix3x3(changed([&](Vec& x) {
        for(auto& row : x) {
            for(auto& v : row) v += f32(r.real(-1e-4, 1e-4));
        }
    })));
    for(size_t c = 0; c < 3; ++c) {
        CAPTURE(c);
        for(const float factor : {1.01f, -1.f}) {
            isRefused(changed([&](Vec& x) {
                for(auto& row : x) row[c] *= factor;
            }));
        }
        isRefused(changed([&](Vec& x) {
            for(auto& row : x) row[c] += 0.01f * row[(c + 1) % 3];
        }));
        const auto column = static_cast<size_t>(r.integer(0, 2));
        isRefused(changed([&](Vec& x) { x[c][column] = NAN; }));
        isRefused(changed([&](Vec& x) { x[c].pop_back(); }));
    }
    isRefused(changed([](Vec& x) { x.pop_back(); }));
    isRefused({{1, 0}, {0, 1}});
    isRefused({});
}

TEST_CASE("a rectification takes each lens of OpenCV and refuses another number of coefficients") {
    const cv::Mat camera = (cv::Mat_<float>(3, 3) << 800, 0, 640, 0, 800, 400, 0, 0, 1), identity = cv::Mat::eye(3, 3, CV_32FC1),
                  baseline = (cv::Mat_<float>(1, 3) << -7.5f, 0, 0);
    const std::set<size_t> documentedCoefficientCounts = {0, 4, 5, 8, 12, 14};
    for(size_t n = 0; n < 16; ++n) {
        CAPTURE(n);
        const auto lens = m::vecToCvMat(std::vector<float>(n, 0.01f)), none = m::vecToCvMat({});
        for(const auto& lenses : {std::pair{lens, none}, {none, lens}}) {
            const auto rectify = [&] { return m::computeRectificationMatrices(camera, lenses.first, camera, lenses.second, {1280, 800}, identity, baseline); };
            if(!documentedCoefficientCounts.count(n)) {
                CHECK_THROWS_AS(rectify(), cv::Exception);
            } else {
                const auto rectified = rectify();
                CHECK(std::max(maxAbs(rectified.first, identity), maxAbs(rectified.second, identity)) < 1e-7);
            }
        }
    }
}

TEST_CASE("the homography takes each corner to its partner, and the way back is its inverse") {
    const auto seed = seeds(103);
    Rand r(seed);
    const auto quad = [&](double size) {
        Quad q;
        const double x = r.real(0, 3 * size), y = r.real(0, 3 * size);
        for(size_t i = 0; i < 4; ++i) {
            const double dx = r.real(-0.2, 0.2), dy = r.real(-0.2, 0.2);
            q[i] = dai::Point2f(f32(x + size * ((i == 1 || i == 2) + dx)), f32(y + size * ((i > 1) + dy)), false);
        }
        return q;
    };
    const double size = std::pow(10, r.real(0, 3.3));
    Quad corners = quad(seed % 3 ? size : 1);
    Quad partners = quad(size);
    const bool fixedRow = seed >= 100 && seed <= 102;
    if(seed == 100) {
        corners = {{{0, 0}, {640, 0}, {640, 480}, {0, 480}}};
        partners = {{{24, 40}, {612, 18}, {590, 458}, {52, 470}}};
    }
    if(seed == 101) {
        corners = {{{915, 122}, {923, 104}, {937.5f, 104}, {929.5f, 122.5f}}};
        partners = {{{0, 0}, {219, 0}, {219, 159}, {0, 159}}};
    }
    if(seed == 102) {
        corners = {{{112.5f, 37.25f}, {504.75f, 91}, {468, 356.5f}, {86.25f, 330.75f}}};
        partners = {{{8, 16}, {420, 4}, {448, 284}, {36, 300}}};
    }
    const auto forward = m::getHomographyMatrix(corners, partners), back = m::getHomographyMatrix(partners, corners);
    const float tol = fixedRow ? 1e-3f : homographyTolerance(corners, partners), tolBack = fixedRow ? 1e-3f : homographyTolerance(partners, corners);
    for(size_t i = 0; i < 4; ++i) {
        CHECK(dist(mapThrough(forward, corners[i]), partners[i]) < tol);
        CHECK(dist(mapThrough(back, partners[i]), corners[i]) < tolBack);
        const dai::Point2f p((corners[i].x + corners[(i + 1) % 4].x) / 2, (corners[i].y + corners[(i + 1) % 4].y) / 2, false);
        CHECK(dist(mapThrough(forward, p), applyOpenCvAroundFirstCorners(corners, partners, p)) < tol);
    }
}

TEST_CASE("three source points on one line and points that are not finite have no homography") {
    const Quad square = {{{0, 0}, {1, 0}, {1, 1}, {0, 1}}}, line = {{{0, 0}, {0.5f, 0.5f}, {1, 1}, {0, 1}}};
    CHECK_THROWS_AS(m::getHomographyMatrix(line, square), std::runtime_error);
    CHECK_THROWS_AS(m::getHomographyMatrix({{{2, 2}, {2, 2}, {2, 2}, {2, 2}}}, square), std::runtime_error);
    for(size_t i = 0; i < 16; ++i) {
        for(float bad : {INFINITY, -INFINITY, NAN}) {
            auto a = square, b = square;
            auto& p = (i < 8 ? a : b)[i % 4];
            (i % 8 < 4 ? p.x : p.y) = bad;
            CHECK_THROWS_AS(m::getHomographyMatrix(a, b), std::runtime_error);
        }
    }
}

TEST_CASE("a pose is the same rotation as a matrix, as a quaternion of any length and as roll, pitch and yaw") {
    const auto seed = seeds(200);
    Rand r(seed);
    const cv::Vec3d p = randomVector(r, -9, 9);
    cv::Vec3d axis = randomVector(r, -1, 1);
    const double smallParts[3] = {0.1, 1e-6, 0};
    if(seed % 4 != 0) {
        axis *= smallParts[seed % 3];
        axis[static_cast<int>(seed % 4) - 1] = 1;
    }
    axis /= cv::norm(axis);
    const double a = seed % 5 ? r.real(-CV_PI, CV_PI) : CV_PI * r.integer(-1, 1), k = r.real(0.1, 5), s = std::sin(a / 2), c = std::cos(a / 2);
    const auto rotation = turn(axis * a);
    const dai::TransformData fromQuaternion(p[0], p[1], p[2], k * s * axis[0], k * s * axis[1], k * s * axis[2], k * c);
    isPose(fromQuaternion, rotation, p);
    const auto q = fromQuaternion.getQuaternion();
    const double sameOrOpposite = std::abs(q.qx * s * axis[0] + q.qy * s * axis[1] + q.qz * s * axis[2] + q.qw * c);
    CHECK_THAT(sameOrOpposite, WithinAbs(1, POSE_TOLERANCE));
    CHECK_THAT(q.qx * q.qx + q.qy * q.qy + q.qz * q.qz + q.qw * q.qw, WithinAbs(1, POSE_TOLERANCE));

    const double roll = r.real(-3.1, 3.1), pitch = r.real(-1.5, 1.5), yaw = r.real(-3.1, 3.1);
    const dai::TransformData fromEuler(p[0], p[1], p[2], roll, pitch, yaw);
    isPose(fromEuler, turn({0, 0, yaw}) * turn({0, pitch, 0}) * turn({roll, 0, 0}), p);
    const auto e = fromEuler.getRotationEuler();
    CHECK((std::abs(e.x - roll) < POSE_TOLERANCE && std::abs(e.y - pitch) < POSE_TOLERANCE && std::abs(e.z - yaw) < POSE_TOLERANCE));
}

TEST_CASE("roll and yaw at a pitch of -90 degrees give the same rotation again") {
    Rand r(seeds(20));
    const double roll = r.real(-3, 3), yaw = r.real(-3, 3);
    const auto e = dai::TransformData(0, 0, 0, roll, -CV_PI / 2, yaw).getRotationEuler();
    isPose(dai::TransformData(0, 0, 0, e.x, e.y, e.z), turn({0, 0, yaw}) * turn({0, -CV_PI / 2, 0}) * turn({roll, 0, 0}), {});
}
