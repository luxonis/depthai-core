#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "depthai/pipeline/datatype/TransformData.hpp"

namespace {

constexpr double PI = 3.14159265358979323846;

void requireRotationMatricesClose(const std::array<std::array<double, 4>, 4>& a, const std::array<std::array<double, 4>, 4>& b, double tol = 1e-9) {
    for(std::size_t r = 0; r < 3; ++r) {
        for(std::size_t c = 0; c < 3; ++c) {
            CAPTURE(r, c, a[r][c], b[r][c]);
            CHECK(a[r][c] == Catch::Approx(b[r][c]).margin(tol));
        }
    }
}

void requireValidSO3(const std::array<std::array<double, 4>, 4>& m, double tol = 1e-9) {
    for(std::size_t i = 0; i < 3; ++i) {
        for(std::size_t j = 0; j < 3; ++j) {
            double dot = 0.0;
            for(std::size_t k = 0; k < 3; ++k) {
                dot += m[k][i] * m[k][j];
            }
            const double expected = (i == j) ? 1.0 : 0.0;
            CHECK(dot == Catch::Approx(expected).margin(tol));
        }
    }
    const double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                       + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    CHECK(det == Catch::Approx(1.0).margin(tol));
    CHECK(m[3][0] == 0.0);
    CHECK(m[3][1] == 0.0);
    CHECK(m[3][2] == 0.0);
    CHECK(m[3][3] == 1.0);
}

}  // namespace

TEST_CASE("TransformData Euler-matrix roundtrip holds for general angles and both gimbal-lock poles") {
    const double roll = GENERATE(-2.3, -0.7, 0.0, 0.5, 1.9);
    const double pitch = GENERATE(
        -PI / 2.0, -PI / 2.0 + 1e-13, -PI / 2.0 + 1e-7, -PI / 2.0 + 1e-6, -0.8, 0.0, 0.6, PI / 2.0 - 1e-6, PI / 2.0 - 1e-7, PI / 2.0 - 1e-13, PI / 2.0);
    const double yaw = GENERATE(-2.1, -0.4, 0.0, 0.9, 2.5);
    CAPTURE(roll, pitch, yaw);

    const dai::TransformData td(1.5, -2.5, 3.25, roll, pitch, yaw);
    requireValidSO3(td.transform.matrix);

    const auto translation = td.getTranslation();
    CHECK(translation.x == Catch::Approx(1.5));
    CHECK(translation.y == Catch::Approx(-2.5));
    CHECK(translation.z == Catch::Approx(3.25));

    const auto euler = td.getRotationEuler();
    REQUIRE(std::isfinite(euler.x));
    REQUIRE(std::isfinite(euler.y));
    REQUIRE(std::isfinite(euler.z));

    const dai::TransformData reconstructed(translation.x, translation.y, translation.z, euler.x, euler.y, euler.z);
    requireRotationMatricesClose(td.transform.matrix, reconstructed.transform.matrix);
}

TEST_CASE("TransformData::getRotationEuler stays finite when m[2][0] drifts past +-1") {
    for(const double m20 : {-1.0 - 1e-15, -1.0 - 1e-12, 1.0 + 1e-15, 1.0 + 1e-12}) {
        CAPTURE(m20);
        dai::TransformData td(0.0, 0.0, 0.0, 0.4, m20 < 0.0 ? PI / 2.0 : -PI / 2.0, -0.3);
        td.transform.matrix[2][0] = m20;

        const auto euler = td.getRotationEuler();
        REQUIRE(std::isfinite(euler.x));
        REQUIRE(std::isfinite(euler.y));
        REQUIRE(std::isfinite(euler.z));

        const dai::TransformData reconstructed(0.0, 0.0, 0.0, euler.x, euler.y, euler.z);
        td.transform.matrix[2][0] = std::clamp(m20, -1.0, 1.0);
        requireRotationMatricesClose(td.transform.matrix, reconstructed.transform.matrix);
    }
}

TEST_CASE("TransformData quaternion constructor rejects zero or non-finite quaternions") {
    REQUIRE_THROWS_AS(dai::TransformData(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0), std::invalid_argument);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    REQUIRE_THROWS_AS(dai::TransformData(0.0, 0.0, 0.0, nan, 0.0, 0.0, 1.0), std::invalid_argument);
    REQUIRE_THROWS_AS(dai::TransformData(0.0, 0.0, 0.0, inf, 0.0, 0.0, 1.0), std::invalid_argument);
}
