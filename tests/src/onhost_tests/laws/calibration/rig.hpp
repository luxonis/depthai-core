#pragma once
#include <opencv2/calib3d.hpp>

#include "../../../helpers/law_test.hpp"
using Catch::Matchers::ContainsSubstring;
using S = dai::CameraBoardSocket;
using Unit = dai::LengthUnit;
using D4 = cv::Matx44d;
using Rows = std::vector<std::vector<float>>;

const Rows IDENTITY = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
const std::array<std::pair<Unit, double>, 5> UNITS_PER_CM = {
    {{Unit::METER, 0.01}, {Unit::CENTIMETER, 1}, {Unit::MILLIMETER, 10}, {Unit::INCH, 1 / 2.54}, {Unit::FOOT, 1 / 30.48}}};

struct Pose {
    D4 calibrated, specified;
    const D4& of(bool specification) const {
        return specification ? specified : calibrated;
    }
};
inline D4 rigid(const cv::Vec3d& turn, const cv::Vec3d& at) {
    cv::Matx33d m;
    cv::Rodrigues(turn, m);
    return {m(0, 0), m(0, 1), m(0, 2), at[0], m(1, 0), m(1, 1), m(1, 2), at[1], m(2, 0), m(2, 1), m(2, 2), at[2], 0, 0, 0, 1};
}
inline Pose randomPose(Rand& r, double reach) {
    const cv::Vec3d axis{r.real(-1, 1), r.real(-1, 1), r.real(-1, 1)};
    const cv::Vec3d turn = axis * (r.real(0.1, 3.14) / cv::norm(axis));
    const cv::Vec3d at{r.real(1, reach), r.real(1, reach), r.real(1, reach)}, specified{r.real(1, reach), r.real(1, reach), r.real(1, reach)};
    return {rigid(turn, at), rigid(turn, specified)};
}
inline Pose relative(const Pose& from, const Pose& to) {
    return {to.calibrated.inv() * from.calibrated, to.specified.inv() * from.specified};
}
inline Rows rotationOf(const D4& m) {
    Rows rows(3, std::vector<float>(3));
    for(int i = 0; i < 9; ++i) rows[static_cast<size_t>(i / 3)][static_cast<size_t>(i % 3)] = static_cast<float>(m(i / 3, i % 3));
    return rows;
}
inline std::vector<float> translationOf(const D4& m, double scale = 1) {
    return {static_cast<float>(m(0, 3) * scale), static_cast<float>(m(1, 3) * scale), static_cast<float>(m(2, 3) * scale)};
}
inline dai::Point3f pointOf(const D4& m, double scale = 1) {
    const auto t = translationOf(m, scale);
    return {t[0], t[1], t[2]};
}
inline dai::Extrinsics linkOf(const Pose& pose, S to, std::pair<Unit, double> unit = {Unit::CENTIMETER, 1}) {
    dai::Extrinsics e(rotationOf(pose.calibrated), pointOf(pose.calibrated, unit.second), to, unit.first);
    e.specTranslation = pointOf(pose.specified, unit.second);
    return e;
}
inline double poseError(const Rows& got, const D4& expected, double unitsPerCm = 1) {
    double e = 0;
    for(int i = 0; i < 16; ++i) {
        const bool translation = i % 4 == 3 && i < 12;
        const double value = got.at(static_cast<size_t>(i / 4)).at(static_cast<size_t>(i % 4));
        e = largest({e, translation ? std::abs(value / unitsPerCm - expected(i / 4, 3)) : 100 * std::abs(value - expected(i / 4, i % 4))});
    }
    return e;
}
