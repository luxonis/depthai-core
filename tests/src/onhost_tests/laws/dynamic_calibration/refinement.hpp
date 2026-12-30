#pragma once
#include "../../../helpers/law_test.hpp"

inline dai::DistortionRefinement randomRefinement(Rand& r, int maxSize = 9) {
    dai::DistortionRefinement c;
    c.nx = r.integer(4, maxSize);
    c.ny = r.integer(4, maxSize - 1);
    c.ny += c.ny >= c.nx;  // Never equal: an exchange of nx and ny is an error
    c.gridBounds = {r.real(-0.7, -0.5), r.real(-0.5, -0.3), r.real(0.5, 0.7), r.real(0.3, 0.5)};
    for(int i = 0; i < 2 * c.nx * c.ny; ++i) c.coefficients.push_back(r.real(-0.03, 0.03));
    return c;
}

// The definition in the comment of DistortionRefinement: a sum over all control points, (i, j) is at bounds + (i - 1, j - 1) steps
inline cv::Point2d refine(const dai::DistortionRefinement& c, cv::Point2d u) {
    const auto cubic = [](double t) {
        t = std::abs(t);
        return t < 1 ? 2. / 3 - t * t + t * t * t / 2 : t < 2 ? std::pow(2 - t, 3) / 6 : 0;
    };
    const auto& b = c.gridBounds;
    const double gx = 1 + (std::clamp(u.x, b[0], b[2]) - b[0]) * (c.nx - 3) / (b[2] - b[0]);
    const double gy = 1 + (std::clamp(u.y, b[1], b[3]) - b[1]) * (c.ny - 3) / (b[3] - b[1]);
    for(int j = std::max(0, static_cast<int>(gy) - 2); j < std::min(c.ny, static_cast<int>(gy) + 4); ++j) {  // All others are zero
        for(int i = std::max(0, static_cast<int>(gx) - 2); i < std::min(c.nx, static_cast<int>(gx) + 4); ++i) {
            const double w = cubic(gx - i) * cubic(gy - j);
            u += w * cv::Point2d(c.coefficients[2 * (j * c.nx + i)], c.coefficients[2 * (j * c.nx + i) + 1]);
        }
    }
    return u;
}
