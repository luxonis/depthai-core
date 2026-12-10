#include "PointCloudFusion.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <future>

#include "depthai/common/Point3f.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "pipeline/utilities/Alignment/AlignmentUtilities.hpp"

namespace dai {
namespace node {
namespace fusion {

namespace {

constexpr float AGREE_SIGMAS = 3.f;
constexpr float EDGE_SIGMAS = 3.f;
constexpr float EDGE_MIN_RELATIVE = 0.02f;
constexpr float SECOND_DIFFERENCE_NOISE = 2.449f;  // sqrt(6): sigma of a second difference of independent samples
constexpr float MIN_COS_INCIDENCE = 0.25f;         // Caps sigma growth at ~75 deg incidence
constexpr unsigned EDGE_RADIUS = 2;

template <typename PointT>
Point3f position(const PointT& p) {
    return {p.x, p.y, p.z};
}

std::array<float, 3> axis(const View& view, int r) {
    return {view.toCamera[r][0], view.toCamera[r][1], view.toCamera[r][2]};
}

std::array<float, 3> difference(const Point3f& a, const Point3f& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

struct Prepared {
    std::vector<uint8_t> measured;
    std::vector<uint8_t> valid;  // Measured and away from depth discontinuities
    std::vector<float> z;
    std::vector<float> sigma;
};

template <typename PointT>
Prepared prepare(const View& view, const std::vector<PointT>& dense) {
    const unsigned w = view.width;
    const unsigned h = view.height;
    const size_t n = static_cast<size_t>(w) * h;
    const auto opticalAxis = axis(view, 2);
    Prepared prep;
    prep.measured.assign(n, 0);
    prep.z.assign(n, 0.f);
    prep.sigma.assign(n, 0.f);
    for(size_t k = 0; k < n; ++k) {
        uint16_t depth = 0;
        std::memcpy(&depth, view.depth + k * sizeof(depth), sizeof(depth));
        if(depth == 0) continue;
        prep.measured[k] = 1;
        prep.z[k] = matrix::dot(opticalAxis, difference(position(dense[k]), view.center));
    }
    for(unsigned row = 0; row < h; ++row) {
        for(unsigned col = 0; col < w; ++col) {
            const size_t k = static_cast<size_t>(row) * w + col;
            if(!prep.measured[k]) continue;
            float cosIncidence = 1.f;
            if(col > 0 && col + 1 < w && row > 0 && row + 1 < h && prep.measured[k - 1] && prep.measured[k + 1] && prep.measured[k - w]
               && prep.measured[k + w]) {
                const auto normal =
                    matrix::cross(difference(position(dense[k + 1]), position(dense[k - 1])), difference(position(dense[k + w]), position(dense[k - w])));
                const auto ray = difference(position(dense[k]), view.center);
                const float denom = std::sqrt(matrix::dot(normal, normal) * matrix::dot(ray, ray));
                if(denom > 0.f) cosIncidence = std::abs(matrix::dot(normal, ray)) / denom;
            }
            prep.sigma[k] = view.relativeNoise * prep.z[k] / std::max(cosIncidence, MIN_COS_INCIDENCE);
        }
    }
    const auto isDepthDiscontinuity = [&](size_t a, size_t k, size_t b) {
        if(!prep.measured[a] || !prep.measured[b]) return false;
        const float z = prep.z[k];
        const float curvature = std::abs(1.f / prep.z[a] + 1.f / prep.z[b] - 2.f / z) * z * z;  // 1/z is affine on any plane, so 0 there
        return curvature > std::max(EDGE_SIGMAS * SECOND_DIFFERENCE_NOISE * view.relativeNoise * z, EDGE_MIN_RELATIVE * z);
    };
    prep.valid = prep.measured;
    for(unsigned row = 1; row + 1 < h; ++row) {
        for(unsigned col = 1; col + 1 < w; ++col) {
            const size_t k = static_cast<size_t>(row) * w + col;
            if(!prep.measured[k] || !(isDepthDiscontinuity(k - 1, k, k + 1) || isDepthDiscontinuity(k - w, k, k + w))) continue;
            for(unsigned r = row > EDGE_RADIUS ? row - EDGE_RADIUS : 0; r <= std::min(row + EDGE_RADIUS, h - 1); ++r)
                for(unsigned c = col > EDGE_RADIUS ? col - EDGE_RADIUS : 0; c <= std::min(col + EDGE_RADIUS, w - 1); ++c)
                    prep.valid[static_cast<size_t>(r) * w + c] = 0;
        }
    }
    return prep;
}

template <typename PointT>
void fuseView(size_t i,
              const std::vector<View>& views,
              const std::vector<const std::vector<PointT>*>& dense,
              const std::vector<Prepared>& prepared,
              std::vector<PointT>& out) {
    const auto& own = prepared[i];
    const auto& points = *dense[i];
    for(size_t k = 0; k < points.size(); ++k) {
        if(!own.valid[k]) continue;
        const Point3f p = position(points[k]);
        float weight = 1.f / (own.sigma[k] * own.sigma[k]);
        std::array<float, 3> sum = {weight * p.x, weight * p.y, weight * p.z};
        bool keep = true;
        for(size_t j = 0; j < views.size() && keep; ++j) {
            if(j == i) continue;
            const auto& other = prepared[j];
            const auto& view = views[j];
            const auto rel = difference(p, view.center);
            const float z = matrix::dot(axis(view, 2), rel);
            if(z <= 0.f) continue;
            const float x = matrix::dot(axis(view, 0), rel) / z;
            const float y = matrix::dot(axis(view, 1), rel) / z;
            if(x < view.minX || x > view.maxX || y < view.minY || y > view.maxY) continue;
            const auto ray = distortPoint({x, y, 1.f}, view.model, view.distortion);
            const auto u = static_cast<int>(std::lround(view.fx * ray[0] / ray[2] + view.cx));
            const auto v = static_cast<int>(std::lround(view.fy * ray[1] / ray[2] + view.cy));
            if(u < 0 || v < 0 || u >= static_cast<int>(view.width) || v >= static_cast<int>(view.height)) continue;
            const size_t q = static_cast<size_t>(v) * view.width + static_cast<size_t>(u);
            if(!other.measured[q]) continue;
            const float gate = AGREE_SIGMAS * std::sqrt(own.sigma[k] * own.sigma[k] + other.sigma[q] * other.sigma[q]);
            const float difference = other.z[q] - z;
            if(difference > gate) {
                keep = !other.valid[q];  // The other view sees through this point, unless its pixel may be a mixed one
            } else if(difference >= -gate) {
                const float w = 1.f / (other.sigma[q] * other.sigma[q]);
                const auto& o = (*dense[j])[q];
                sum[0] += w * o.x;
                sum[1] += w * o.y;
                sum[2] += w * o.z;
                weight += w;
            }
        }
        if(!keep) continue;
        PointT fused = points[k];
        fused.x = sum[0] / weight;
        fused.y = sum[1] / weight;
        fused.z = sum[2] / weight;
        out.push_back(fused);
    }
}

}  // namespace

template <typename PointT>
std::vector<std::vector<PointT>> fuse(const std::vector<View>& views, const std::vector<const std::vector<PointT>*>& dense) {
    const size_t count = views.size();
    std::vector<Prepared> prepared(count);
    {
        std::vector<std::future<Prepared>> jobs;
        for(size_t i = 0; i < count; ++i) jobs.push_back(std::async(std::launch::async, prepare<PointT>, std::cref(views[i]), std::cref(*dense[i])));
        for(size_t i = 0; i < count; ++i) prepared[i] = jobs[i].get();
    }
    std::vector<std::vector<PointT>> fused(count);
    {
        std::vector<std::future<void>> jobs;
        for(size_t i = 0; i < count; ++i)
            jobs.push_back(std::async(std::launch::async, fuseView<PointT>, i, std::cref(views), std::cref(dense), std::cref(prepared), std::ref(fused[i])));
        for(auto& job : jobs) job.get();
    }
    return fused;
}

template std::vector<std::vector<Point3f>> fuse(const std::vector<View>&, const std::vector<const std::vector<Point3f>*>&);
template std::vector<std::vector<Point3fRGBA>> fuse(const std::vector<View>&, const std::vector<const std::vector<Point3fRGBA>*>&);

}  // namespace fusion
}  // namespace node
}  // namespace dai
