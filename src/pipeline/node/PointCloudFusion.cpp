#include "PointCloudFusion.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <future>

#include "depthai/common/Point3f.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "pipeline/utilities/Alignment/AlignmentUtilities.hpp"

namespace dai {
namespace node {
namespace fusion {

namespace {

constexpr float AGREE_SIGMAS = 3.f;                // Same surface when two depths differ by less than this many combined sigmas
constexpr float EDGE_SIGMAS = 3.f;                 // Curvature (in its own sigmas) that marks a depth discontinuity
constexpr float EDGE_MIN_RELATIVE = 0.02f;         // ... and at least this fraction of the depth
constexpr float SECOND_DIFFERENCE_NOISE = 2.449f;  // sqrt(6): sigma of a second difference of independent samples
constexpr float MIN_COS_INCIDENCE = 0.25f;         // Sigma stops growing beyond ~75 deg incidence
constexpr unsigned EDGE_RADIUS = 2;                // Pixels this close to a discontinuity are dropped

struct Vec3 {
    float x, y, z;
};
inline Vec3 sub(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float norm(const Vec3& a) {
    return std::sqrt(dot(a, a));
}
template <typename PointT>
inline Vec3 xyz(const PointT& p) {
    return {p.x, p.y, p.z};
}

/// Per-pixel data of one view, read by every view during association.
struct Prepared {
    std::vector<uint8_t> measured;  // Has depth: may agree with another view's point
    std::vector<uint8_t> valid;     // Measured and off discontinuities: output, may veto
    std::vector<float> z;
    std::vector<float> sigma;
    Vec3 center{};
    Vec3 axis[3]{};  // Rows of R^T: the camera axes in the target frame
};

template <typename PointT>
Prepared prepare(const View& view, const std::vector<PointT>& dense) {
    const unsigned w = view.width, h = view.height;
    const size_t n = static_cast<size_t>(w) * h;
    Prepared prep;
    prep.center = {view.toTarget[0][3], view.toTarget[1][3], view.toTarget[2][3]};
    for(int r = 0; r < 3; ++r) prep.axis[r] = {view.toTarget[0][r], view.toTarget[1][r], view.toTarget[2][r]};
    prep.measured.assign(n, 0);
    prep.z.assign(n, 0.f);
    prep.sigma.assign(n, 0.f);
    for(size_t k = 0; k < n; ++k) {
        uint16_t depth = 0;
        std::memcpy(&depth, view.depth + k * sizeof(depth), sizeof(depth));
        if(depth == 0) continue;
        prep.measured[k] = 1;
        prep.z[k] = dot(prep.axis[2], sub(xyz(dense[k]), prep.center));
    }
    for(unsigned row = 0; row < h; ++row) {
        for(unsigned col = 0; col < w; ++col) {
            const size_t k = static_cast<size_t>(row) * w + col;
            if(!prep.measured[k]) continue;
            float cosIncidence = 1.f;
            if(col > 0 && col + 1 < w && row > 0 && row + 1 < h && prep.measured[k - 1] && prep.measured[k + 1] && prep.measured[k - w]
               && prep.measured[k + w]) {
                const Vec3 normal = cross(sub(xyz(dense[k + 1]), xyz(dense[k - 1])), sub(xyz(dense[k + w]), xyz(dense[k - w])));
                const Vec3 ray = sub(xyz(dense[k]), prep.center);
                const float denom = norm(normal) * norm(ray);
                if(denom > 0.f) cosIncidence = std::abs(dot(normal, ray)) / denom;
            }
            prep.sigma[k] = view.relativeNoise * prep.z[k] / std::max(cosIncidence, MIN_COS_INCIDENCE);
        }
    }
    // Flying pixels: on a plane 1/z is affine in the pixel coordinates, so its second difference along a row or
    // column is zero at any slope; a depth jump or a mixed pixel makes it large. Pixels near a jump are dropped.
    const auto jump = [&](size_t a, size_t k, size_t b) {
        if(!prep.measured[a] || !prep.measured[b]) return false;
        const float z = prep.z[k];
        const float curvature = std::abs(1.f / prep.z[a] + 1.f / prep.z[b] - 2.f / z) * z * z;
        return curvature > std::max(EDGE_SIGMAS * SECOND_DIFFERENCE_NOISE * view.relativeNoise * z, EDGE_MIN_RELATIVE * z);
    };
    prep.valid = prep.measured;
    for(unsigned row = 1; row + 1 < h; ++row) {
        for(unsigned col = 1; col + 1 < w; ++col) {
            const size_t k = static_cast<size_t>(row) * w + col;
            if(!prep.measured[k] || !(jump(k - 1, k, k + 1) || jump(k - w, k, k + w))) continue;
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
        const Vec3 p = xyz(points[k]);
        float weight = 1.f / (own.sigma[k] * own.sigma[k]);
        Vec3 sum{p.x * weight, p.y * weight, p.z * weight};
        bool keep = true;
        for(size_t j = 0; j < views.size() && keep; ++j) {
            if(j == i) continue;
            const auto& other = prepared[j];
            const auto& view = views[j];
            const Vec3 rel = sub(p, other.center);
            const float z = dot(other.axis[2], rel);
            if(z <= 0.f) continue;
            const float x = dot(other.axis[0], rel) / z, y = dot(other.axis[1], rel) / z;
            if(x < view.minX || x > view.maxX || y < view.minY || y > view.maxY) continue;
            const auto ray = distortPoint({x, y, 1.f}, view.model, view.distortion);
            const long u = std::lround(view.fx * ray[0] / ray[2] + view.cx);
            const long v = std::lround(view.fy * ray[1] / ray[2] + view.cy);
            if(u < 0 || v < 0 || u >= static_cast<long>(view.width) || v >= static_cast<long>(view.height)) continue;
            const size_t q = static_cast<size_t>(v) * view.width + static_cast<size_t>(u);
            if(!other.measured[q]) continue;
            const float gate = AGREE_SIGMAS * std::sqrt(own.sigma[k] * own.sigma[k] + other.sigma[q] * other.sigma[q]);
            const float difference = other.z[q] - z;
            if(difference > gate) {
                keep = !other.valid[q];  // The other view sees through this point, unless its pixel may be a mixed one
            } else if(difference >= -gate) {
                const float w = 1.f / (other.sigma[q] * other.sigma[q]);
                const Vec3 o = xyz((*dense[j])[q]);
                sum = {sum.x + o.x * w, sum.y + o.y * w, sum.z + o.z * w};
                weight += w;
            }
        }
        if(!keep) continue;
        PointT fused = points[k];
        fused.x = sum.x / weight;
        fused.y = sum.y / weight;
        fused.z = sum.z / weight;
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
