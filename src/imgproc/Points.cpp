#include "imgproc/Points.hpp"

#include <dai_imgproc.h>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

std::uint64_t remapPoints(const ConstImageView& src, const ImageView& dst, const PointRemapParams& params, const PointRemapModels& models, bool normalized) {
    const std::int32_t flags = (models.same ? 1 : 0) | (normalized ? 2 : 0) | (models.toTilted ? 4 : 0) | (models.fromTilted ? 8 : 0);
    std::uint64_t firstBad = 0;
    check(dai_points_remap(src.abi(),
                           dst.abi(),
                           reinterpret_cast<const float*>(&params),
                           static_cast<std::int32_t>(models.from),
                           static_cast<std::int32_t>(models.to),
                           flags,
                           &firstBad),
          "remapPoints");
    return firstBad;
}

std::size_t pointCloud(const ConstImageView& depthBytes,
                       const ConstImageView& rays,
                       const ConstImageView* color,
                       const float* transform,
                       float scale,
                       std::uint32_t minDepth,
                       std::uint32_t maxDepth,
                       bool organized,
                       bool raysRepeat,
                       float* points) {
    std::uint64_t count = 0;
    check(dai_points_cloud(depthBytes.abi(),
                           rays.abi(),
                           color ? color->abi() : nullptr,
                           transform,
                           scale,
                           minDepth,
                           maxDepth,
                           organized ? 1 : 0,
                           raysRepeat ? 1 : 0,
                           points,
                           &count),
          "pointCloud");
    return static_cast<std::size_t>(count);
}

std::array<float, 6> pointBounds(const std::uint8_t* points, std::size_t bytes, std::size_t pointBytes) {
    std::array<float, 6> bounds{};
    check(dai_points_bounds(points, bytes, static_cast<std::int32_t>(pointBytes), bounds.data()), "pointBounds");
    return bounds;
}

}  // namespace imgproc
}  // namespace dai
