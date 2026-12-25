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

}  // namespace imgproc
}  // namespace dai
