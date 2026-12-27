#pragma once

#include <array>
#include <cstddef>

#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"

namespace dai {
namespace imgproc {
using Affine = std::array<double, 6>;

void warpAffine(const GatherPlane* planes, std::size_t count, const Affine& m);
FixedMap warpAffineMap(Size dst, const Affine& m);
FixedMap warpPerspectiveMap(Size dst, const Mat3& m);
}  // namespace imgproc
}  // namespace dai
