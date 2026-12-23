#pragma once

#include <array>
#include <vector>

#include "imgproc/Estimate.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class WarpKind : int { Plane = 0, Cylindrical = 1, Spherical = 2 };

using Mat3f = std::array<float, 9>;

RectI warpRoi(WarpKind kind, float scale, const Mat3f& K, const Mat3f& R, Size src);
void buildMaps(WarpKind kind, float scale, const Mat3f& K, const Mat3f& R, Size src, Image& xmap, Image& ymap);

enum class SeamMethod : int { None, Voronoi, DpColor, DpColorGrad, GraphCutColor, GraphCutColorGrad };

void findSeams(SeamMethod method, const std::vector<ConstImageView>& images, const std::vector<PointI>& corners, const std::vector<ImageView>& masks);

struct ComposeSettings {
    WarpKind warper = WarpKind::Spherical;
    SeamMethod seam = SeamMethod::GraphCutColor;
    int bands = 0;
    double workScale = 1, seamScale = 1, warpedImageScale = 1;
};

Image composePanorama(const std::vector<ConstImageView>& images, const std::vector<CameraParams>& cameras, const ComposeSettings& settings);
}  // namespace imgproc
}  // namespace dai
