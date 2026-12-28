#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class PointModel : std::int32_t { Pinhole = 0, Perspective = 1, Fisheye = 2, Equirectangular = 3, Cylindrical = 4 };

struct PointRemapParams {
    using Matrix = std::array<float, 9>;
    using Coefficients = std::array<float, 12>;
    Matrix fromInverse{}, fromIntrinsicsInverse{};
    Coefficients fromCoefficients{};
    Matrix fromTilt{}, fromInverseTilt{}, rotation{}, toIntrinsics{};
    Coefficients toCoefficients{};
    Matrix toTilt{}, to{};
    std::array<float, 2> fromSize{}, toSize{};
};
static_assert(sizeof(PointRemapParams) == 100 * sizeof(float), "dai_points_remap reads 100 floats");

struct PointRemapModels {
    PointModel from = PointModel::Pinhole, to = PointModel::Pinhole;
    bool same = false, fromTilted = false, toTilted = false;
};

std::uint64_t remapPoints(const ConstImageView& src, const ImageView& dst, const PointRemapParams& params, const PointRemapModels& models, bool normalized);

std::size_t pointCloud(const ConstImageView& depthBytes,
                       const ConstImageView& rays,
                       const ConstImageView* color,
                       const float* transform,
                       float scale,
                       std::uint32_t minDepth,
                       std::uint32_t maxDepth,
                       bool organized,
                       bool raysRepeat,  // Every row has the x of the first row, and one y: no lens distortion
                       float* points);

std::array<float, 6> pointBounds(const std::uint8_t* points, std::size_t bytes, std::size_t pointBytes);

}  // namespace imgproc
}  // namespace dai
