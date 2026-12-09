#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "depthai/common/CameraModel.hpp"
#include "depthai/common/Point3f.hpp"

namespace dai {
namespace node {
namespace fusion {

struct View {
    const uint8_t* depth = nullptr;  // Raw uint16 depth
    unsigned width = 0, height = 0;
    float fx = 0.f, fy = 0.f, cx = 0.f, cy = 0.f;
    CameraModel model = CameraModel::Perspective;
    std::vector<float> distortion;
    float minX = 0.f, maxX = 0.f, minY = 0.f, maxY = 0.f;  // Undistorted x/z, y/z range of the image; distortion folds back outside it
    std::array<std::array<float, 4>, 4> toCamera{};        // Target -> camera
    Point3f center;                                        // Camera center in the target frame
    float relativeNoise = 0.01f;
};

template <typename PointT>
std::vector<std::vector<PointT>> fuse(const std::vector<View>& views, const std::vector<const std::vector<PointT>*>& dense);

}  // namespace fusion
}  // namespace node
}  // namespace dai
