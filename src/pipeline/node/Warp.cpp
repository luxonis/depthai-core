#include "depthai/pipeline/node/Warp.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>

namespace dai {
namespace node {

Warp::~Warp() = default;

void Warp::setOutputSize(const std::tuple<int, int>& size) {
    properties.outputWidth = std::get<0>(size);
    properties.outputHeight = std::get<1>(size);
}

void Warp::setOutputSize(int width, int height) {
    setOutputSize({width, height});
}

void Warp::setNumFramesPool(int numFramesPool) {
    properties.numFramesPool = numFramesPool;
}

void Warp::setMaxOutputFrameSize(int maxFrameSize) {
    properties.outputFrameSize = maxFrameSize;
}

void Warp::setWarpMesh(const float* meshData, int numMeshPoints, int width, int height) {
    if(width < 2 || height < 2) {
        throw std::invalid_argument("A warp mesh needs at least 2 points in each row and in each column, got " + std::to_string(width) + "x"
                                    + std::to_string(height));
    }
    if(numMeshPoints < static_cast<int64_t>(width) * height) {
        throw std::invalid_argument("Not enough points provided for specified width and height");
    }

    // TODO(themarpe) - optimize
    Asset asset("mesh");
    asset.alignment = 64;

    constexpr auto ALIGNMENT = 16;
    size_t meshStride = ((size_t)((sizeof(float) * 2 * width)) + (ALIGNMENT - 1)) & ~(ALIGNMENT - 1);
    size_t meshSize = meshStride * height;

    asset.setData(std::vector<uint8_t>(meshSize));

    for(int i = 0; i < height; i++) {
        for(int j = 0; j < width; j++) {
            size_t inputMeshIndex = (i * width + j) * 2;

            size_t outputMeshOffset = (meshStride * i) + (j * sizeof(float) * 2);
            auto& point = reinterpret_cast<std::pair<float, float>&>(asset.getData().data()[outputMeshOffset]);

            point.first = meshData[inputMeshIndex + 1];  // Reversed mesh coordinates: HW specified
            point.second = meshData[inputMeshIndex + 0];
        }
    }

    properties.meshUri = assetManager.set(asset)->getRelativeUri();
    properties.meshWidth = width;
    properties.meshHeight = height;
}

void Warp::setWarpMesh(const std::vector<Point2f>& meshData, int width, int height) {
    std::vector<float> meshDataFloat(meshData.size() * 2);
    for(size_t i = 0; i < meshData.size(); i++) {
        meshDataFloat[i * 2 + 0] = meshData[i].x;
        meshDataFloat[i * 2 + 1] = meshData[i].y;
    }
    setWarpMesh(reinterpret_cast<const float*>(meshDataFloat.data()), static_cast<int>(meshData.size()), width, height);
}

void Warp::setWarpMesh(const std::vector<std::pair<float, float>>& meshData, int width, int height) {
    setWarpMesh(reinterpret_cast<const float*>(meshData.data()), static_cast<int>(meshData.size()), width, height);
}

void Warp::setHwIds(const std::vector<int>& ids) {
    properties.warpHwIds = ids;
}

std::vector<int> Warp::getHwIds() const {
    return properties.warpHwIds;
}

void Warp::setInterpolation(dai::Interpolation interpolation) {
    properties.interpolation = interpolation;
}

dai::Interpolation Warp::getInterpolation() const {
    return properties.interpolation;
}

}  // namespace node
}  // namespace dai
