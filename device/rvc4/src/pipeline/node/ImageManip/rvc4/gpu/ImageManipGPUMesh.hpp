#pragma once

#include <CL/cl.h>
#include <spdlog/async_logger.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "ImageManipGPU.hpp"
#include "depthai/common/Point2f.hpp"
#include "depthai/utility/OffsetMemory.hpp"

namespace dai::gate {

struct MeshConfig {
    std::shared_ptr<const std::vector<float>> meshX;
    std::shared_ptr<const std::vector<float>> meshY;
    std::size_t meshWidth = 0;
    std::size_t meshHeight = 0;
    std::size_t srcWidth = 0;
    std::size_t srcHeight = 0;
    std::size_t srcStrideBytes = 0;
    std::size_t dstWidth = 0;
    std::size_t dstHeight = 0;
    std::size_t dstStrideBytes = 0;
    std::uint32_t channels = 1;
    std::uint32_t bytesPerChannel = 1;
    std::array<std::uint16_t, 4> borderValue = {0, 0, 0, 0};
    bool opencvLinear = false;

    bool operator==(const MeshConfig& other) const {
        if(meshWidth != other.meshWidth || meshHeight != other.meshHeight || srcWidth != other.srcWidth || srcHeight != other.srcHeight
           || srcStrideBytes != other.srcStrideBytes || dstWidth != other.dstWidth || dstHeight != other.dstHeight || dstStrideBytes != other.dstStrideBytes
           || channels != other.channels || bytesPerChannel != other.bytesPerChannel || borderValue != other.borderValue || opencvLinear != other.opencvLinear
           || meshX.get() != other.meshX.get() || meshY.get() != other.meshY.get()) {
            return false;
        }
        return true;
    }
};

struct DenseMapConfig {
    std::size_t srcWidth = 0;
    std::size_t srcHeight = 0;
    std::size_t srcStrideBytes = 0;
    std::size_t dstWidth = 0;
    std::size_t dstHeight = 0;
    std::size_t dstStrideBytes = 0;
    std::uint32_t channels = 1;
};

class WarpGPUMesh : public utility::WarpGPU<MeshConfig> {
   public:
    WarpGPUMesh() = default;
    WarpGPUMesh(WarpGPUMesh&&) = delete;
    WarpGPUMesh& operator=(WarpGPUMesh&&) = delete;
    WarpGPUMesh(const WarpGPUMesh&) = delete;
    WarpGPUMesh& operator=(const WarpGPUMesh&) = delete;
    ~WarpGPUMesh() override;

    static std::vector<Point2f> getMeshFromMatrix(
        const std::array<std::array<float, 3>, 3>& matrix, std::size_t meshWidth, std::size_t meshHeight, std::size_t dstWidth, std::size_t dstHeight);

    bool init(int numPlanes) override;
    bool buildPlane(int plane, const MeshConfig& config) override;
    bool setDenseMap(int plane, const DenseMapConfig& config, const float* mapX, const float* mapY, std::size_t mapStride, std::uint64_t mapVersion);
    void enqueueWarpPlane(int plane, const std::shared_ptr<OffsetMemory>& src, const std::shared_ptr<OffsetMemory>& dst) override;
    void releasePendingPlanes() override;

   private:
    using CachedBuffer = utility::CachedBuffer;

    struct PlaneBuffers {
        cl_mem meshXBuffer = nullptr;
        cl_mem meshYBuffer = nullptr;
        cl_mem meshOffsetBuffer = nullptr;  // Dense map as 16-bit sub-pixel offsets; replaces meshXBuffer and meshYBuffer
        cl_mem borderValueBuffer = nullptr;
        std::uint64_t denseMapVersion = 0;  // Version from setDenseMap; 0 for meshes from buildPlane
        size_t srcOffset = 0;
        size_t dstOffset = 0;
        std::unique_ptr<CachedBuffer> srcBuffer = nullptr;
        std::unique_ptr<CachedBuffer> dstBuffer = nullptr;
    };

    using PlaneData = utility::PlaneData<MeshConfig, PlaneBuffers>;

    void releaseOpenClObjects(bool buffersOnly) override;
    void uploadBorderValue(PlaneData& data, const MeshConfig& config);

    cl_kernel denseKernel = nullptr;
    cl_kernel denseFixedKernel = nullptr;
    std::vector<PlaneData> planeData;
};

}  // namespace dai::gate
