#pragma once

#include <depthai/common/Point2f.hpp>
#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/properties/WarpProperties.hpp>

namespace dai {
namespace node {

/**
 * @brief Warp node. Capability to crop, resize, warp, ... incoming image frames
 */
class Warp : public DeviceNodeCRTP<DeviceNode, Warp, WarpProperties> {
   public:
    constexpr static const char* NAME = "Warp";
    using DeviceNodeCRTP::DeviceNodeCRTP;
    ~Warp() override;

   private:
    void setWarpMesh(const float* meshData, int numMeshPoints, int width, int height);

   public:
    /**
     * Input image to be modified
     * Default queue is blocking with size 8
     */
    Input inputImage{*this, {"inputImage", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::ImgFrame, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Outputs ImgFrame message that carries warped image.
     * On RVC4 the input must be GRAY8, RAW8, NV12 or YUV420p; for NV12 and YUV420p the output is the warped Y plane as GRAY8.
     * On RVC4 the node needs a mesh (setWarpMesh); without one it stops with an error.
     */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, true}}}}};

    /**
     * Sets output frame size in pixels. A width or height of 0 gives the size of the input frame.
     *
     * @param size width and height in pixels
     */
    void setOutputSize(const std::tuple<int, int>& size);
    void setOutputSize(int width, int height);

    /**
     * Set a custom warp mesh
     * @param meshData 2D plane of mesh points, starting from top left to bottom right
     * @param width Width of mesh, at least 2
     * @param height Height of mesh, at least 2
     * @throws std::invalid_argument if width or height is less than 2, or if meshData has fewer than width * height points
     */
    void setWarpMesh(const std::vector<Point2f>& meshData, int width, int height);
    void setWarpMesh(const std::vector<std::pair<float, float>>& meshData, int width, int height);

    /**
     * Specify number of frames in pool.
     * @param numFramesPool How many frames should the pool have
     */
    void setNumFramesPool(int numFramesPool);

    /**
     * Specify maximum size of output image.
     * @param maxFrameSize Maximum frame size in bytes
     */
    void setMaxOutputFrameSize(int maxFrameSize);

    /**
     * Specify which hardware warp engines to use
     * @param ids Which warp engines to use (0, 1, 2)
     */
    void setHwIds(const std::vector<int>& ids);
    /// Retrieve which hardware warp engines to use
    std::vector<int> getHwIds() const;

    /**
     * Specify which interpolation method to use. Default: AUTO.
     * RVC4 supports AUTO (bilinear), BILINEAR and BICUBIC; NEAREST_NEIGHBOR fails at pipeline start.
     * @param interpolation type of interpolation
     */
    void setInterpolation(dai::Interpolation interpolation);
    /// Retrieve which interpolation method to use
    dai::Interpolation getInterpolation() const;
};

}  // namespace node
}  // namespace dai
