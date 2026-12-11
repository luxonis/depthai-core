#pragma once

#include <stdint.h>

#include <depthai/properties/WarpProperties.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "vendor/dai_device_accel.h"

namespace dai {
class AcceleratorMemory;
}  // namespace dai

class WarpDispatcher {
   public:
    WarpDispatcher();
    ~WarpDispatcher();
    WarpDispatcher(const WarpDispatcher&) = delete;
    WarpDispatcher& operator=(const WarpDispatcher&) = delete;

    void Run(const std::shared_ptr<const dai::ImgFrame>& inputFrame, std::shared_ptr<dai::ImgFrame> outputFrame, size_t inputIndex = 0);
    void RunAsync(const std::shared_ptr<const dai::ImgFrame>& inputFrame, std::shared_ptr<dai::ImgFrame> outputFrame, size_t inputIndex = 0);
    int Wait();

    uint32_t Open();
    uint32_t Init(dai::WarpProperties config, uint32_t inWidth, uint32_t inHeight, dai::ImgFrame::Type inClrFmt, dai::ImgFrame::Type outClrFmt);
    uint32_t Close();

    uint32_t getMinOutImgSize() const;  // Minimum output frame buffer size in bytes; valid after Init
    uint32_t getMinInImgSize() const;   // Minimum size of a copied input frame buffer in bytes; valid after Init

    void SetWarpMesh(std::vector<double>& rawGridX, std::vector<double>& rawGridY, size_t inputIndex = 0);
    void SetWarpMesh(cv::Mat mesh_x, cv::Mat mesh_y, size_t inputIndex = 0);
    /**
     * Set the mesh from dense remap maps (CV_32FC1): the source x and y of each output pixel center.
     * The mesh has a point every `step` pixels, from 0 to width and from 0 to height inclusive.
     * @param phase Distance in pixels from the pixel center to the place that a mesh point stands for.
     *              0.5: the mesh points are pixel corners, so the maps are read half a pixel before each point and the
     *              source coordinate moves by half a pixel too. 0: the mesh points are pixel centers.
     * The maps are interpolated linearly, and extrapolated past their first and last samples.
     */
    void SetWarpMeshFromMaps(const cv::Mat& mapX, const cv::Mat& mapY, uint32_t width, uint32_t height, uint32_t step, float phase, size_t inputIndex = 0);
    static void ParseMeshResourceData(std::vector<uint8_t>& data, int width, int height, std::vector<double>& rawGridX, std::vector<double>& rawGridY);

   private:
    std::shared_ptr<dai::AcceleratorMemory> runningInput, runningOutput;  // Buffers of the last RunAsync; they stay valid until Wait

    std::unique_ptr<dai_device_warp, void (*)(dai_device_warp*)> handle;  // Declared last: destroyed (and closed) before the buffers
};
