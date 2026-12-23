#pragma once

#include <CL/cl.h>

#include <vector>

#include "imgproc/ImageView.hpp"

namespace dai::gate {

class ImageAlignGPU {
   public:
    static constexpr int kMaxWidth = 65535;  // The scatter kernel packs the column into the high 16 bits of its rank.

    ImageAlignGPU();
    ~ImageAlignGPU();
    ImageAlignGPU(const ImageAlignGPU&) = delete;
    ImageAlignGPU& operator=(const ImageAlignGPU&) = delete;
    void configure(const imgproc::ConstImageView& x1,
                   const imgproc::ConstImageView& y1,
                   const imgproc::ConstImageView& x2,
                   const imgproc::ConstImageView& y2,
                   int inputWidth,
                   int inputHeight,
                   const std::vector<float>& rays,
                   const std::vector<float>& scales);
    void run(const imgproc::ConstImageView& input, const imgproc::ImageView& output, float shift, float offset);

   private:
    void release();
    cl_context context = nullptr;
    cl_command_queue queue = nullptr;
    cl_program program = nullptr;
    cl_kernel scatter = nullptr, gather = nullptr;
    cl_mem depthLut = nullptr;
    float cachedShift = 0;
    cl_mem source = nullptr, destination = nullptr, firstMap = nullptr, secondMap = nullptr;
    cl_mem rayZ = nullptr, depthScales = nullptr, winners = nullptr;
    int width = 0, count = 0, outputCount = 0, sourceCount = 0;
};
}  // namespace dai::gate
