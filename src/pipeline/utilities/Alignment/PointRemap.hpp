#pragma once

#include <cstddef>

#include "depthai/common/ImgTransformations.hpp"
#include "imgproc/Points.hpp"

namespace dai {
namespace impl {

class PointRemap {
   public:
    PointRemap(const ImgTransformation& from, const ImgTransformation& to);
    void map(const float* xy, float* out, std::size_t count, bool normalized) const;

   private:
    const ImgTransformation& from;
    const ImgTransformation& to;
    bool kernel = false;
    imgproc::PointRemapParams params;
    imgproc::PointRemapModels models;
};

}  // namespace impl
}  // namespace dai
