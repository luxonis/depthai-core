#pragma once

#include <array>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
struct ConstFramePlanes {
    int count = 0;
    std::array<ConstImageView, 3> view{};
    std::array<Image, 3> copy{};
};

struct FramePlanes {
    int count = 0;
    std::array<ImageView, 3> view{};
};

int planeCount(ImgFrame::Type type);

ConstImageView planeView(const ImgFrame& frame, int plane);
ConstImageView alignedPlaneView(const ImgFrame& frame, int plane, Image& copy);
ImageView planeView(ImgFrame& frame, int plane);
ConstFramePlanes planes(const ImgFrame& frame);
FramePlanes planes(ImgFrame& frame);

void prepareOutput(ImgFrame& frame, ImgFrame::Type type, int width, int height);
}  // namespace imgproc
}  // namespace dai
