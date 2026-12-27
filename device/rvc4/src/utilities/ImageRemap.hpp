#pragma once

#include <stdexcept>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/ImageView.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"

namespace dai {
namespace gate {

inline bool isYuv420(ImgFrame::Type type) {
    return type == ImgFrame::Type::NV12 || type == ImgFrame::Type::YUV420p;
}

inline void remapFrame(ImgFrame& input, ImgFrame& output, detail::FrameMap& map) {
    if(isYuv420(input.getType())) {
        detail::remapPlanes(input.getType(), imgproc::planes(static_cast<const ImgFrame&>(input)), imgproc::planes(output), map);
    } else {
        map.remapPlane(imgproc::planeView(static_cast<const ImgFrame&>(input), 0), imgproc::planeView(output, 0), {});
    }
}

inline imgproc::GatherMap rectificationGatherMap(const imgproc::UndistortParams& params, imgproc::Size mapSize, imgproc::Size source) {
    imgproc::Image mapX(mapSize.width, mapSize.height, imgproc::Elem::F32, 1), mapY(mapSize.width, mapSize.height, imgproc::Elem::F32, 1);
    imgproc::UndistortMaps maps;
    maps.x = mapX.view();
    maps.y = mapY.view();
    imgproc::initUndistortRectifyMap(params, maps);
    return imgproc::GatherMap::fromFloat(mapX.view(), mapY.view(), source, source.width);
}

}  // namespace gate
}  // namespace dai
