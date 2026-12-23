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

inline imgproc::ImageView planeImageView(ImgFrame& frame, size_t offset, int rows, int cols, imgproc::Elem elem, int channels, size_t stride) {
    auto data = frame.getData();
    const size_t rowBytes = static_cast<size_t>(cols) * static_cast<size_t>(channels) * imgproc::elemSize(elem);
    if(rows <= 0 || cols <= 0 || stride < rowBytes || offset > data.size() || rowBytes > data.size() - offset
       || static_cast<size_t>(rows - 1) > (data.size() - offset - rowBytes) / stride) {
        throw std::runtime_error("Align image plane exceeds its buffer or has an invalid stride");
    }
    return imgproc::ImageView::wrap(data.data() + offset, data.size() - offset, cols, rows, static_cast<std::int64_t>(stride), elem, channels);
}

inline imgproc::FramePlanes yuvPlanes(ImgFrame& frame) {
    const size_t stride = frame.getStride();
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const bool interleaved = frame.getType() == ImgFrame::Type::NV12;
    if(!interleaved && stride % 2) throw std::runtime_error("Align requires an even YUV420p stride");
    const size_t second = frame.fb.p2Offset ? frame.fb.p2Offset : frame.fb.p1Offset + stride * frame.getHeight();
    const size_t third = frame.fb.p3Offset ? frame.fb.p3Offset : second + stride / 2 * (frame.getHeight() / 2);
    imgproc::FramePlanes planes;
    planes.count = interleaved ? 2 : 3;
    planes.view[0] = planeImageView(frame, frame.fb.p1Offset, height, width, imgproc::Elem::U8, 1, stride);
    planes.view[1] = planeImageView(frame, second, height / 2, width / 2, imgproc::Elem::U8, interleaved ? 2 : 1, interleaved ? stride : stride / 2);
    if(!interleaved) planes.view[2] = planeImageView(frame, third, height / 2, width / 2, imgproc::Elem::U8, 1, stride / 2);
    return planes;
}

inline imgproc::ConstFramePlanes constPlanes(const imgproc::FramePlanes& planes) {
    imgproc::ConstFramePlanes result;
    result.count = planes.count;
    for(size_t i = 0; i < planes.view.size(); ++i) result.view[i] = planes.view[i];
    return result;
}

inline void remapFrame(ImgFrame& input, ImgFrame& output, detail::FrameMap& map) {
    if(isYuv420(input.getType())) {
        detail::remapPlanes(input.getType(), constPlanes(yuvPlanes(input)), yuvPlanes(output), map);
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

