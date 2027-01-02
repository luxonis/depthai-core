#pragma once
#include "depthai/pipeline/datatype/ImgAnnotations.hpp"
#include "fields.hpp"
#include "temp_folder.hpp"

using Bytes = std::vector<uint8_t>;
using Json = nlohmann::json;

namespace {
using SavedMessages = Types<dai::ImgFrame,
                            dai::EncodedFrame,
                            dai::NNData,
                            dai::IMUData,
                            dai::PointCloudData,
                            dai::SegmentationMask,
                            dai::ImgDetections,
                            dai::SpatialImgDetections,
                            dai::ImgAnnotations,
                            dai::RGBDData>;

template <class T>
T filled(Rand& r, unsigned row = 5) {
    T m{};
    Filler{r, row % 4 != 0, true}(m);
    Bytes data(static_cast<size_t>(r.integer(1, 60)));
    for(auto& byte : data) byte = static_cast<uint8_t>(r.integer(0, 255));
    if constexpr(std::is_same_v<T, dai::IMUData>) {
        for(auto& p : m.packets) p.rotationVector.rotationVectorAccuracy = 0;
    } else if constexpr(std::is_same_v<T, dai::SegmentationMask>) {
        m.setMask(data, 1, data.size());
    } else if constexpr(std::is_same_v<T, dai::ImgDetections> || std::is_same_v<T, dai::SpatialImgDetections>) {
        m.setSegmentationMask(data, 1, data.size());
        for(auto& d : m.detections) {
            if(!d.boundingBox) d.xmin = d.ymin = d.xmax = d.ymax = 0;
            if(d.keypoints) d.keypoints->setEdges(d.keypoints->getKeypoints().size() > 1 ? std::vector<dai::Edge>{{0, 1}, {1, 0}} : std::vector<dai::Edge>{});
        }
    } else if constexpr(std::is_same_v<T, dai::RGBDData>) {
        const auto frame = [&](unsigned kind) -> dai::RGBDData::FrameVariant {
            if(kind == 0) return std::shared_ptr<dai::ImgFrame>{};
            if(kind == 1) return std::make_shared<dai::ImgFrame>(filled<dai::ImgFrame>(r));
            return std::make_shared<dai::EncodedFrame>(filled<dai::EncodedFrame>(r));
        };
        m.setRGBFrame(frame(row % 3));
        m.setDepthFrame(frame(row / 3 % 3));
    } else if constexpr(!std::is_same_v<T, dai::ImgAnnotations>) {
        m.setData(data);
    }
    if constexpr(std::is_same_v<T, dai::PointCloudData>) m.transformation.reset();
    return m;
}
template <class T>
Json contents(const T& m, bool withData = true) {
    Json j = m;
    j["bytes"] = withData ? Bytes(m.getData().begin(), m.getData().end()) : Bytes{};
    if constexpr(std::is_same_v<T, dai::RGBDData>) {
        const auto add = [&](const char* name, const auto& frame) {
            if(!frame) return;
            j[name] = std::visit([&](const auto& f) { return contents(*f, withData); }, *frame);
            j[name]["kind"] = frame->index();
        };
        add("color", m.getRGBFrame());
        add("depth", m.getDepthFrame());
    }
    return j;
}
}  // namespace
