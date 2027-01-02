#include "SpatialFilter.hpp"

#include <algorithm>
#include <cstdint>

#include "imgproc/Depth.hpp"

namespace dai {

SpatialFilter::SpatialFilter() {}

int SpatialFilter::Init(float alpha, int delta, int iterationNr, int holesFillingRadius) {
    if(alpha != params.alpha) {
        params.alpha = alpha;
    }
    if(delta != params.delta) {
        params.delta = delta;
    }
    if(iterationNr != params.iterationNr) {
        params.iterationNr = iterationNr;
    }
    if(holesFillingRadius != params.holesFillingRadius) {
        params.holesFillingRadius = holesFillingRadius;
    }

    return 0;
}

SpatialFilter::~SpatialFilter() {}

void SpatialFilter::process(std::shared_ptr<dai::ImgFrame>& disparityFrame) {
    auto data = disparityFrame->data->getData();
    const int width = static_cast<int>(disparityFrame->getWidth()), height = static_cast<int>(disparityFrame->getHeight());
    if(width == 0 || height == 0) return;
    imgproc::spatialFilter(imgproc::ImageView::wrap(data.data(), data.size(), width, height, std::int64_t{width} * 2, imgproc::Elem::U16, 1),
                           params.alpha,
                           params.delta,
                           std::max(0, params.iterationNr),
                           static_cast<std::uint8_t>(params.holesFillingRadius));
}

}  // namespace dai
