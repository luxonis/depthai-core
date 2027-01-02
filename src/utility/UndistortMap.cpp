#include "utility/UndistortMap.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "imgproc/Image.hpp"
#include "imgproc/Runtime.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace dai {
namespace impl {

namespace {

constexpr int TILE_SIZE = 128;

int tilesOf(int size) {
    return (size + TILE_SIZE - 1) / TILE_SIZE;
}

}  // namespace

void refineMaps(const DistortionRefinement& refinement,
                const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                const imgproc::ImageView& mapX,
                const imgproc::ImageView& mapY) {
    const utility::DistortionRefinementEvaluator evaluator(refinement, intrinsicMatrix);
    for(int y = 0; y < mapX.height(); ++y) {
        auto* rowX = mapX.row<float>(y);
        auto* rowY = mapY.row<float>(y);
        for(int x = 0; x < mapX.width(); ++x) {
            const auto raw = evaluator.refine({{rowX[x], rowY[x]}});
            rowX[x] = static_cast<float>(raw[0]);
            rowY[x] = static_cast<float>(raw[1]);
        }
    }
}

imgproc::UndistortParams undistortParams(const std::array<float, 9>& cameraMatrix,
                                         const std::array<float, 9>& newCameraMatrix,
                                         const std::vector<float>& distCoeffs,
                                         float scale) {
    const auto& k = cameraMatrix;
    const auto& n = newCameraMatrix;
    imgproc::UndistortParams params;
    const float shift = 0.5f / scale - 0.5f;
    params.camera = imgproc::Mat3({k[0] / scale, k[1], k[2] / scale + shift, k[3], k[4] / scale, k[5] / scale + shift, k[6], k[7], k[8]});
    params.distortion.assign(distCoeffs.begin(), distCoeffs.end());
    params.newCamera = {n[0] / scale, n[1], n[2] / scale + shift, n[3], n[4] / scale, n[5] / scale + shift, n[6], n[7], n[8]};
    return params;
}

void initUndistortMap(const imgproc::UndistortParams& params,
                      const DistortionRefinement* refinement,
                      const imgproc::ImageView& xy,
                      const imgproc::ImageView& frac) {
    imgproc::UndistortMaps maps;
    if(refinement == nullptr) {
        maps.fixedXY = xy;
        maps.fixedFrac = frac;
        imgproc::initUndistortRectifyMap(params, maps);
        return;
    }
    imgproc::Image mapX(xy.width(), xy.height(), imgproc::Elem::F32, 1), mapY(xy.width(), xy.height(), imgproc::Elem::F32, 1);
    maps.x = mapX.view();
    maps.y = mapY.view();
    imgproc::initUndistortRectifyMap(params, maps);
    refineMaps(*refinement, detail::toMatrix3x3f(params.camera), maps.x, maps.y);
    imgproc::fixedMap(maps.x, maps.y, xy, frac);
}

std::optional<imgproc::RectI> windowOfFrame(const imgproc::UndistortParams& params, imgproc::Size frame, imgproc::Size crop) {
    auto shifted = params.camera.values();
    const double x = shifted[2] - params.newCamera[2], y = shifted[5] - params.newCamera[5];
    shifted[2] = params.newCamera[2];
    shifted[5] = params.newCamera[5];
    if(crop.empty() || !std::equal(shifted.begin(), shifted.end(), params.newCamera.begin()) || x != std::floor(x) || y != std::floor(y) || x < 0 || y < 0
       || x + crop.width > frame.width || y + crop.height > frame.height) {
        return std::nullopt;
    }
    return imgproc::RectI{static_cast<int>(x), static_cast<int>(y), crop.width, crop.height};
}

FrameUndistortMap::FrameUndistortMap(const imgproc::ImageView& xy, const imgproc::ImageView& frac)
    : xy(xy), frac(frac), filledTiles(static_cast<std::size_t>(tilesOf(xy.width())) * tilesOf(xy.height()), false) {}

imgproc::FixedMapView FrameUndistortMap::window(const imgproc::UndistortParams& params, const DistortionRefinement* refinement, const imgproc::RectI& window) {
    const int columns = tilesOf(xy.width());
    std::vector<int> missing;
    for(int row = window.y / TILE_SIZE; row * TILE_SIZE < window.y + window.height; ++row) {
        for(int column = window.x / TILE_SIZE; column * TILE_SIZE < window.x + window.width; ++column) {
            if(!filledTiles[row * columns + column]) missing.push_back(row * columns + column);
        }
    }
    constexpr double TILE_NS = 6.5 * TILE_SIZE * TILE_SIZE;
    imgproc::parallelFor(static_cast<int>(missing.size()), TILE_NS * missing.size(), [&](int i) {
        const int x = missing[i] % columns * TILE_SIZE, y = missing[i] / columns * TILE_SIZE;
        const imgproc::RectI tile{x, y, std::min(TILE_SIZE, xy.width() - x), std::min(TILE_SIZE, xy.height() - y)};
        auto tileParams = params;
        const auto& camera = params.camera.values();
        tileParams.newCamera.assign(camera.begin(), camera.end());
        tileParams.newCamera[2] -= x;
        tileParams.newCamera[5] -= y;
        initUndistortMap(tileParams, refinement, xy.roi(tile), frac.roi(tile));
    });
    for(const int tile : missing) filledTiles[tile] = true;
    return {xy.roi(window), frac.roi(window)};
}

}  // namespace impl
}  // namespace dai
