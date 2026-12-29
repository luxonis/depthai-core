#pragma once

#include <spdlog/logger.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "imgproc/Calib.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Contour.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace detail {

constexpr int MAX_RECTIFIED_DIMENSION = 16384;  // Keeps the four float rectification maps <= 256 MiB, before frame pools
constexpr int MAX_RECTIFIED_PIXELS = 16 * 1024 * 1024;

inline bool isRectifiedSizeSupported(int width, int height) {
    return width > 0 && height > 0 && width <= MAX_RECTIFIED_DIMENSION && height <= MAX_RECTIFIED_DIMENSION
           && static_cast<std::int64_t>(width) * height <= MAX_RECTIFIED_PIXELS;
}

inline bool isPinholeCameraMatrix(const imgproc::Mat3& k) {  // The only matrices that OpenCV rectification reads fully (fx, fy, cx, cy)
    return k(0, 1) == 0.0 && k(1, 0) == 0.0 && k(2, 0) == 0.0 && k(2, 1) == 0.0 && k(2, 2) == 1.0;
}

inline imgproc::Mat3 rectifiedCameraMatrix(imgproc::Mat3 k) {  // No turn, no flip: the depth shift moves pixels along the baseline
    if(std::abs(k(2, 2)) > 1e-12) {
        const double scale = 1.0 / k(2, 2);  // A matrix that sends the principal point to infinity keeps a finite scale
        for(int r = 0; r < 3; ++r)
            for(int c = 0; c < 3; ++c) k(r, c) *= scale;
    }
    return imgproc::Mat3({std::hypot(k(0, 0), k(1, 0)), 0.0, k(0, 2), 0.0, std::hypot(k(0, 1), k(1, 1)), k(1, 2), 0.0, 0.0, 1.0});
}

inline void initRectifyMap(const imgproc::Mat3& sourceK,
                           const std::vector<double>& sourceDistortion,
                           const imgproc::Mat3& rotation,
                           const imgproc::Mat3& newK,
                           const imgproc::ImageView& mapX,
                           const imgproc::ImageView& mapY) {
    const std::vector<double> newCamera(newK.values().begin(), newK.values().end());
    if(isPinholeCameraMatrix(sourceK)) {
        imgproc::UndistortMaps maps;
        maps.x = mapX;
        maps.y = mapY;
        imgproc::initUndistortRectifyMap({sourceK, sourceDistortion, rotation, newCamera}, maps);
        return;
    }
    imgproc::Image normalized(mapX.width(), mapX.height(), imgproc::Elem::F32, 2), pixels(mapX.width(), mapX.height(), imgproc::Elem::F32, 2);
    imgproc::UndistortMaps maps;  // A turned or sheared source: rectify to the normalized plane, then apply the full matrix
    maps.x = normalized.view();
    imgproc::initUndistortRectifyMap({imgproc::Mat3::identity(), sourceDistortion, rotation, newCamera}, maps);
    imgproc::perspectiveTransform(normalized.view(), pixels.view(), sourceK);
    imgproc::split(pixels.view(), {mapX, mapY});
}

inline std::vector<std::array<double, 2>> undistortToNormalized(const std::vector<std::array<double, 2>>& pixels,
                                                                const imgproc::Mat3& cameraMatrix,
                                                                const std::vector<double>& distortion,
                                                                int iterations) {
    std::vector<std::array<double, 2>> normalized(pixels.size()), distorted;
    if(pixels.empty()) return normalized;
    const auto out = imgproc::pointsView(normalized[0].data(), normalized.size());
    if(isPinholeCameraMatrix(cameraMatrix)) {
        imgproc::undistortPoints(imgproc::pointsView(pixels[0].data(), pixels.size()), out, cameraMatrix, distortion, iterations);
        return normalized;
    }
    distorted.resize(pixels.size());  // A turned or sheared source: the full inverse matrix, then undistort
    imgproc::perspectiveTransform(
        imgproc::pointsView(pixels[0].data(), pixels.size()), imgproc::pointsView(distorted[0].data(), distorted.size()), inverse(cameraMatrix));
    imgproc::undistortPoints(imgproc::pointsView(distorted[0].data(), distorted.size()), out, imgproc::Mat3::identity(), distortion, iterations);
    return normalized;
}

inline imgproc::RectI turnedSourceFootprint(imgproc::Size size,
                                            const imgproc::Mat3& sourceK,
                                            const imgproc::Mat3& rectifiedK) {  // Throws when it is larger than the canvas limit
    const std::array<double, 8> corners{0.0, 0.0, double(size.width), 0.0, 0.0, double(size.height), double(size.width), double(size.height)};
    std::array<double, 8> projected{};
    imgproc::perspectiveTransform(imgproc::pointsView(corners.data(), 4), imgproc::pointsView(projected.data(), 4), mul(rectifiedK, inverse(sourceK)));
    std::vector<imgproc::PointF> points;
    for(size_t i = 0; i < 4; ++i) {
        const double x = projected[2 * i], y = projected[2 * i + 1];
        if(std::abs(x) < MAX_RECTIFIED_DIMENSION && std::abs(y) < MAX_RECTIFIED_DIMENSION) points.push_back({static_cast<float>(x), static_cast<float>(y)});
    }
    const imgproc::RectI footprint = points.size() == 4 ? imgproc::boundingRect(points.data(), points.size()) : imgproc::RectI();
    if(!isRectifiedSizeSupported(footprint.width + footprint.width % 2, footprint.height + footprint.height % 2)) {
        throw std::runtime_error("Alignment: the " + std::to_string(size.width) + "x" + std::to_string(size.height)
                                 + " input needs a rectified canvas larger than the limit (" + std::to_string(MAX_RECTIFIED_DIMENSION) + " pixels per side, "
                                 + std::to_string(MAX_RECTIFIED_PIXELS) + " pixels in total). Use a smaller input image.");
    }
    return footprint;
}

inline imgproc::RectI rectifiedBounds(
    imgproc::Size sourceSize,  // Falls back to the source image when the geometry gives no usable bounds (logged at debug)
    const imgproc::Mat3& sourceK,
    const std::vector<double>& sourceDistortion,
    const imgproc::Mat3& sourceRotation,
    imgproc::Size targetSize,
    const imgproc::Mat3& targetK,
    const imgproc::Mat3& targetRotation,
    spdlog::logger* logger = nullptr,
    const std::optional<imgproc::Mat3>& rectifiedK = std::nullopt) {  // Empty (ImageAlign): sourceK, read as fx, fy, cx and cy only
    const imgproc::RectI sourceBounds{0, 0, sourceSize.width, sourceSize.height};
    const imgproc::Mat3 projection = rectifiedK ? *rectifiedK : sourceK;
    const auto useSourceBounds = [&]() {
        const imgproc::RectI fallback = !rectifiedK || !isRectifiedSizeSupported(sourceSize.width, sourceSize.height)
                                            ? sourceBounds
                                            : turnedSourceFootprint(sourceSize, sourceK, projection);
        if(logger) {
            logger->debug("Alignment: expanded rectified bounds are not usable, using the input footprint {}x{} as the rectified canvas",
                          fallback.width,
                          fallback.height);
        }
        return fallback;
    };
    if(!isRectifiedSizeSupported(sourceSize.width, sourceSize.height) || !isRectifiedSizeSupported(targetSize.width, targetSize.height)) {
        return useSourceBounds();
    }
    imgproc::RectI bounds = rectifiedK ? imgproc::RectI() : sourceBounds;  // A turned source rectangle is not its footprint on the un-turned canvas
    const auto includeBorder = [&](imgproc::Size size, const imgproc::Mat3& intrinsics, const std::vector<double>& distortion, const imgproc::Mat3& rotation) {
        std::vector<std::array<double, 2>> border, normalized;
        std::vector<imgproc::PointF> rectified;
        border.reserve(2 * (size.width + size.height + 2));
        for(int x = 0; x <= size.width; ++x) {
            border.push_back({double(x), 0.0});
            border.push_back({double(x), double(size.height)});
        }
        for(int y = 0; y <= size.height; ++y) {
            border.push_back({0.0, double(y)});
            border.push_back({double(size.width), double(y)});
        }
        constexpr int iterations = 30;
        if(!rectifiedK) {
            normalized.resize(border.size());
            imgproc::undistortPoints(imgproc::pointsView(border[0].data(), border.size()),
                                     imgproc::pointsView(normalized[0].data(), normalized.size()),
                                     intrinsics,
                                     distortion,
                                     iterations);
        } else {
            normalized = undistortToNormalized(border, intrinsics, distortion, iterations);
        }
        rectified.reserve(normalized.size());
        for(const auto& point : normalized) {
            const auto ray = mul(rotation, Vec3{point[0], point[1], 1.0});
            if(!std::isfinite(ray[2]) || ray[2] <= 1e-6) {
                return false;
            }
            const auto pixel = mul(projection, ray);
            const double px = pixel[0] / pixel[2], py = pixel[1] / pixel[2];
            if(!std::isfinite(px) || !std::isfinite(py) || px <= -MAX_RECTIFIED_DIMENSION || px >= MAX_RECTIFIED_DIMENSION || py <= -MAX_RECTIFIED_DIMENSION
               || py >= MAX_RECTIFIED_DIMENSION) {
                return false;
            }
            rectified.push_back({static_cast<float>(px), static_cast<float>(py)});
        }
        bounds = bounds.unite(imgproc::boundingRect(rectified.data(), rectified.size()));
        return true;
    };
    if(!includeBorder(sourceSize, sourceK, sourceDistortion, sourceRotation) || !includeBorder(targetSize, targetK, {}, targetRotation)
       || !isRectifiedSizeSupported(bounds.width + bounds.width % 2, bounds.height + bounds.height % 2)) {
        return useSourceBounds();
    }
    return bounds;
}

}  // namespace detail
}  // namespace dai
