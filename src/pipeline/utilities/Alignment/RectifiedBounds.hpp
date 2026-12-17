#pragma once

#include <spdlog/logger.h>

#include <cmath>
#include <cstdint>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "depthai/utility/matrixOps.hpp"

namespace dai {
namespace detail {

constexpr int MAX_RECTIFIED_DIMENSION = 16384;  // Keeps the four float rectification maps <= 256 MiB, before frame pools
constexpr int MAX_RECTIFIED_PIXELS = 16 * 1024 * 1024;

inline bool isRectifiedSizeSupported(int width, int height) {
    return width > 0 && height > 0 && width <= MAX_RECTIFIED_DIMENSION && height <= MAX_RECTIFIED_DIMENSION
           && static_cast<std::int64_t>(width) * height <= MAX_RECTIFIED_PIXELS;
}

inline bool isPinholeCameraMatrix(const cv::Mat& cameraMatrix) {  // The only matrices that OpenCV rectification reads fully (fx, fy, cx, cy)
    cv::Matx33d k;
    cameraMatrix.convertTo(k, CV_64F);
    return k(0, 1) == 0.0 && k(1, 0) == 0.0 && k(2, 0) == 0.0 && k(2, 1) == 0.0 && k(2, 2) == 1.0;
}

inline cv::Mat rectifiedCameraMatrix(const cv::Mat& sourceK) {  // No turn, no flip: the depth shift moves pixels along the baseline
    cv::Matx33d k;
    sourceK.convertTo(k, CV_64F);
    if(std::abs(k(2, 2)) > 1e-12) k *= 1.0 / k(2, 2);  // A matrix that sends the principal point to infinity keeps a finite scale
    const cv::Matx33d pinhole(std::hypot(k(0, 0), k(1, 0)), 0.0, k(0, 2), 0.0, std::hypot(k(0, 1), k(1, 1)), k(1, 2), 0.0, 0.0, 1.0);
    cv::Mat rectifiedK;
    cv::Mat(pinhole).convertTo(rectifiedK, sourceK.type());
    return rectifiedK;
}

inline void initRectifyMap(
    const cv::Mat& sourceK, const cv::Mat& sourceDistortion, const cv::Mat& rotation, const cv::Mat& newK, cv::Size size, cv::Mat& mapX, cv::Mat& mapY) {
    if(isPinholeCameraMatrix(sourceK)) {
        dai::matrix::initUndistortRectifyMap(sourceK, sourceDistortion, rotation, newK, size, CV_32FC1, mapX, mapY);
        return;
    }
    cv::Mat normalized, unusedMap, pixels;  // A turned or sheared source: rectify to the normalized plane, then apply the full matrix
    dai::matrix::initUndistortRectifyMap(cv::Mat::eye(3, 3, CV_64F), sourceDistortion, rotation, newK, size, CV_32FC2, normalized, unusedMap);
    cv::Mat k;
    sourceK.convertTo(k, CV_64F);
    cv::perspectiveTransform(normalized, pixels, k);
    std::vector<cv::Mat> channels;
    cv::split(pixels, channels);
    mapX = channels[0];
    mapY = channels[1];
}

inline void undistortToNormalized(const std::vector<cv::Point2d>& pixels,
                                  std::vector<cv::Point2d>& normalized,
                                  const cv::Mat& cameraMatrix,
                                  const cv::Mat& distortion,
                                  const cv::TermCriteria& criteria) {
    if(isPinholeCameraMatrix(cameraMatrix)) {
        cv::undistortPoints(pixels, normalized, cameraMatrix, distortion, cv::noArray(), cv::noArray(), criteria);
        return;
    }
    cv::Matx33d k;
    cameraMatrix.convertTo(k, CV_64F);
    std::vector<cv::Point2d> distorted;
    cv::perspectiveTransform(pixels, distorted, cv::Mat(k.inv()));  // A turned or sheared source: the full inverse matrix, then undistort
    cv::undistortPoints(distorted, normalized, cv::Matx33d::eye(), distortion, cv::noArray(), cv::noArray(), criteria);
}

inline cv::Rect turnedSourceFootprint(cv::Size size, const cv::Mat& sourceK, const cv::Matx33d& rectifiedK) {  // Throws when it is larger than the canvas limit
    cv::Matx33d k;
    sourceK.convertTo(k, CV_64F);
    const std::vector<cv::Point2d> corners{{0.0, 0.0}, {double(size.width), 0.0}, {0.0, double(size.height)}, {double(size.width), double(size.height)}};
    std::vector<cv::Point2d> projected;
    cv::perspectiveTransform(corners, projected, cv::Mat(rectifiedK * k.inv()));
    std::vector<cv::Point2f> points;
    for(const auto& point : projected) {
        if(std::abs(point.x) < MAX_RECTIFIED_DIMENSION && std::abs(point.y) < MAX_RECTIFIED_DIMENSION) points.emplace_back(point);
    }
    const cv::Rect footprint = points.size() == corners.size() ? cv::boundingRect(points) : cv::Rect();
    if(!isRectifiedSizeSupported(footprint.width + footprint.width % 2, footprint.height + footprint.height % 2)) {
        throw std::runtime_error("Alignment: the " + std::to_string(size.width) + "x" + std::to_string(size.height)
                                 + " input needs a rectified canvas larger than the limit (" + std::to_string(MAX_RECTIFIED_DIMENSION) + " pixels per side, "
                                 + std::to_string(MAX_RECTIFIED_PIXELS) + " pixels in total). Use a smaller input image.");
    }
    return footprint;
}

inline cv::Rect rectifiedBounds(cv::Size sourceSize,  // Falls back to the source image when the geometry gives no usable bounds (logged at debug)
                                const cv::Mat& sourceK,
                                const cv::Mat& sourceDistortion,
                                const cv::Mat& sourceRotation,
                                cv::Size targetSize,
                                const cv::Mat& targetK,
                                const cv::Mat& targetRotation,
                                spdlog::logger* logger = nullptr,
                                const cv::Mat& rectifiedK = cv::Mat()) {  // Empty (ImageAlign): sourceK, read as fx, fy, cx and cy only
    const cv::Rect sourceBounds(0, 0, sourceSize.width, sourceSize.height);
    cv::Matx33d projection;
    (rectifiedK.empty() ? sourceK : rectifiedK).convertTo(projection, CV_64F);
    const auto useSourceBounds = [&]() {
        const cv::Rect fallback = rectifiedK.empty() || !isRectifiedSizeSupported(sourceSize.width, sourceSize.height)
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
    cv::Rect bounds = rectifiedK.empty() ? sourceBounds : cv::Rect();  // A turned source rectangle is not its footprint on the un-turned canvas
    const auto includeBorder = [&](cv::Size size, const cv::Mat& intrinsics, const cv::Mat& distortion, const cv::Mat& rotation) {
        std::vector<cv::Point2d> border, normalized;
        std::vector<cv::Point2f> rectified;
        border.reserve(2 * (size.width + size.height + 2));
        for(int x = 0; x <= size.width; ++x) {
            border.emplace_back(x, 0);
            border.emplace_back(x, size.height);
        }
        for(int y = 0; y <= size.height; ++y) {
            border.emplace_back(0, y);
            border.emplace_back(size.width, y);
        }
        const cv::TermCriteria criteria(cv::TermCriteria::COUNT, 30, 0.01);
        if(rectifiedK.empty()) {
            cv::undistortPoints(border, normalized, intrinsics, distortion, cv::noArray(), cv::noArray(), criteria);
        } else {
            undistortToNormalized(border, normalized, intrinsics, distortion, criteria);
        }
        cv::Matx33d rectification;
        rotation.convertTo(rectification, CV_64F);
        rectified.reserve(normalized.size());
        for(const auto& point : normalized) {
            const cv::Vec3d ray = rectification * cv::Vec3d(point.x, point.y, 1.0);
            if(!std::isfinite(ray[2]) || ray[2] <= 1e-6) {
                return false;
            }
            const cv::Vec3d pixel = projection * ray;
            const cv::Point2d projected(pixel[0] / pixel[2], pixel[1] / pixel[2]);
            if(!std::isfinite(projected.x) || !std::isfinite(projected.y) || projected.x <= -MAX_RECTIFIED_DIMENSION || projected.x >= MAX_RECTIFIED_DIMENSION
               || projected.y <= -MAX_RECTIFIED_DIMENSION || projected.y >= MAX_RECTIFIED_DIMENSION) {
                return false;
            }
            rectified.emplace_back(projected.x, projected.y);
        }
        bounds |= cv::boundingRect(rectified);
        return true;
    };
    if(!includeBorder(sourceSize, sourceK, sourceDistortion, sourceRotation) || !includeBorder(targetSize, targetK, cv::Mat{}, targetRotation)
       || !isRectifiedSizeSupported(bounds.width + bounds.width % 2, bounds.height + bounds.height % 2)) {
        return useSourceBounds();
    }
    return bounds;
}

}  // namespace detail
}  // namespace dai
