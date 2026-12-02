#pragma once

#include <spdlog/logger.h>

#include <cmath>
#include <cstdint>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace dai {
namespace detail {

constexpr int MAX_RECTIFIED_DIMENSION = 16384;  // Keeps the four float rectification maps <= 256 MiB, before frame pools
constexpr int MAX_RECTIFIED_PIXELS = 16 * 1024 * 1024;

inline bool isRectifiedSizeSupported(int width, int height) {
    return width > 0 && height > 0 && width <= MAX_RECTIFIED_DIMENSION && height <= MAX_RECTIFIED_DIMENSION
           && static_cast<std::int64_t>(width) * height <= MAX_RECTIFIED_PIXELS;
}

// cv::initUndistortRectifyMap and cv::undistortPoints read only fx, fy, cx and cy of a camera matrix. The matrix of a turned or sheared
// image (ImageManip) has more nonzero terms, so the functions below send such an image through the normalized image plane.
inline bool isPinholeCameraMatrix(const cv::Mat& cameraMatrix) {
    cv::Matx33d k;
    cameraMatrix.convertTo(k, CV_64F);
    return k(0, 1) == 0.0 && k(1, 0) == 0.0 && k(2, 0) == 0.0 && k(2, 1) == 0.0 && k(2, 2) == 1.0;
}

// The pinhole camera of the rectified image: the scale of the source along each image axis, with no turn and no flip. The depth shift
// (shiftDepthImg on the host, the DSP on RVC4) moves pixels in the direction of the baseline, so the rectified image must not be mirrored.
inline cv::Mat rectifiedCameraMatrix(const cv::Mat& sourceK) {
    cv::Matx33d k;
    sourceK.convertTo(k, CV_64F);
    if(std::abs(k(2, 2)) > 1e-12) k *= 1.0 / k(2, 2);  // A matrix that sends the principal point to infinity keeps a finite scale
    const cv::Matx33d pinhole(std::hypot(k(0, 0), k(1, 0)), 0.0, k(0, 2), 0.0, std::hypot(k(0, 1), k(1, 1)), k(1, 2), 0.0, 0.0, 1.0);
    cv::Mat rectifiedK;
    cv::Mat(pinhole).convertTo(rectifiedK, sourceK.type());
    return rectifiedK;
}

// cv::initUndistortRectifyMap (CV_32FC1 maps) for any camera matrix of the source
inline void initRectifyMap(
    const cv::Mat& sourceK, const cv::Mat& sourceDistortion, const cv::Mat& rotation, const cv::Mat& newK, cv::Size size, cv::Mat& mapX, cv::Mat& mapY) {
    if(isPinholeCameraMatrix(sourceK)) {
        cv::initUndistortRectifyMap(sourceK, sourceDistortion, rotation, newK, size, CV_32FC1, mapX, mapY);
        return;
    }
    cv::Mat normalized, unusedMap, pixels;
    cv::initUndistortRectifyMap(cv::Mat::eye(3, 3, CV_64F), sourceDistortion, rotation, newK, size, CV_32FC2, normalized, unusedMap);
    cv::Mat k;
    sourceK.convertTo(k, CV_64F);
    cv::perspectiveTransform(normalized, pixels, k);
    std::vector<cv::Mat> channels;
    cv::split(pixels, channels);
    mapX = channels[0];
    mapY = channels[1];
}

// cv::undistortPoints (normalized coordinates) for any camera matrix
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
    cv::perspectiveTransform(pixels, distorted, cv::Mat(k.inv()));
    cv::undistortPoints(distorted, normalized, cv::Matx33d::eye(), distortion, cv::noArray(), cv::noArray(), criteria);
}

// rectifiedK: the camera of a rectified image that initRectifyMap makes (Align). Empty: the rectified camera is sourceK, and the maps come
// from cv::initUndistortRectifyMap, which reads only fx, fy, cx and cy of sourceK (ImageAlign).
inline cv::Rect rectifiedBounds(cv::Size sourceSize,  // Falls back to the source image when the geometry gives no usable bounds (logged at debug)
                                const cv::Mat& sourceK,
                                const cv::Mat& sourceDistortion,
                                const cv::Mat& sourceRotation,
                                cv::Size targetSize,
                                const cv::Mat& targetK,
                                const cv::Mat& targetRotation,
                                spdlog::logger* logger = nullptr,
                                const cv::Mat& rectifiedK = cv::Mat()) {
    const cv::Rect sourceBounds(0, 0, sourceSize.width, sourceSize.height);
    const auto useSourceBounds = [&]() {
        if(logger) {
            logger->debug(
                "Alignment: expanded rectified bounds are not usable, using the input size {}x{} as the rectified canvas", sourceSize.width, sourceSize.height);
        }
        return sourceBounds;
    };
    if(!isRectifiedSizeSupported(sourceSize.width, sourceSize.height) || !isRectifiedSizeSupported(targetSize.width, targetSize.height)) {
        return useSourceBounds();
    }
    cv::Rect bounds = sourceBounds;
    cv::Matx33d projection;
    (rectifiedK.empty() ? sourceK : rectifiedK).convertTo(projection, CV_64F);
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
