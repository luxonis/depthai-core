#include "FixedPanoramaCompositor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <utility>

#include "StitchingCompositing.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {

namespace {

cv::Vec3d surfaceDirection(CameraModel model, double u, double v) {  // Inverse of the OpenCV warpers' projections; u, v in surface radii
    switch(model) {
        case CameraModel::Equirectangular:
            return {std::sin(CV_PI - v) * std::sin(u), std::cos(CV_PI - v), std::sin(CV_PI - v) * std::cos(u)};
        case CameraModel::Cylindrical:
            return {std::sin(u), v, std::cos(u)};
        case CameraModel::Perspective:
        case CameraModel::Fisheye:
        case CameraModel::RadialDivision:
            break;
    }
    return {u, v, 1.0};
}

std::optional<cv::Point2d> surfacePoint(CameraModel model, const cv::Vec3d& direction) {  // Empty behind a flat surface
    switch(model) {
        case CameraModel::Equirectangular:
            return cv::Point2d(std::atan2(direction[0], direction[2]), CV_PI - std::acos(direction[1] / cv::norm(direction)));
        case CameraModel::Cylindrical:
            return cv::Point2d(std::atan2(direction[0], direction[2]), direction[1] / std::hypot(direction[0], direction[2]));
        case CameraModel::Perspective:
        case CameraModel::Fisheye:
        case CameraModel::RadialDivision:
            break;
    }
    if(direction[2] <= 0.0) return std::nullopt;
    return cv::Point2d(direction[0] / direction[2], direction[1] / direction[2]);
}

double groundDistance(const FixedPanoramaCompositor::Ground& ground, const cv::Vec3d& origin, const cv::Vec3d& ray) {  // Infinite for a ray straight up
    const cv::Vec3d alongWall = ray - ray.dot(ground.up) * ground.up;
    const cv::Vec3d fromAxis = (origin - ground.eye) - (origin - ground.eye).dot(ground.up) * ground.up;
    const double a = alongWall.dot(alongWall);
    const double b = alongWall.dot(fromAxis);
    const double c = fromAxis.dot(fromAxis) - ground.wallDistance * ground.wallDistance;
    double distance = a > 1e-12 ? (-b + std::sqrt(std::max(0.0, b * b - a * c))) / a : std::numeric_limits<double>::infinity();
    const double down = -ray.dot(ground.up);
    if(down > 0.0) distance = std::min(distance, ground.up.dot(origin - ground.point) / down);
    return distance;
}

cv::Vec3d surfaceHit(const FixedPanoramaCompositor::Ground& ground,
                     const cv::Vec3d& origin,
                     const cv::Vec3d& ray,
                     const cv::Vec3d& from) {  // A ray that hits nothing gives its own direction, a point at infinity
    const double distance = groundDistance(ground, origin, ray);
    return std::isinf(distance) ? ray : origin + distance * ray - from;
}

cv::Rect buildGroundMaps(CameraModel model,  // scale: surface radius in pixels
                         double scale,
                         const FixedPanoramaCompositor::Ground& ground,
                         const cv::detail::CameraParams& camera,
                         const cv::Size& imageSize,
                         cv::Mat& mapX,
                         cv::Mat& mapY) {
    const cv::Rect roi = FixedPanoramaCompositor::groundRoi(model, scale, ground, camera, imageSize);
    cv::Matx33d intrinsics;
    camera.K().convertTo(intrinsics, CV_64F);
    cv::Matx33d toCamera;
    camera.R.convertTo(toCamera, CV_64F);
    toCamera = toCamera.t();
    const cv::Vec3d center = camera.t;

    mapX.create(roi.size(), CV_32F);
    mapY.create(roi.size(), CV_32F);
    cv::parallel_for_(cv::Range(0, roi.height), [&](const cv::Range& rows) {
        for(int row = rows.start; row < rows.end; ++row) {
            auto* xs = mapX.ptr<float>(row);
            auto* ys = mapY.ptr<float>(row);
            for(int column = 0; column < roi.width; ++column) {
                const cv::Vec3d direction = surfaceDirection(model, (roi.x + column) / scale, (roi.y + row) / scale);
                const cv::Vec3d inCamera = toCamera * surfaceHit(ground, ground.eye, direction, center);
                xs[column] = -1.0f;
                ys[column] = -1.0f;
                if(inCamera[2] <= 0.0) continue;
                xs[column] = static_cast<float>(intrinsics(0, 0) * inCamera[0] / inCamera[2] + intrinsics(0, 2));
                ys[column] = static_cast<float>(intrinsics(1, 1) * inCamera[1] / inCamera[2] + intrinsics(1, 2));
            }
        }
    });
    return roi;
}

}  // namespace

cv::Rect FixedPanoramaCompositor::groundRoi(
    CameraModel model, double scale, const Ground& ground, const cv::detail::CameraParams& camera, const cv::Size& imageSize) {
    cv::Matx33d intrinsics;
    camera.K().convertTo(intrinsics, CV_64F);
    cv::Matx33d rotation;
    camera.R.convertTo(rotation, CV_64F);
    const cv::Vec3d center = camera.t;

    constexpr int STEP = 8;
    const int halfTurn = static_cast<int>(std::floor(CV_PI * scale));
    const auto clampToTwoTurns = [&](double coordinate) {
        return static_cast<float>(std::clamp(coordinate * scale, -4.0 * halfTurn, 4.0 * halfTurn));
    };  // A cylinder or a flat surface sends samples near its axis or horizon arbitrarily far
    const cv::Matx33d pixelToRay = rotation * intrinsics.inv();
    std::vector<cv::Point2f> landed;
    for(int y = 0; y < imageSize.height + STEP; y += STEP) {
        for(int x = 0; x < imageSize.width + STEP; x += STEP) {
            const cv::Vec3d ray = pixelToRay * cv::Vec3d(std::min(x, imageSize.width - 1), std::min(y, imageSize.height - 1), 1.0);
            const auto point = surfacePoint(model, surfaceHit(ground, center, ray, ground.eye));
            if(point) landed.emplace_back(clampToTwoTurns(point->x), clampToTwoTurns(point->y));
        }
    }
    DAI_CHECK_V(!landed.empty(), "A panorama input does not see the projection surface");
    const cv::Rect grid = cv::boundingRect(landed);
    cv::Rect roi(grid.x - STEP, grid.y - STEP, grid.width + 2 * STEP, grid.height + 2 * STEP);
    if(model == CameraModel::Cylindrical) {  // An angular surface repeats after one turn: a camera across the wrap already spans all of it
        roi &= cv::Rect(-halfTurn, -halfTurn, 2 * halfTurn + 1, 2 * halfTurn + 1);
    }
    if(model == CameraModel::Equirectangular) {
        roi &= cv::Rect(-halfTurn, 0, 2 * halfTurn + 1, halfTurn + 1);
    }
    if(model == CameraModel::Perspective) {
        roi &= cv::Rect(-halfTurn, -halfTurn, 2 * halfTurn + 1, 2 * halfTurn + 1);
    }
    DAI_CHECK_V(!roi.empty(),
                "A panorama input sees the projection surface only more than 72 degrees from the panorama center; use "
                "setCameraModel(CameraModel::Equirectangular)");
    return roi;
}

void FixedPanoramaCompositor::setConfig(const Config& config) {
    this->config = config;
    reset();
}

void FixedPanoramaCompositor::reset() {
    prepared = false;
    composeScale = 1.0;
    warperScale = 0.0;
    canvas = {};
    sources.clear();
    blender = FixedBlender{};
}

bool FixedPanoramaCompositor::isPrepared() const {
    return prepared;
}

cv::Size FixedPanoramaCompositor::getCanvasSize() const {
    return getCanvas().size();
}

cv::Rect FixedPanoramaCompositor::getCanvas() const {
    DAI_CHECK_V(prepared, "The fixed panorama compositor was not prepared yet");
    return canvas;
}

double FixedPanoramaCompositor::getWarperScale() const {
    DAI_CHECK_V(prepared, "The fixed panorama compositor was not prepared yet");
    return warperScale;
}

cv::Mat FixedPanoramaCompositor::getSourceMask(size_t sourceIndex) const {
    DAI_CHECK_V(prepared && sourceIndex < sources.size(), "The fixed panorama source {} is unavailable", sourceIndex);
    cv::Mat mask = cv::Mat::zeros(canvas.size(), CV_8U);
    const auto& source = sources[sourceIndex];
    source.seamMask.copyTo(mask(cv::Rect(source.roi.tl() - canvas.tl(), source.seamMask.size())));
    return mask;
}

void FixedPanoramaCompositor::prepare(const std::vector<cv::Mat>& images, const std::vector<cv::detail::CameraParams>& cameras, double registrationScale) {
    reset();
    DAI_CHECK_V(!images.empty(), "A fixed panorama needs at least one image");
    DAI_CHECK_V(images.size() == cameras.size(), "Got {} panorama images but {} registered cameras", images.size(), cameras.size());
    DAI_CHECK_V(registrationScale > 0.0, "The panorama registration scale must be positive, got {}", registrationScale);

    composeScale = 1.0;
    if(config.compositingResolution > 0.0) {
        composeScale = std::min(1.0, std::sqrt(config.compositingResolution * 1e6 / static_cast<double>(images.front().size().area())));
    }
    const double composeWorkAspect = composeScale / registrationScale;

    std::vector<double> focals;
    focals.reserve(cameras.size());
    for(const auto& camera : cameras) focals.push_back(camera.focal);
    std::sort(focals.begin(), focals.end());
    const auto middle = focals.size() / 2;
    const double warpedImageScale = focals.size() % 2 == 0 ? 0.5 * (focals[middle - 1] + focals[middle]) : focals[middle];
    warperScale = warpedImageScale * composeWorkAspect;
    auto warper = stitching::createWarper(config.cameraModel)->create(static_cast<float>(warperScale));

    sources.reserve(images.size());
    std::vector<FixedBlender::Source> blendSources(images.size());
    for(size_t i = 0; i < images.size(); ++i) {
        DAI_CHECK_V(!images[i].empty(), "Panorama input {} is empty", i);

        auto camera = cameras[i];
        camera.focal *= composeWorkAspect;
        camera.ppx *= composeWorkAspect;
        camera.ppy *= composeWorkAspect;
        cv::Mat intrinsics;
        camera.K().convertTo(intrinsics, CV_32F);

        Source source;
        source.inputSize = images[i].size();
        source.composeInputSize = cv::Size(cvRound(images[i].cols * composeScale), cvRound(images[i].rows * composeScale));

        cv::Mat mapX;
        cv::Mat mapY;
        if(config.ground) {
            source.roi = buildGroundMaps(config.cameraModel, warperScale, *config.ground, camera, source.composeInputSize, mapX, mapY);
        } else {
            source.roi = warper->buildMaps(source.composeInputSize, intrinsics, camera.R, mapX, mapY);
            source.roi.width = mapX.cols;
            source.roi.height = mapX.rows;
        }

        auto& blendSource = blendSources[i];
        blendSource.tl = source.roi.tl();
        const cv::Mat inputMask(source.composeInputSize, CV_8U, cv::Scalar::all(255));
        cv::remap(inputMask, blendSource.mask, mapX, mapY, cv::INTER_NEAREST, cv::BORDER_CONSTANT);
        cv::convertMaps(mapX, mapY, blendSource.map1, blendSource.map2, CV_16SC2);

        canvas = sources.empty() ? source.roi : canvas | source.roi;
        sources.push_back(std::move(source));
    }
    DAI_CHECK_V(canvas.width > 0 && canvas.height > 0, "The registered panorama has an empty canvas");

    if(config.composition == Composition::BLENDED) {
        const auto seamMasks = blender.prepareBlended(canvas,
                                                      std::move(blendSources),
                                                      composeInputs(images),
                                                      *stitching::createSeamFinder(config.seamFinder),
                                                      config.seamEstimationResolution,
                                                      cv::BORDER_REFLECT);
        for(size_t i = 0; i < sources.size(); ++i) sources[i].seamMask = seamMasks[i];
    } else {
        cv::Mat later = cv::Mat::zeros(canvas.size(), CV_8U);
        for(size_t i = sources.size(); i-- > 0;) {
            auto& blendSource = blendSources[i];
            const cv::Rect placed(blendSource.tl - canvas.tl(), blendSource.mask.size());
            blendSource.seamMask = blendSource.mask & ~later(placed);
            later(placed) |= blendSource.mask;
            sources[i].seamMask = blendSource.seamMask;
        }
        blender.prepare(canvas, blendSources, 0, cv::BORDER_REFLECT);
    }
    prepared = true;
}

std::vector<cv::Mat> FixedPanoramaCompositor::composeInputs(const std::vector<cv::Mat>& images) const {
    DAI_CHECK_V(images.size() == sources.size(), "Expected {} panorama images, got {}", sources.size(), images.size());

    std::vector<cv::Mat> inputs(sources.size());
    for(size_t i = 0; i < sources.size(); ++i) {
        DAI_CHECK_V(images[i].size() == sources[i].inputSize,
                    "Panorama input {} changed its size from {}x{} to {}x{}",
                    i,
                    sources[i].inputSize.width,
                    sources[i].inputSize.height,
                    images[i].cols,
                    images[i].rows);
        if(images[i].size() == sources[i].composeInputSize) {
            inputs[i] = images[i];
        } else {
            cv::resize(images[i], inputs[i], sources[i].composeInputSize, 0, 0, cv::INTER_LINEAR_EXACT);
        }
    }
    return inputs;
}

cv::Mat FixedPanoramaCompositor::compose(const std::vector<cv::Mat>& images) {
    DAI_CHECK_V(prepared, "The fixed panorama compositor was not prepared yet");
    return blender.blend(composeInputs(images));
}

}  // namespace utilities
}  // namespace dai
