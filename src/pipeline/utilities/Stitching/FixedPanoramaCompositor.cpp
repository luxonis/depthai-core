#include "FixedPanoramaCompositor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include "StitchingCompositing.hpp"
#include "imgproc/Arith.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Contour.hpp"
#include "imgproc/Remap.hpp"
#include "imgproc/Runtime.hpp"
#include "imgproc/Stitch.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {

namespace {

using detail::Vec3;
using imgproc::ConstImageView;
using imgproc::Elem;
using imgproc::Image;
using imgproc::ImageView;
using imgproc::Mat3;
using imgproc::RectI;

constexpr double PI = 3.1415926535897932384626433832795;
constexpr double GROUND_MAP_NS_PER_PIXEL = 60.0;

struct Point2d {
    double x;
    double y;
};

Vec3 surfaceDirection(CameraModel model, double u, double v) {  // Inverse of the OpenCV warpers' projections; u, v in surface radii
    switch(model) {
        case CameraModel::Equirectangular:
            return {std::sin(PI - v) * std::sin(u), std::cos(PI - v), std::sin(PI - v) * std::cos(u)};
        case CameraModel::Cylindrical:
            return {std::sin(u), v, std::cos(u)};
        case CameraModel::Perspective:
        case CameraModel::Fisheye:
        case CameraModel::RadialDivision:
            break;
    }
    return {u, v, 1.0};
}

std::optional<Point2d> surfacePoint(CameraModel model, const Vec3& direction) {  // Empty behind a flat surface
    switch(model) {
        case CameraModel::Equirectangular:
            return Point2d{std::atan2(direction[0], direction[2]), PI - std::acos(direction[1] / detail::norm(direction))};
        case CameraModel::Cylindrical:
            return Point2d{std::atan2(direction[0], direction[2]), direction[1] / std::hypot(direction[0], direction[2])};
        case CameraModel::Perspective:
        case CameraModel::Fisheye:
        case CameraModel::RadialDivision:
            break;
    }
    if(direction[2] <= 0.0) return std::nullopt;
    return Point2d{direction[0] / direction[2], direction[1] / direction[2]};
}

double groundDistance(const FixedPanoramaCompositor::Ground& ground, const Vec3& origin, const Vec3& ray) {  // Infinite for a ray straight up
    using detail::dot;
    const Vec3 alongWall = ray - dot(ray, ground.up) * ground.up;
    const Vec3 fromAxis = (origin - ground.eye) - dot(origin - ground.eye, ground.up) * ground.up;
    const double a = dot(alongWall, alongWall);
    const double b = dot(alongWall, fromAxis);
    const double c = dot(fromAxis, fromAxis) - ground.wallDistance * ground.wallDistance;
    double distance = a > 1e-12 ? (-b + std::sqrt(std::max(0.0, b * b - a * c))) / a : std::numeric_limits<double>::infinity();
    const double down = -dot(ray, ground.up);
    if(down > 0.0) distance = std::min(distance, dot(ground.up, origin - ground.point) / down);
    return distance;
}

Vec3 surfaceHit(const FixedPanoramaCompositor::Ground& ground,
                const Vec3& origin,
                const Vec3& ray,
                const Vec3& from) {  // A ray that hits nothing gives its own direction, a point at infinity
    const double distance = groundDistance(ground, origin, ray);
    return std::isinf(distance) ? ray : origin + distance * ray - from;
}

void requireRemapSize(const imgproc::Size& source, int width, int height) {
    constexpr int limit = std::numeric_limits<std::int16_t>::max();
    if(width >= limit || height >= limit || source.width >= limit || source.height >= limit) {
        throw std::runtime_error("The image sizes of a panorama must be below 32767, got a " + std::to_string(width) + "x" + std::to_string(height)
                                 + " map of a " + std::to_string(source.width) + "x" + std::to_string(source.height) + " image");
    }
}

RectI buildGroundMaps(CameraModel model,  // scale: surface radius in pixels
                      double scale,
                      const FixedPanoramaCompositor::Ground& ground,
                      const imgproc::CameraParams& camera,
                      const imgproc::Size& imageSize,
                      Image& mapX,
                      Image& mapY) {
    const RectI roi = FixedPanoramaCompositor::groundRoi(model, scale, ground, camera, imageSize);
    requireRemapSize(imageSize, roi.width, roi.height);
    const Mat3 intrinsics = camera.K();
    const Mat3 toCamera = camera.R.transposed();
    const Vec3 center = camera.t;

    mapX = Image(roi.width, roi.height, Elem::F32, 1);
    mapY = Image(roi.width, roi.height, Elem::F32, 1);
    const auto xView = mapX.view();
    const auto yView = mapY.view();
    imgproc::parallelFor(roi.height, GROUND_MAP_NS_PER_PIXEL * roi.width * roi.height, [&](int row) {
        auto* xs = xView.row<float>(row);
        auto* ys = yView.row<float>(row);
        for(int column = 0; column < roi.width; ++column) {
            const Vec3 direction = surfaceDirection(model, (roi.x + column) / scale, (roi.y + row) / scale);
            const Vec3 inCamera = detail::mul(toCamera, surfaceHit(ground, ground.eye, direction, center));
            xs[column] = -1.0f;
            ys[column] = -1.0f;
            if(inCamera[2] <= 0.0) continue;
            xs[column] = static_cast<float>(intrinsics(0, 0) * inCamera[0] / inCamera[2] + intrinsics(0, 2));
            ys[column] = static_cast<float>(intrinsics(1, 1) * inCamera[1] / inCamera[2] + intrinsics(1, 2));
        }
    });
    return roi;
}

}  // namespace

RectI FixedPanoramaCompositor::groundRoi(
    CameraModel model, double scale, const Ground& ground, const imgproc::CameraParams& camera, const imgproc::Size& imageSize) {
    const Mat3 intrinsics = camera.K();
    const Mat3 rotation = camera.R;
    const Vec3 center = camera.t;

    constexpr int STEP = 8;
    const int halfTurn = static_cast<int>(std::floor(PI * scale));
    const auto clampToTwoTurns = [&](double coordinate) {
        return static_cast<float>(std::clamp(coordinate * scale, -4.0 * halfTurn, 4.0 * halfTurn));
    };  // A cylinder or a flat surface sends samples near its axis or horizon arbitrarily far
    const Mat3 pixelToRay = detail::mul(rotation, detail::inverse(intrinsics));
    std::vector<imgproc::PointF> landed;
    for(int y = 0; y < imageSize.height + STEP; y += STEP) {
        for(int x = 0; x < imageSize.width + STEP; x += STEP) {
            const Vec3 ray = detail::mul(
                pixelToRay, Vec3{static_cast<double>(std::min(x, imageSize.width - 1)), static_cast<double>(std::min(y, imageSize.height - 1)), 1.0});
            const auto point = surfacePoint(model, surfaceHit(ground, center, ray, ground.eye));
            if(point) landed.push_back({clampToTwoTurns(point->x), clampToTwoTurns(point->y)});
        }
    }
    DAI_CHECK_V(!landed.empty(), "A panorama input does not see the projection surface");
    const RectI grid = imgproc::boundingRect(landed.data(), landed.size());
    RectI roi{grid.x - STEP, grid.y - STEP, grid.width + 2 * STEP, grid.height + 2 * STEP};
    if(model == CameraModel::Cylindrical) {  // An angular surface repeats after one turn: a camera across the wrap already spans all of it
        roi = roi.intersect({-halfTurn, -halfTurn, 2 * halfTurn + 1, 2 * halfTurn + 1});
    }
    if(model == CameraModel::Equirectangular) {
        roi = roi.intersect({-halfTurn, 0, 2 * halfTurn + 1, halfTurn + 1});
    }
    if(model == CameraModel::Perspective) {
        roi = roi.intersect({-halfTurn, -halfTurn, 2 * halfTurn + 1, 2 * halfTurn + 1});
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

imgproc::Size FixedPanoramaCompositor::getCanvasSize() const {
    return getCanvas().size();
}

RectI FixedPanoramaCompositor::getCanvas() const {
    DAI_CHECK_V(prepared, "The fixed panorama compositor was not prepared yet");
    return canvas;
}

double FixedPanoramaCompositor::getWarperScale() const {
    DAI_CHECK_V(prepared, "The fixed panorama compositor was not prepared yet");
    return warperScale;
}

void FixedPanoramaCompositor::getSourceMask(size_t sourceIndex, const ImageView& dst) const {
    DAI_CHECK_V(prepared && sourceIndex < sources.size(), "The fixed panorama source {} is unavailable", sourceIndex);
    imgproc::setTo(dst, {0, 0, 0, 0});
    const auto& source = sources[sourceIndex];
    imgproc::copy(source.seamMask.view(), dst.roi({source.roi.x - canvas.x, source.roi.y - canvas.y, source.seamMask.width(), source.seamMask.height()}));
}

void FixedPanoramaCompositor::prepare(const std::vector<ConstImageView>& images, const std::vector<imgproc::CameraParams>& cameras, double registrationScale) {
    reset();
    DAI_CHECK_V(!images.empty(), "A fixed panorama needs at least one image");
    DAI_CHECK_V(images.size() == cameras.size(), "Got {} panorama images but {} registered cameras", images.size(), cameras.size());
    DAI_CHECK_V(registrationScale > 0.0, "The panorama registration scale must be positive, got {}", registrationScale);

    composeScale = 1.0;
    if(config.compositingResolution > 0.0) {
        composeScale = std::min(
            1.0, std::sqrt(config.compositingResolution * 1e6 / static_cast<double>(static_cast<long long>(images.front().width()) * images.front().height())));
    }
    const double composeWorkAspect = composeScale / registrationScale;

    std::vector<double> focals;
    focals.reserve(cameras.size());
    for(const auto& camera : cameras) focals.push_back(camera.focal);
    std::sort(focals.begin(), focals.end());
    const auto middle = focals.size() / 2;
    const double warpedImageScale = focals.size() % 2 == 0 ? 0.5 * (focals[middle - 1] + focals[middle]) : focals[middle];
    warperScale = warpedImageScale * composeWorkAspect;
    const auto warper = stitching::warpKind(config.cameraModel);

    sources.reserve(images.size());
    std::vector<FixedBlender::Source> blendSources(images.size());
    for(size_t i = 0; i < images.size(); ++i) {
        DAI_CHECK_V(!images[i].empty(), "Panorama input {} is empty", i);

        auto camera = cameras[i];
        camera.focal *= composeWorkAspect;
        camera.ppx *= composeWorkAspect;
        camera.ppy *= composeWorkAspect;

        Source source;
        source.inputSize = images[i].size();
        source.composeInputSize = {static_cast<int>(std::lrint(images[i].width() * composeScale)),
                                   static_cast<int>(std::lrint(images[i].height() * composeScale))};

        Image mapX;
        Image mapY;
        if(config.ground) {
            source.roi = buildGroundMaps(config.cameraModel, warperScale, *config.ground, camera, source.composeInputSize, mapX, mapY);
        } else {
            const auto K = detail::toMat3f(camera.K());
            const auto R = detail::toMat3f(camera.R);
            source.roi = imgproc::warpRoi(warper, static_cast<float>(warperScale), K, R, source.composeInputSize);
            requireRemapSize(source.composeInputSize, source.roi.width, source.roi.height);
            imgproc::buildMaps(warper, static_cast<float>(warperScale), K, R, source.composeInputSize, mapX, mapY);
        }

        auto& blendSource = blendSources[i];
        blendSource.tl = {source.roi.x, source.roi.y};
        const Image inputMask = stitching::filledImage(source.composeInputSize.width, source.composeInputSize.height, Elem::U8, 1, 255.0);
        const auto nearest = imgproc::GatherMap::fromFloat(mapX.view(), mapY.view(), source.composeInputSize, source.composeInputSize.width);
        blendSource.mask = Image(mapX.width(), mapX.height(), Elem::U8, 1);
        imgproc::gather(nearest.view(), inputMask.view(), blendSource.mask.view());
        blendSource.map = imgproc::FixedMap::fromFloat(mapX.view(), mapY.view());

        canvas = sources.empty() ? source.roi : canvas.unite(source.roi);
        sources.push_back(std::move(source));
    }
    DAI_CHECK_V(canvas.width > 0 && canvas.height > 0, "The registered panorama has an empty canvas");

    if(config.composition == Composition::BLENDED) {
        auto seamMasks = blender.prepareBlended(canvas,
                                                std::move(blendSources),
                                                composeInputs(images),
                                                stitching::seamMethod(config.seamFinder),
                                                config.seamEstimationResolution,
                                                imgproc::Border::Reflect);
        for(size_t i = 0; i < sources.size(); ++i) sources[i].seamMask = std::move(seamMasks[i]);
    } else {
        Image later = stitching::filledImage(canvas.width, canvas.height, Elem::U8, 1, 0.0);
        for(size_t i = sources.size(); i-- > 0;) {
            auto& blendSource = blendSources[i];
            const auto mask = blendSource.mask.view();
            const RectI placed{blendSource.tl.x - canvas.x, blendSource.tl.y - canvas.y, mask.width(), mask.height()};
            Image notLater(mask.width(), mask.height(), Elem::U8, 1);
            imgproc::bitwiseNot(later.view().roi(placed), notLater.view());
            blendSource.seamMask = Image(mask.width(), mask.height(), Elem::U8, 1);
            imgproc::bitwise(mask, notLater.view(), blendSource.seamMask.view(), imgproc::BitwiseOp::And);
            Image covered(mask.width(), mask.height(), Elem::U8, 1);
            imgproc::bitwise(later.view().roi(placed), mask, covered.view(), imgproc::BitwiseOp::Or);
            imgproc::copy(covered.view(), later.view().roi(placed));
        }
        blender.prepare(canvas, blendSources, 0, imgproc::Border::Reflect);
        for(size_t i = 0; i < sources.size(); ++i) sources[i].seamMask = std::move(blendSources[i].seamMask);
    }
    prepared = true;
}

std::vector<ConstImageView> FixedPanoramaCompositor::composeInputs(const std::vector<ConstImageView>& images) const {
    DAI_CHECK_V(images.size() == sources.size(), "Expected {} panorama images, got {}", sources.size(), images.size());

    for(size_t i = 0; i < sources.size(); ++i) {
        DAI_CHECK_V(images[i].size() == sources[i].inputSize,
                    "Panorama input {} changed its size from {}x{} to {}x{}",
                    i,
                    sources[i].inputSize.width,
                    sources[i].inputSize.height,
                    images[i].width(),
                    images[i].height());
    }
    return images;
}

void FixedPanoramaCompositor::compose(const std::vector<ConstImageView>& images, const ImageView& dst) {
    DAI_CHECK_V(prepared, "The fixed panorama compositor was not prepared yet");
    blender.blend(composeInputs(images), dst);
}

}  // namespace utilities
}  // namespace dai
