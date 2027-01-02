#include "PlanarStitcher.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "StitchingCompositing.hpp"
#include "depthai/utility/ImageManipImpl.hpp"
#include "imgproc/Region.hpp"
#include "imgproc/Runtime.hpp"
#include "pipeline/utilities/Alignment/AlignmentUtilities.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace utilities {

namespace {

using detail::Vec3;
using imgproc::Elem;
using imgproc::Image;
using imgproc::Mat3;

constexpr double PI = 3.1415926535897932384626433832795;
constexpr double PLANE_MAP_NS_PER_PIXEL = 80.0;
constexpr double PARALLEL_EPS = 1e-9;
constexpr double DEPTH_EPS = 1e-6;
constexpr int FOOTPRINT_SAMPLES_PER_EDGE = 64;
constexpr uint32_t MIN_VIEW_SIZE = 16;

double toCentimeters(double value, LengthUnit unit) {
    return value * static_cast<double>(getDistanceUnitScale(LengthUnit::CENTIMETER, unit));
}

Vec3 toVec(const Point3f& point) {
    return {point.x, point.y, point.z};
}

Mat3 rotationOf(const std::array<std::array<float, 4>, 4>& transform) {
    return Mat3({transform[0][0],
                 transform[0][1],
                 transform[0][2],
                 transform[1][0],
                 transform[1][1],
                 transform[1][2],
                 transform[2][0],
                 transform[2][1],
                 transform[2][2]});
}

Vec3 translationOf(const std::array<std::array<float, 4>, 4>& transform) {
    return {transform[0][3], transform[1][3], transform[2][3]};
}

Mat3 toMat3(const std::array<std::array<float, 3>, 3>& matrix) {
    return Mat3({matrix[0][0], matrix[0][1], matrix[0][2], matrix[1][0], matrix[1][1], matrix[1][2], matrix[2][0], matrix[2][1], matrix[2][2]});
}

Vec3 normalized(const Vec3& vector) {
    const double norm = detail::norm(vector);
    return norm > PARALLEL_EPS ? vector / norm : vector;
}

CameraBoardSocket getCommonOrigin(const std::vector<ImgTransformation>& transformations) {
    DAI_CHECK_V(!transformations.empty(), "Stitching in PLANAR_PROJECTION mode needs at least one input");
    for(size_t i = 0; i < transformations.size(); ++i) {
        DAI_CHECK_V(transformations[i].isValid(), "Input {} carries no valid transformation", i);
    }

    const auto origin = transformations.front().getExtrinsics().toCameraSocket;
    DAI_CHECK_V(origin != CameraBoardSocket::AUTO,
                "Stitching in PLANAR_PROJECTION mode needs calibrated inputs with a known origin camera socket, but input 0 has no origin");
    for(size_t i = 1; i < transformations.size(); ++i) {
        const auto inputOrigin = transformations[i].getExtrinsics().toCameraSocket;
        DAI_CHECK_V(inputOrigin == origin,
                    "Stitching in PLANAR_PROJECTION mode needs all inputs expressed relative to the same origin camera socket, but input 0 uses {} and "
                    "input {} uses {}",
                    toString(origin),
                    i,
                    toString(inputOrigin));
    }
    return origin;
}

}  // namespace

void PlanarStitcher::setConfig(const Config& config) {
    DAI_CHECK_V(config.plane.has_value(), "Stitching in PLANAR_PROJECTION mode needs a plane, set it with setPlane()");
    DAI_CHECK_V(detail::norm(toVec(config.plane->normal)) > PARALLEL_EPS, "The plane normal must not be a zero vector");
    DAI_CHECK_V(config.maxViewWidth > 0 && config.maxViewHeight > 0,
                "The maximum view size must not be empty, got {}x{} pixels",
                config.maxViewWidth,
                config.maxViewHeight);
    DAI_CHECK_V(config.maxViewWidth <= static_cast<uint32_t>(std::numeric_limits<int>::max())
                    && config.maxViewHeight <= static_cast<uint32_t>(std::numeric_limits<int>::max()),
                "The maximum view size must fit in a signed integer, got {}x{} pixels",
                config.maxViewWidth,
                config.maxViewHeight);
    DAI_CHECK_V(config.maxRange > 0.0f, "The maximum range must be positive, got {}", config.maxRange);
    DAI_CHECK_V(config.minIncidenceAngle >= 0.0f && config.minIncidenceAngle < 90.0f,
                "The minimum incidence angle must be within [0, 90) degrees, got {}",
                config.minIncidenceAngle);
    if(config.view.has_value()) {
        DAI_CHECK_V(config.view->width >= MIN_VIEW_SIZE && config.view->height >= MIN_VIEW_SIZE,
                    "The view is {}x{} pixels, which is too small",
                    config.view->width,
                    config.view->height);
        DAI_CHECK_V(config.view->width <= static_cast<size_t>(std::numeric_limits<int>::max())
                        && config.view->height <= static_cast<size_t>(std::numeric_limits<int>::max()),
                    "The view must fit in a signed integer, got {}x{} pixels",
                    config.view->width,
                    config.view->height);
        DAI_CHECK_V(config.view->intrinsics[0][0] > 0.0f && config.view->intrinsics[1][1] > 0.0f, "The view needs a positive focal length");
    }
    this->config = config;
    reset();
}

void PlanarStitcher::reset() {
    prepared = false;
    compositingPrepared = false;
    numInputs = 0;
    preparedTransformations.clear();
    sources.clear();
    blender = FixedBlender{};
}

bool PlanarStitcher::isPrepared() const {
    return prepared;
}

const Stitching::VirtualCamera& PlanarStitcher::getResolvedView() const {
    DAI_CHECK_V(prepared, "The planar projection was not prepared yet");
    return view;
}

CameraBoardSocket PlanarStitcher::getOrigin() const {
    DAI_CHECK_V(prepared, "The planar projection was not prepared yet");
    return origin;
}

void PlanarStitcher::prepare(const std::vector<ImgTransformation>& transformations) {
    reset();

    DAI_CHECK_V(config.plane.has_value(), "Stitching in PLANAR_PROJECTION mode needs a plane, set it with setPlane()");
    numInputs = transformations.size();
    origin = getCommonOrigin(transformations);
    std::vector<SourcePose> poses;
    poses.reserve(transformations.size());
    for(size_t i = 0; i < transformations.size(); ++i) {
        const auto& transformation = transformations[i];
        const auto pose = transformation.getExtrinsics().getTransformationMatrix(false, LengthUnit::CENTIMETER);
        poses.push_back({rotationOf(pose), translationOf(pose)});
    }

    planePoint = toCentimeters(1.0, config.plane->unit) * toVec(config.plane->point);
    planeNormal = normalized(toVec(config.plane->normal));
    DAI_CHECK_V(detail::norm(planeNormal) > 0.5, "The plane normal must not be a zero vector");

    double cameraSide = 0.0;  // Orient the normal towards the cameras so "in front of the plane" is defined
    for(size_t i = 0; i < poses.size(); ++i) {
        const double signedDistance = detail::dot(planeNormal, poses[i].center - planePoint);
        DAI_CHECK_V(std::abs(signedDistance) > PARALLEL_EPS, "Input {} camera center lies on the plane, so the plane cannot be projected onto", i);
        if(i == 0) {
            cameraSide = signedDistance;
        } else {
            DAI_CHECK_V(cameraSide * signedDistance > 0.0, "The input camera centers lie on opposite sides of the plane (inputs 0 and {})", i);
        }
    }
    if(cameraSide < 0.0) {
        planeNormal = -planeNormal;
    }

    view = config.view.value_or(computeView(transformations, poses));
    DAI_CHECK_V(view.width >= MIN_VIEW_SIZE && view.height >= MIN_VIEW_SIZE, "The view is {}x{} pixels, which is too small", view.width, view.height);

    const auto viewPoseScale = toCentimeters(1.0, view.unit);
    const Mat3 viewRotation = rotationOf(view.pose);
    const Vec3 viewCenter = viewPoseScale * translationOf(view.pose);
    const Mat3 viewIntrinsicsInv = detail::inverse(toMat3(view.intrinsics));

    const auto width = static_cast<int>(view.width);
    const auto height = static_cast<int>(view.height);
    const double maxRangeSquared = static_cast<double>(config.maxRange) * static_cast<double>(config.maxRange);
    const double minIncidenceSine = std::sin(static_cast<double>(config.minIncidenceAngle) * PI / 180.0);

    const double area = static_cast<double>(view.width) * view.height;
    const double seamScale = std::min(1.0, std::sqrt(stitching::SEAM_ESTIMATION_RESOLUTION * 1e6 / area));

    for(size_t i = 0; i < transformations.size(); ++i) {
        Image map = stitching::filledImage(width, height, Elem::F32, 2, -1.0);
        Image validity = stitching::filledImage(width, height, Elem::U8, 1, 0.0);
        const auto mapView = map.view();
        const auto validityView = validity.view();
        const auto sourceSize = transformations[i].getSize();
        const auto sourceWidth = sourceSize.first;
        const auto sourceHeight = sourceSize.second;

        ImgTransformation cachedTransformation = transformations[i];  // Mutable copy: prime the crop cache before the parallel read-only lookups
        cachedTransformation.getDstMaskPt(0, 0);
        const auto cameraMatrix = transformations[i].getIntrinsicMatrix();
        const auto model = transformations[i].getDistortionModel();
        const auto coefficients = transformations[i].getDistortionCoefficients();
        const Mat3 toCamera = poses[i].rotation.transposed();
        imgproc::parallelFor(height, PLANE_MAP_NS_PER_PIXEL * width * height, [&](int y) {
            auto* mapRow = mapView.row<float>(y);
            auto* validityRow = validityView.row<std::uint8_t>(y);
            for(int x = 0; x < width; ++x) {
                const Vec3 direction = detail::mul(viewRotation, detail::mul(viewIntrinsicsInv, Vec3{static_cast<double>(x), static_cast<double>(y), 1.0}));
                const double denominator = detail::dot(planeNormal, direction);
                if(std::abs(denominator) < PARALLEL_EPS) continue;
                const double distance = detail::dot(planeNormal, planePoint - viewCenter) / denominator;
                if(distance <= 0.0) continue;

                const Vec3 point = viewCenter + distance * direction;
                const Vec3 toPoint = point - poses[i].center;
                const double rangeSquared = detail::dot(toPoint, toPoint);
                if(rangeSquared > maxRangeSquared) continue;
                if(std::abs(detail::dot(planeNormal, toPoint)) < minIncidenceSine * std::sqrt(rangeSquared)) continue;

                const Vec3 inCamera = detail::mul(toCamera, toPoint);
                if(inCamera[2] <= DEPTH_EPS) continue;

                const auto distorted =
                    distortPoint({static_cast<float>(inCamera[0] / inCamera[2]), static_cast<float>(inCamera[1] / inCamera[2]), 1.0f}, model, coefficients);
                const auto pixel = matrix::matVecMul(cameraMatrix, distorted);
                const Point2f projected(pixel[0] / pixel[2], pixel[1] / pixel[2]);
                if(projected.x < 0.0f || projected.y < 0.0f || projected.x > static_cast<float>(sourceWidth) - 1.0f
                   || projected.y > static_cast<float>(sourceHeight) - 1.0f) {
                    continue;
                }
                if(!cachedTransformation.getDstMaskPt(static_cast<size_t>(projected.x), static_cast<size_t>(projected.y))) continue;

                mapRow[2 * x] = projected.x;
                mapRow[2 * x + 1] = projected.y;
                validityRow[x] = 255;
            }
        });

        const imgproc::RectI roi = imgproc::boundingRect(validityView);
        if(roi.empty()) continue;
        if(std::lround(roi.width * seamScale) <= 0 || std::lround(roi.height * seamScale) <= 0) continue;

        Source source;
        source.index = i;
        source.roi = roi;
        source.mask = stitching::cloneImage(validityView.roi(roi));
        source.imageSize = {static_cast<int>(sourceWidth), static_cast<int>(sourceHeight)};
        source.map = imgproc::FixedMap::fromFloat(mapView.roi(roi));
        sources.push_back(std::move(source));
    }

    DAI_CHECK_V(!sources.empty(),
                "None of the {} inputs sees the plane, check the plane definition, the extrinsics of the inputs and the range and incidence limits",
                transformations.size());

    preparedTransformations = transformations;
    prepared = true;
}

void PlanarStitcher::validateTransformations(const std::vector<ImgTransformation>& transformations) const {
    DAI_CHECK_V(prepared, "The planar projection was not prepared yet");
    DAI_CHECK_V(transformations.size() == numInputs,
                "The planar projection was prepared for {} inputs, but the current group has {}",
                numInputs,
                transformations.size());
    const auto currentOrigin = getCommonOrigin(transformations);
    DAI_CHECK_V(currentOrigin == origin,
                "The planar projection was prepared relative to origin {}, but the current group uses {}",
                toString(origin),
                toString(currentOrigin));
    for(size_t i = 0; i < transformations.size(); ++i) {
        DAI_CHECK_V(transformations[i].isEqualTransformation(preparedTransformations[i]),
                    "Input {} transformation changed after the planar projection was prepared",
                    i);
    }
}

Stitching::VirtualCamera PlanarStitcher::computeView(const std::vector<ImgTransformation>& transformations, const std::vector<SourcePose>& poses) const {
    Vec3 heading = Vec3{0, 0, 1} - detail::dot(planeNormal, Vec3{0, 0, 1}) * planeNormal;  // Projected reference optical axis points to the image top
    if(detail::norm(heading) < 1e-3) {
        heading = Vec3{1, 0, 0} - detail::dot(planeNormal, Vec3{1, 0, 0}) * planeNormal;
    }
    heading = normalized(heading);
    const Vec3 axisV = -heading;
    const Vec3 axisU = detail::cross(heading, planeNormal);

    double minU = std::numeric_limits<double>::max();
    double maxU = std::numeric_limits<double>::lowest();
    double minV = std::numeric_limits<double>::max();
    double maxV = std::numeric_limits<double>::lowest();
    uint32_t longestSide = 0;
    const double minIncidenceSine = std::sin(static_cast<double>(config.minIncidenceAngle) * PI / 180.0);

    for(size_t i = 0; i < transformations.size(); ++i) {
        const auto [width, height] = transformations[i].getSize();
        longestSide = std::max(longestSide, static_cast<uint32_t>(std::max(width, height)));

        std::vector<dai::Point2f> border;  // The border suffices: it bounds the footprint of a convex field of view
        border.reserve(static_cast<size_t>(4) * FOOTPRINT_SAMPLES_PER_EDGE);
        for(int sample = 0; sample < FOOTPRINT_SAMPLES_PER_EDGE; ++sample) {
            const float alpha = static_cast<float>(sample) / FOOTPRINT_SAMPLES_PER_EDGE;
            const auto x = alpha * static_cast<float>(width - 1);
            const auto y = alpha * static_cast<float>(height - 1);
            border.emplace_back(x, 0.0f);
            border.emplace_back(static_cast<float>(width - 1), y);
            border.emplace_back(static_cast<float>(width - 1) - x, static_cast<float>(height - 1));
            border.emplace_back(0.0f, static_cast<float>(height - 1) - y);
        }

        bool hasForwardIntersection = false;
        const auto toSource = impl::atPixelCenters(transformations[i].getMatrixInv());
        for(const auto& pixel : border) {
            const auto source = matrix::dehomogenizePoint3(matrix::matVecMul(toSource, {pixel.x, pixel.y, 1.0f}));
            const auto ray = pixelToRay({source[0], source[1]}, transformations[i]);
            const Vec3 direction = normalized(detail::mul(poses[i].rotation, Vec3{ray[0], ray[1], ray[2]}));
            const double denominator = detail::dot(planeNormal, direction);

            if(std::abs(denominator) < PARALLEL_EPS) continue;
            const double distance = detail::dot(planeNormal, planePoint - poses[i].center) / denominator;
            if(distance <= 0.0) continue;

            const Vec3 point = poses[i].center + std::min(distance, static_cast<double>(config.maxRange)) * direction;
            const Vec3 toPoint = point - poses[i].center;
            const double rangeSquared = detail::dot(toPoint, toPoint);
            if(std::abs(detail::dot(planeNormal, toPoint)) < minIncidenceSine * std::sqrt(rangeSquared)) continue;
            hasForwardIntersection = true;
            const Vec3 onPlane = point - detail::dot(planeNormal, point - planePoint) * planeNormal - planePoint;

            minU = std::min(minU, detail::dot(onPlane, axisU));
            maxU = std::max(maxU, detail::dot(onPlane, axisU));
            minV = std::min(minV, detail::dot(onPlane, axisV));
            maxV = std::max(maxV, detail::dot(onPlane, axisV));
        }
        DAI_CHECK_V(hasForwardIntersection, "Input {} has no forward-facing border rays that intersect the plane; check that the camera faces the plane", i);
    }

    const double extentU = std::max(maxU - minU, 1.0);
    const double extentV = std::max(maxV - minV, 1.0);
    const Vec3 center = planePoint + 0.5 * (minU + maxU) * axisU + 0.5 * (minV + maxV) * axisV;

    double width = longestSide;
    double height = width * extentV / extentU;
    if(height > width) {
        height = longestSide;
        width = height * extentU / extentV;
    }
    const double bound = std::min(config.maxViewWidth / width, config.maxViewHeight / height);
    if(bound < 1.0) {
        width *= bound;
        height *= bound;
    }

    Stitching::VirtualCamera resolved;
    resolved.width = std::max(MIN_VIEW_SIZE, static_cast<uint32_t>(std::lround(width)));
    resolved.height = std::max(MIN_VIEW_SIZE, static_cast<uint32_t>(std::lround(height)));
    resolved.unit = LengthUnit::CENTIMETER;

    const double distance = std::max(extentU, extentV);  // Any distance gives the same image if focal follows; placed like a real camera
    const double focal = resolved.width * distance / extentU;
    resolved.intrinsics = {
        {{static_cast<float>(focal), 0.0f, 0.5f * (resolved.width - 1)}, {0.0f, static_cast<float>(focal), 0.5f * (resolved.height - 1)}, {0.0f, 0.0f, 1.0f}}};

    const Vec3 position = center + distance * planeNormal;
    const Vec3 axisZ = -planeNormal;
    resolved.pose = {{{static_cast<float>(axisU[0]), static_cast<float>(axisV[0]), static_cast<float>(axisZ[0]), static_cast<float>(position[0])},
                      {static_cast<float>(axisU[1]), static_cast<float>(axisV[1]), static_cast<float>(axisZ[1]), static_cast<float>(position[1])},
                      {static_cast<float>(axisU[2]), static_cast<float>(axisV[2]), static_cast<float>(axisZ[2]), static_cast<float>(position[2])},
                      {0.0f, 0.0f, 0.0f, 1.0f}}};

    return resolved;
}

void PlanarStitcher::compose(const std::vector<imgproc::ConstImageView>& images, const imgproc::ImageView& dst) {
    DAI_CHECK_V(prepared, "The planar projection was not prepared yet");
    DAI_CHECK_V(images.size() == numInputs, "Expected {} images, got {}", numInputs, images.size());

    std::vector<imgproc::ConstImageView> sourceImages;
    sourceImages.reserve(sources.size());
    for(const auto& source : sources) {
        const auto& image = images[source.index];
        DAI_CHECK_V(image.size() == source.imageSize,
                    "Input {} changed its size from {}x{} to {}x{}",
                    source.index,
                    source.imageSize.width,
                    source.imageSize.height,
                    image.width(),
                    image.height());
        sourceImages.push_back(image);
    }
    if(!compositingPrepared) {
        std::vector<FixedBlender::Source> blendSources;
        for(auto& source : sources) {
            blendSources.push_back({{source.roi.x, source.roi.y}, std::move(source.mask), {}, {1.0, 1.0, 1.0, 1.0}, std::move(source.map)});
        }
        blender.prepareBlended({0, 0, static_cast<int>(view.width), static_cast<int>(view.height)},
                               std::move(blendSources),
                               sourceImages,
                               stitching::seamMethod(config.seamFinder),
                               stitching::SEAM_ESTIMATION_RESOLUTION,
                               imgproc::Border::Constant);
        compositingPrepared = true;
    }
    blender.blend(sourceImages, dst);
}

}  // namespace utilities
}  // namespace dai
