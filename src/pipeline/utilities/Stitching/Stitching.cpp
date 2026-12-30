#include "depthai/pipeline/node/Stitching.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Runtime.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/utilities/Stitching/FixedPanoramaCompositor.hpp"
#include "pipeline/utilities/Stitching/PanoramaRegistration.hpp"
#include "pipeline/utilities/Stitching/PlanarStitcher.hpp"
#include "pipeline/utilities/Stitching/StitchingCompositing.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/ImgFrameView.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace node {

using utilities::FixedPanoramaCompositor;
using utilities::PanoramaRegistration;
using utilities::PlanarStitcher;
namespace stitching = utilities::stitching;
using detail::Vec3;
using imgproc::CameraParams;
using imgproc::ConstImageView;
using imgproc::EstimateStatus;
using imgproc::Mat3;

namespace {

constexpr double PI = 3.1415926535897932384626433832795;

std::string statusToString(EstimateStatus status) {
    switch(status) {
        case EstimateStatus::Ok:
            return "OK";
        case EstimateStatus::NeedMoreImages:
            return "need more images, too few overlapping features";
        case EstimateStatus::HomographyFailed:
            return "homography estimation failed";
        case EstimateStatus::AdjustFailed:
            return "camera parameters adjustment failed";
    }
    return "unknown error";
}

ConstImageView decodeInput(const ImgFrame& frame, imgproc::Image& scratch, imgproc::Image& wide) {
    using Type = ImgFrame::Type;
    using imgproc::Elem;
    const auto type = frame.getType();
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    if(utility::isNativeFrameView(type)) {
        const auto native = imgproc::alignedView(imgproc::planeView(frame, 0), wide);
        if(native.elem() == Elem::U8) return native;
        const auto dst = imgproc::ensureImage(scratch, width, height, Elem::U8, native.channels());
        imgproc::convertScale(native, dst);
        return dst;
    }
    if(utility::framePixelsSupported(type, utility::FramePixels::Bgr)) return utility::framePixels(frame, utility::FramePixels::Bgr, scratch);
    const auto dst = imgproc::ensureImage(scratch, width, height, Elem::U8, 3);
    if(type == Type::RGBF16F16F16i) {
        imgproc::convertScale(imgproc::alignedView(imgproc::planeView(frame, 0), wide), dst, 1.0, 0.0, imgproc::ChannelSwap::Reverse);
        return dst;
    }
    if(type == Type::RGBF16F16F16p || type == Type::BGRF16F16F16p) {
        const auto planes = imgproc::planes(frame);
        const int first = type == Type::RGBF16F16F16p ? 2 : 0;
        const auto merged = imgproc::ensureImage(wide, width, height, Elem::F16, 3);
        imgproc::merge({planes.view[first], planes.view[1], planes.view[2 - first]}, merged);
        imgproc::convertScale(merged, dst);
        return dst;
    }
    throw std::runtime_error("Stitching cannot read input frames of type " + std::to_string(static_cast<int>(type)));
}

bool isUndistorted(const ImgTransformation& transformation) {
    const auto coefficients = transformation.getDistortionCoefficients();
    return std::all_of(coefficients.begin(), coefficients.end(), [](float coefficient) {
        return std::isfinite(coefficient) && std::abs(coefficient) <= matrix::MATRIX_EQ_EPSILON;
    });
}

Vec3 meanCameraYAxis(const std::vector<CameraParams>& cameras) {
    DAI_CHECK_V(!cameras.empty(), "Calibrated panorama needs at least one camera to determine its mean Y axis");
    Vec3 meanYAxis{0.0, 0.0, 0.0};
    for(const auto& camera : cameras) meanYAxis += Vec3{camera.R(0, 1), camera.R(1, 1), camera.R(2, 1)};
    return meanYAxis / static_cast<double>(cameras.size());
}

Mat3 alignCamerasToYAxis(std::vector<CameraParams>& cameras,
                         Vec3 yAxis) {  // Returns the rotation from the input camera frame to the panorama frame
    constexpr double AXIS_EPSILON = 1e-6;
    const double norm = detail::norm(yAxis);
    DAI_CHECK_V(norm > AXIS_EPSILON, "Calibrated panorama camera Y axes have no well-defined mean direction");
    yAxis /= norm;

    const Vec3 panoramaYAxis{0.0, 1.0, 0.0};
    const Vec3 cross = detail::cross(yAxis, panoramaYAxis);
    const double sineSquared = detail::dot(cross, cross);
    const double cosine = detail::dot(yAxis, panoramaYAxis);

    Mat3 alignment = Mat3::identity();
    if(sineSquared > AXIS_EPSILON * AXIS_EPSILON) {
        const Mat3 crossMatrix({0.0, -cross[2], cross[1], cross[2], 0.0, -cross[0], -cross[1], cross[0], 0.0});
        const Mat3 square = crossMatrix * crossMatrix;
        const double scale = (1.0 - cosine) / sineSquared;
        for(int r = 0; r < 3; ++r)
            for(int c = 0; c < 3; ++c) alignment(r, c) = alignment(r, c) + (square(r, c) * scale + crossMatrix(r, c) * 1.0);
    } else if(cosine < 0.0) {
        alignment = Mat3({1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0});
    }

    for(auto& camera : cameras) {
        camera.R = detail::toFloat(alignment * camera.R);
        camera.t = detail::gemm(alignment, camera.t);
    }
    return alignment;
}

Vec3 meanCameraCenter(const std::vector<CameraParams>& cameras) {
    Vec3 center{0.0, 0.0, 0.0};
    for(const auto& camera : cameras) center += camera.t;
    return center / static_cast<double>(cameras.size());
}

std::pair<Mat3, std::optional<FixedPanoramaCompositor::Ground>> alignCalibratedPanorama(
    std::vector<CameraParams>& cameras,  // With a plane the panorama is levelled with it and projected onto it
    const StitchingProperties& properties) {
    using detail::dot;
    if(!properties.plane) {
        if(properties.cameraModel != CameraModel::Cylindrical) return {Mat3::identity(), std::nullopt};
        return {alignCamerasToYAxis(cameras, meanCameraYAxis(cameras)), std::nullopt};
    }
    const auto& plane = *properties.plane;
    const Vec3 point = getDistanceUnitScale(LengthUnit::CENTIMETER, plane.unit) * Vec3{plane.point.x, plane.point.y, plane.point.z};
    Vec3 up = detail::normalize(Vec3{plane.normal.x, plane.normal.y, plane.normal.z});
    const Vec3 eye = meanCameraCenter(cameras);
    if(dot(up, eye - point) < 0.0) up = -up;
    DAI_CHECK_V(dot(up, eye - point) > 0.0, "The panorama ground plane must lie below the cameras");
    for(size_t i = 0; i < cameras.size(); ++i) {
        const Vec3 center = cameras[i].t;
        DAI_CHECK_V(dot(up, center - point) > 0.0,
                    "Calibrated panorama input {} is not on the same side of the ground plane as the mean camera center, check the plane of setPlane()",
                    i);
        const Vec3 offset = center - eye;
        DAI_CHECK_V(detail::norm(offset - dot(offset, up) * up) < static_cast<double>(properties.maxRange),
                    "The panorama wall at {} cm, see setMaxRange(), must be farther from the mean camera center than every camera",
                    properties.maxRange);
    }
    const auto alignment = alignCamerasToYAxis(cameras, -up);  // The panorama Y axis is the ground's downward normal
    return {alignment,
            FixedPanoramaCompositor::Ground{detail::mul(alignment, point), detail::mul(alignment, up), properties.maxRange, detail::mul(alignment, eye)}};
}

std::array<std::array<float, 4>, 4> toPose(const Mat3& rotation, const Vec3& center) {  // rotation: camera to reference directions
    std::array<std::array<float, 3>, 3> rotation32{};
    for(int r = 0; r < 3; ++r)
        for(int c = 0; c < 3; ++c) rotation32[r][c] = static_cast<float>(rotation(r, c));
    const Point3f translation(static_cast<float>(center[0]), static_cast<float>(center[1]), static_cast<float>(center[2]));
    return matrix::createTransformationMatrix(rotation32, translation);
}

Extrinsics toExtrinsics(const std::array<std::array<float, 4>, 4>& pose, CameraBoardSocket toCameraSocket, const std::string& toDeviceId) {
    Extrinsics extrinsics(pose, toCameraSocket, LengthUnit::CENTIMETER);
    extrinsics.toDeviceId = toDeviceId;
    return extrinsics;
}

Extrinsics calibratedPanoramaExtrinsics(const std::vector<CameraParams>& cameras, const Mat3& alignment, const Extrinsics& destination) {
    return toExtrinsics(
        toPose(alignment.transposed(), detail::mul(alignment.transposed(), meanCameraCenter(cameras))), destination.toCameraSocket, destination.toDeviceId);
}

Extrinsics estimatedPanoramaExtrinsics(const CameraParams& referenceCamera, const ImgTransformation& referenceInput) {
    const Mat3 cameraToPanorama = referenceCamera.R;
    const auto panoramaToCamera = toPose(cameraToPanorama.transposed(), Vec3{0.0, 0.0, 0.0});

    const auto inputExtrinsics = referenceInput.getExtrinsics();
    if(!referenceInput.isValid() || !inputExtrinsics.hasValidRotationMatrix()) {
        return toExtrinsics(panoramaToCamera, CameraBoardSocket::AUTO, "");
    }
    const auto cameraToDestination = inputExtrinsics.getTransformationMatrix(false, LengthUnit::CENTIMETER);
    return toExtrinsics(matrix::matMul(cameraToDestination, panoramaToCamera), inputExtrinsics.toCameraSocket, inputExtrinsics.toDeviceId);
}

ImgTransformation panoramaTransformation(const imgproc::RectI& canvas, double scale, CameraModel model, const Extrinsics& extrinsics) {
    const double offsetY = model == CameraModel::Equirectangular ? scale * PI / 2.0 : 0.0;  // OpenCV spherical: polar angle from -Y; equirect: from XZ plane
    const auto focal = static_cast<float>(scale);
    const auto cx = static_cast<float>(-canvas.x);
    const auto cy = static_cast<float>(offsetY - canvas.y);
    const std::array<std::array<float, 3>, 3> intrinsics = {{{focal, 0.0f, cx}, {0.0f, focal, cy}, {0.0f, 0.0f, 1.0f}}};
    return {static_cast<size_t>(canvas.width), static_cast<size_t>(canvas.height), intrinsics, model, {}, extrinsics};
}

std::shared_ptr<ImgFrame> outputFrame(int width, int height, ImgFrame::Type type) {
    auto frame = std::make_shared<ImgFrame>();
    imgproc::prepareOutput(*frame, type, width, height);
    return frame;
}

}  // namespace

class Stitching::Impl {
   public:
    struct RegistrationCandidate {
        RegistrationCandidate(double score, std::vector<CameraParams> cameras) : score(score), cameras(std::move(cameras)) {
            for(const auto& camera : this->cameras) {
                geometryKey.insert(geometryKey.end(), {camera.focal, camera.aspect, camera.ppx, camera.ppy});
                geometryKey.insert(geometryKey.end(), camera.R.values().begin(), camera.R.values().end());
                geometryKey.insert(geometryKey.end(), camera.t.begin(), camera.t.end());
            }
        }

        bool isBetterThan(const RegistrationCandidate& other) const {
            if(score != other.score) return score > other.score;
            return std::lexicographical_compare(geometryKey.begin(), geometryKey.end(), other.geometryKey.begin(), other.geometryKey.end());
        }

        double score;
        std::vector<CameraParams> cameras;
        std::vector<double> geometryKey;  // Tie-breaker: picks one geometry deterministically when scores are equal
    };

    std::optional<PanoramaRegistration> stitcher;
    std::optional<RegistrationCandidate> bestCandidate;
    uint32_t candidatesEvaluated = 0;
    bool registrationWarningEmitted = false;
    bool transformFixed = false;
    FixedPanoramaCompositor fixedPanorama;
    std::vector<ImgTransformation> fixedPanoramaTransformations;
    ImgTransformation fixedPanoramaView;  // Virtual camera of the fixedPanorama output; set when the composition is prepared
    PlanarStitcher planar;
    std::vector<imgproc::Image> decoded, decodedWide;

    struct PanoramaGeometry {
        imgproc::RectI canvas;  // In warper coordinates; its top-left is panorama pixel (0, 0)
        double scale = 0.0;     // Radius of the projection surface in pixels
    };

    void invalidate() {
        stitcher.reset();
        bestCandidate.reset();
        candidatesEvaluated = 0;
        registrationWarningEmitted = false;
        transformFixed = false;
        fixedPanorama.reset();
        fixedPanoramaTransformations.clear();
        planar.reset();
    }

    void configurePlanar(const StitchingProperties& properties) {
        PlanarStitcher::Config config;
        config.plane = properties.plane;
        config.view = properties.view;
        config.maxViewWidth = properties.maxViewWidth;
        config.maxViewHeight = properties.maxViewHeight;
        config.maxRange = properties.maxRange;
        config.minIncidenceAngle = properties.minIncidenceAngle;
        config.seamFinder = properties.seamFinder;
        planar.setConfig(config);
    }

    ImgTransformation viewTransformation() const {
        const auto& resolved = planar.getResolvedView();
        Extrinsics extrinsics;
        extrinsics.setTransformationMatrix(resolved.pose, resolved.unit);
        extrinsics.toCameraSocket = planar.getOrigin();
        return {resolved.width, resolved.height, resolved.intrinsics, dai::CameraModel::Perspective, {}, extrinsics};
    }

    void createPanoramaStitcher(const imgproc::Size& panoSizeHint, const StitchingProperties& properties) {
        PanoramaRegistration::Config config;
        config.warper = stitching::warpKind(properties.cameraModel);
        config.seam = stitching::seamMethod(properties.seamFinder);
        config.bands = stitching::blenderBands(panoSizeHint);
        config.panoConfidenceThreshold = properties.panoConfidenceThreshold;
        config.waveCorrection = properties.cameraModel == CameraModel::Equirectangular || properties.cameraModel == CameraModel::Cylindrical;
        stitcher.emplace(config);
    }

    void validateInputCalibrationOrigins(const std::vector<ImgTransformation>& transformations) const {
        DAI_CHECK_V(!transformations.empty(), "Calibrated panorama stitching needs at least one input transformation");
        DAI_CHECK_V(transformations.front().isValid(), "Calibrated panorama input 0 carries no valid image transformation");

        const auto firstExtrinsics = transformations.front().getExtrinsics();
        DAI_CHECK_V(!firstExtrinsics.toDeviceId.empty(), "Calibrated panorama stitching needs a destination device ID, but input 0 has none");
        DAI_CHECK_V(firstExtrinsics.toCameraSocket != CameraBoardSocket::AUTO,
                    "Calibrated panorama stitching needs a concrete destination camera socket, but input 0 uses AUTO");

        for(size_t i = 0; i < transformations.size(); ++i) {
            const auto& transformation = transformations[i];
            DAI_CHECK_V(transformation.isValid(), "Calibrated panorama input {} carries no valid image transformation", i);

            const auto extrinsics = transformation.getExtrinsics();
            DAI_CHECK_V(extrinsics.toDeviceId == firstExtrinsics.toDeviceId && extrinsics.toCameraSocket == firstExtrinsics.toCameraSocket,
                        "Calibrated panorama inputs must share one destination coordinate system, but input 0 uses {}/{} and input {} uses {}/{}",
                        firstExtrinsics.toDeviceId,
                        toString(firstExtrinsics.toCameraSocket),
                        i,
                        extrinsics.toDeviceId,
                        toString(extrinsics.toCameraSocket));
        }
    }

    std::vector<CameraParams> camerasFromInputCalibration(const std::vector<ImgTransformation>& transformations) const {
        validateInputCalibrationOrigins(transformations);

        std::vector<CameraParams> cameras;
        cameras.reserve(transformations.size());
        for(size_t i = 0; i < transformations.size(); ++i) {
            const auto& transformation = transformations[i];
            DAI_CHECK_V(isUndistorted(transformation), "Calibrated panorama input {} is distorted; request an undistorted camera output", i);
            const auto extrinsics = transformation.getExtrinsics();
            matrix::validateRotationMatrix3x3(extrinsics.rotationMatrix);

            const auto intrinsics = transformation.getIntrinsicMatrix();
            const float fx = intrinsics[0][0];
            const float fy = intrinsics[1][1];
            const float ppx = intrinsics[0][2];
            const float ppy = intrinsics[1][2];
            DAI_CHECK_V(std::isfinite(fx) && std::isfinite(fy) && std::isfinite(ppx) && std::isfinite(ppy) && fx > 0.0f && fy > 0.0f,
                        "Calibrated panorama input {} carries invalid intrinsics",
                        i);

            CameraParams camera;
            camera.focal = fx;
            camera.aspect = fy / fx;
            camera.ppx = ppx;
            camera.ppy = ppy;
            for(int row = 0; row < 3; ++row) {
                for(int column = 0; column < 3; ++column) camera.R(row, column) = extrinsics.rotationMatrix[row][column];
            }
            const auto center = extrinsics.getTranslationVector(false, LengthUnit::CENTIMETER);
            camera.t = {center[0], center[1], center[2]};
            cameras.push_back(std::move(camera));
        }
        return cameras;
    }

    void validatePreparedInputCalibration(const std::vector<ImgTransformation>& transformations, bool usesPositions) const {
        constexpr float POSITION_TOLERANCE = 1e-2f;  // Centimeters; calibration updates move a camera by far more
        validateInputCalibrationOrigins(transformations);
        DAI_CHECK_V(transformations.size() == fixedPanoramaTransformations.size(),
                    "Calibrated panorama was prepared for {} inputs, but the current group has {}",
                    fixedPanoramaTransformations.size(),
                    transformations.size());
        for(size_t i = 0; i < transformations.size(); ++i) {
            const auto currentExtrinsics = transformations[i].getExtrinsics();
            const auto preparedExtrinsics = fixedPanoramaTransformations[i].getExtrinsics();
            bool samePosition = true;
            if(usesPositions) {
                const auto current = currentExtrinsics.getTranslationVector(false, LengthUnit::CENTIMETER);
                const auto preparedPosition = preparedExtrinsics.getTranslationVector(false, LengthUnit::CENTIMETER);
                for(size_t axis = 0; axis < current.size(); ++axis) {
                    samePosition = samePosition && std::abs(current[axis] - preparedPosition[axis]) <= POSITION_TOLERANCE;
                }
            }
            DAI_CHECK_V(isUndistorted(transformations[i])
                            && matrix::mateq(transformations[i].getIntrinsicMatrix(), fixedPanoramaTransformations[i].getIntrinsicMatrix())
                            && matrix::mateq(currentExtrinsics.rotationMatrix, preparedExtrinsics.rotationMatrix) && samePosition
                            && transformations[i].getSize() == fixedPanoramaTransformations[i].getSize(),
                        "Calibrated panorama input {} became distorted or changed its intrinsics, pose, or size after preparation",
                        i);
        }
    }

    void prepareFixedPanorama(const std::vector<ConstImageView>& images,
                              const std::vector<CameraParams>& cameras,
                              double registrationScale,
                              FixedPanoramaCompositor::Composition composition,
                              const StitchingProperties& properties,
                              const Extrinsics& extrinsics,
                              const std::optional<FixedPanoramaCompositor::Ground>& ground = std::nullopt) {
        FixedPanoramaCompositor::Config config;
        config.cameraModel = properties.cameraModel;
        config.seamFinder = properties.seamFinder;
        config.compositingResolution = stitching::COMPOSITING_RESOLUTION;
        config.seamEstimationResolution = stitching::SEAM_ESTIMATION_RESOLUTION;
        config.composition = composition;
        config.ground = ground;
        fixedPanorama.setConfig(config);
        fixedPanorama.prepare(images, cameras, registrationScale);
        fixedPanoramaView = panoramaTransformation(fixedPanorama.getCanvas(), fixedPanorama.getWarperScale(), properties.cameraModel, extrinsics);
    }

    const PanoramaRegistration& registration() const {
        DAI_CHECK_V(stitcher.has_value(), "Stitching has no panorama registration");
        return *stitcher;
    }

    void prepareEstimatedPanorama(const std::vector<ConstImageView>& images, const StitchingProperties& properties, const ImgTransformation& referenceInput) {
        const auto& estimated = registration();
        const auto& cameras = estimated.cameras();
        prepareFixedPanorama(images,
                             cameras,
                             estimated.workScale(),
                             FixedPanoramaCompositor::Composition::BLENDED,
                             properties,
                             estimatedPanoramaExtrinsics(cameras.front(), referenceInput));
    }

    PanoramaGeometry panoramaGeometry(const std::vector<ConstImageView>& images,  // Derived as cv::Stitcher and FixedPanoramaCompositor do
                                      const std::vector<CameraParams>& cameras,
                                      double registrationScale,
                                      const StitchingProperties& properties,
                                      const std::optional<FixedPanoramaCompositor::Ground>& ground) const {
        DAI_CHECK_V(cameras.size() == images.size(), "Stitching camera and image counts differ");

        std::vector<double> focals;
        focals.reserve(cameras.size());
        for(const auto& camera : cameras) focals.push_back(camera.focal);
        std::sort(focals.begin(), focals.end());
        const auto middle = focals.size() / 2;
        const double warpedImageScale = focals.size() % 2 == 0 ? 0.5 * (focals[middle - 1] + focals[middle]) : focals[middle];

        double composeScale = 1.0;
        if(stitching::COMPOSITING_RESOLUTION > 0.0) {
            composeScale = std::min(1.0,
                                    std::sqrt(stitching::COMPOSITING_RESOLUTION * 1e6
                                              / static_cast<double>(static_cast<long long>(images.front().width()) * images.front().height())));
        }
        const double composeWorkAspect = composeScale / registrationScale;
        PanoramaGeometry geometry;
        geometry.scale = warpedImageScale * composeWorkAspect;
        const auto warper = stitching::warpKind(properties.cameraModel);

        for(size_t i = 0; i < images.size(); ++i) {
            auto camera = cameras[i];
            camera.focal *= composeWorkAspect;
            camera.ppx *= composeWorkAspect;
            camera.ppy *= composeWorkAspect;
            const imgproc::Size imageSize{static_cast<int>(std::lrint(images[i].width() * composeScale)),
                                          static_cast<int>(std::lrint(images[i].height() * composeScale))};
            const auto roi =
                ground ? FixedPanoramaCompositor::groundRoi(properties.cameraModel, geometry.scale, *ground, camera, imageSize)
                       : imgproc::warpRoi(warper, static_cast<float>(geometry.scale), detail::toMat3f(camera.K()), detail::toMat3f(camera.R), imageSize);
            geometry.canvas = i == 0 ? roi : geometry.canvas.unite(roi);
        }
        return geometry;
    }

    PanoramaGeometry estimatedPanoramaGeometry(const std::vector<ConstImageView>& images, const StitchingProperties& properties) const {
        const auto& estimated = registration();
        return panoramaGeometry(images, estimated.cameras(), estimated.workScale(), properties, std::nullopt);
    }

    bool panoramaFits(const imgproc::Size& size, const StitchingProperties& properties) const {
        return size.width > 0 && size.height > 0 && static_cast<uint32_t>(size.width) <= properties.maxPanoramaWidth
               && static_cast<uint32_t>(size.height) <= properties.maxPanoramaHeight;
    }
};

void Stitching::initializeHostState() {
    impl = std::make_shared<Impl>();
}

void Stitching::run() {
    DAI_CHECK_V(impl != nullptr, "Stitching host state was not initialized");
    DAI_CHECK_V(!inputNames.empty(), "Stitching node was not built, call build() with the sources to stitch");
    auto& logger = pimpl->logger;
    bool modeLogged = false;
    std::uint64_t rngState = 0xffffffffu;
    std::vector<std::pair<size_t, Node::Output*>> sourceMaskOutputs;
    for(auto& entry : outSourceMasks) {
        auto& output = entry.second;
        if(output.getConnections().empty() && output.getQueueConnections().empty()) continue;
        const auto input = std::find(inputNames.begin(), inputNames.end(), output.getName());
        DAI_CHECK_V(input != inputNames.end(), "Stitching source mask key {} is not an input", output.getName());
        sourceMaskOutputs.emplace_back(std::distance(inputNames.begin(), input), &output);
    }

    while(mainLoop()) {
        std::shared_ptr<MessageGroup> group = nullptr;
        {
            auto blockEvent = this->inputBlockEvent();
            group = inSync.get<MessageGroup>();
        }
        if(group == nullptr) continue;

        bool invalidateState = false;
        StitchingProperties currentProperties;
        {
            std::lock_guard<std::mutex> lock(hostPropertiesMutex);
            invalidateState = hostStateInvalidated.exchange(false, std::memory_order_acq_rel);
            currentProperties = properties;
        }
        if(invalidateState) {
            impl->invalidate();
        }
        DAI_CHECK_V(sourceMaskOutputs.empty() || (currentProperties.mode == Mode::PANORAMA && currentProperties.useInputCalibration),
                    "Stitching source masks require calibrated PANORAMA mode");
        if(!modeLogged && logger && currentProperties.mode == Mode::PANORAMA) {
            if(currentProperties.useInputCalibration) {
                if(currentProperties.plane) {
                    logger->info(
                        "Panorama stitching using input calibration, projected onto the ground plane of setPlane() with the wall "
                        "{} cm away, see setMaxRange()",
                        currentProperties.maxRange);
                } else {
                    logger->info("Panorama stitching using input calibration and coincident camera centers");
                }
            } else if(currentProperties.continuous) {
                logger->info("Panorama stitching running in continuous estimation mode");
            } else {
                logger->info("Panorama stitching running in best-of-{} mode; waiting for {} valid candidates before emitting panoramas",
                             currentProperties.estimationFrames,
                             currentProperties.estimationFrames);
            }
            modeLogged = true;
        }

        std::vector<std::shared_ptr<ImgFrame>> frames;
        std::vector<ImgTransformation> transformations;
        std::shared_ptr<ImgFrame> first;
        double pixels = 0.0;
        frames.reserve(inputNames.size());
        transformations.reserve(inputNames.size());
        for(const auto& name : inputNames) {
            const auto entry = group->group.find(name);
            DAI_CHECK_V(entry != group->group.end(), "Stitching input {} is missing from the synchronized group", name);
            auto frame = std::dynamic_pointer_cast<ImgFrame>(entry->second);
            DAI_CHECK_V(frame != nullptr, "Stitching input {} did not receive an ImgFrame", name);
            if(first == nullptr) first = frame;
            frames.push_back(frame);
            transformations.push_back(frame->getTransformation());
            pixels += static_cast<double>(frame->getWidth()) * frame->getHeight();
        }
        std::vector<ConstImageView> images(frames.size());
        impl->decoded.resize(frames.size());
        impl->decodedWide.resize(frames.size());
        try {
            constexpr double decodeNsPerPixel = 0.25;
            imgproc::parallelFor(static_cast<int>(frames.size()), decodeNsPerPixel * pixels, [&](int i) {
                images[i] = decodeInput(*frames[i], impl->decoded[i], impl->decodedWide[i]);
            });
        } catch(const std::exception& e) {
            if(logger) logger->warn("Stitching cannot read the input group: {}", e.what());
            continue;
        }

        if(currentProperties.mode == Mode::PLANAR_PROJECTION) {
            if(!impl->planar.isPrepared()) {
                impl->configurePlanar(currentProperties);  // Outside the try: configuration failures are fatal
            }
            std::shared_ptr<ImgFrame> stitched;
            try {
                if(!impl->planar.isPrepared()) {
                    impl->planar.prepare(transformations);
                    const auto& resolved = impl->planar.getResolvedView();
                    if(logger) {
                        logger->info("Planar projection rendering {}x{} pixels relative to origin {}",
                                     resolved.width,
                                     resolved.height,
                                     toString(impl->planar.getOrigin()));
                    }
                } else {
                    impl->planar.validateTransformations(transformations);
                }
                const auto& resolved = impl->planar.getResolvedView();
                stitched = outputFrame(static_cast<int>(resolved.width), static_cast<int>(resolved.height), ImgFrame::Type::BGR888i);
                impl->planar.compose(images, imgproc::planeView(*stitched, 0));
            } catch(const std::exception& e) {
                if(logger) logger->warn("Planar projection rejected the current input group: {}", e.what());
                impl->planar.reset();
                continue;
            }

            stitched->setBufferMetadataFrom(first);
            stitched->setTransformation(impl->viewTransformation());
            out.send(stitched);
            continue;
        }

        if(currentProperties.useInputCalibration) {
            std::shared_ptr<ImgFrame> stitched;
            try {
                if(!impl->fixedPanorama.isPrepared()) {
                    auto cameras = impl->camerasFromInputCalibration(transformations);
                    const auto [alignment, ground] = alignCalibratedPanorama(cameras, currentProperties);
                    const auto geometry = impl->panoramaGeometry(images, cameras, 1.0, currentProperties, ground);
                    if(!impl->panoramaFits(geometry.canvas.size(), currentProperties)) {
                        if(logger) {
                            logger->debug("Stitching rejected a {}x{} calibrated panorama exceeding the configured {}x{} maximum",
                                          geometry.canvas.width,
                                          geometry.canvas.height,
                                          currentProperties.maxPanoramaWidth,
                                          currentProperties.maxPanoramaHeight);
                        }
                        continue;
                    }
                    const auto composition = currentProperties.seamFinder == SeamFinder::NONE ? FixedPanoramaCompositor::Composition::DIRECT
                                                                                              : FixedPanoramaCompositor::Composition::BLENDED;
                    impl->prepareFixedPanorama(images,
                                               cameras,
                                               1.0,
                                               composition,
                                               currentProperties,
                                               calibratedPanoramaExtrinsics(cameras, alignment, transformations.front().getExtrinsics()),
                                               ground);
                    impl->fixedPanoramaTransformations = transformations;
                    const auto canvas = impl->fixedPanorama.getCanvasSize();
                    for(const auto& output : sourceMaskOutputs) {
                        auto mask = outputFrame(canvas.width, canvas.height, ImgFrame::Type::GRAY8);
                        impl->fixedPanorama.getSourceMask(output.first, imgproc::planeView(*mask, 0));
                        mask->setBufferMetadataFrom(first);
                        mask->setTransformation(impl->fixedPanoramaView);
                        auto blockEvent = outputBlockEvent();
                        output.second->send(mask);
                    }
                    if(logger) {
                        const auto* compositionName = composition == FixedPanoramaCompositor::Composition::DIRECT ? "direct" : "blended";
                        logger->info("Calibrated panorama composition fixed at {}x{}; reusing warp maps with {} composition",
                                     canvas.width,
                                     canvas.height,
                                     compositionName);
                    }
                } else {
                    impl->validatePreparedInputCalibration(transformations, currentProperties.plane.has_value());
                }
                const auto canvas = impl->fixedPanorama.getCanvasSize();
                stitched = outputFrame(canvas.width, canvas.height, ImgFrame::Type::BGR888i);
                impl->fixedPanorama.compose(images, imgproc::planeView(*stitched, 0));
            } catch(const std::exception& e) {
                if(logger) logger->warn("Calibrated panorama stitching rejected the current input group: {}", e.what());
                impl->fixedPanorama.reset();
                impl->fixedPanoramaTransformations.clear();
                continue;
            }

            stitched->setBufferMetadataFrom(first);
            stitched->setTransformation(impl->fixedPanoramaView);
            out.send(stitched);
            continue;
        }

        if(!impl->stitcher) {
            impl->createPanoramaStitcher({images.front().width() * static_cast<int>(images.size()), images.front().height()}, currentProperties);
        }

        std::shared_ptr<ImgFrame> stitched;
        ImgTransformation view;
        EstimateStatus status = EstimateStatus::Ok;
        bool usedAllInputs = true;
        const auto recordRegistrationFailure = [&](const std::string& reason) {
            if(logger && !impl->registrationWarningEmitted) {
                impl->registrationWarningEmitted = true;
                logger->warn(
                    "Panorama stitching could not register all inputs from image content (reason: {}). Ensure neighboring views overlap and contain distinct "
                    "visual features. For calibrated fixed cameras, request undistorted outputs and call setUseInputCalibration(true).",
                    reason);
            }
        };
        const auto composeFixedPanorama = [&]() {
            const auto canvas = impl->fixedPanorama.getCanvasSize();
            stitched = outputFrame(canvas.width, canvas.height, ImgFrame::Type::BGR888i);
            impl->fixedPanorama.compose(images, imgproc::planeView(*stitched, 0));
            view = impl->fixedPanoramaView;
        };
        const auto composePanorama = [&](const std::vector<ConstImageView>& contributing, size_t referenceInput) -> std::optional<EstimateStatus> {
            const auto geometry = impl->estimatedPanoramaGeometry(contributing, currentProperties);
            if(!impl->panoramaFits(geometry.canvas.size(), currentProperties)) {
                if(logger) {
                    logger->debug("Stitching rejected a {}x{} panorama exceeding the configured {}x{} maximum",
                                  geometry.canvas.width,
                                  geometry.canvas.height,
                                  currentProperties.maxPanoramaWidth,
                                  currentProperties.maxPanoramaHeight);
                }
                return std::nullopt;
            }
            view = panoramaTransformation(geometry.canvas,
                                          geometry.scale,
                                          currentProperties.cameraModel,
                                          estimatedPanoramaExtrinsics(impl->stitcher->cameras().front(), transformations[referenceInput]));
            std::vector<imgproc::Image> colored(contributing.size());
            std::vector<ConstImageView> color(contributing.size());
            for(size_t i = 0; i < contributing.size(); ++i) color[i] = stitching::toBgr(contributing[i], colored[i]);
            const auto pano = impl->stitcher->composePanorama(color);
            stitched = outputFrame(pano.width(), pano.height(), ImgFrame::Type::BGR888i);
            imgproc::copy(pano.view(), imgproc::planeView(*stitched, 0));
            return EstimateStatus::Ok;
        };
        const auto estimateAndComposePanorama = [&](std::vector<ConstImageView> contributing) -> std::optional<EstimateStatus> {
            std::vector<size_t> contributingInputs(contributing.size());
            std::iota(contributingInputs.begin(), contributingInputs.end(), size_t{0});
            while(true) {
                const auto estimationStatus = impl->stitcher->estimateTransform(contributing, rngState);
                if(estimationStatus != EstimateStatus::Ok) return estimationStatus;

                const auto component = impl->stitcher->component();
                if(component.size() == contributing.size()) return composePanorama(contributing, contributingInputs.front());
                if(logger) logger->debug("Stitching used {} of {} inputs, the rest did not match confidently", component.size(), contributing.size());
                if(usedAllInputs) {
                    recordRegistrationFailure("some inputs did not match confidently");
                    usedAllInputs = false;
                }

                std::vector<ConstImageView> matched;
                std::vector<size_t> matchedInputs;
                matched.reserve(component.size());
                matchedInputs.reserve(component.size());
                for(auto index : component) {
                    matched.push_back(contributing[index]);
                    matchedInputs.push_back(contributingInputs[index]);
                }
                contributing = std::move(matched);
                contributingInputs = std::move(matchedInputs);
            }
        };
        try {
            if(currentProperties.continuous) {
                const auto stitchingStatus = estimateAndComposePanorama(images);
                if(!stitchingStatus.has_value()) continue;
                status = *stitchingStatus;
            } else if(impl->transformFixed) {
                composeFixedPanorama();
            } else {
                status = impl->stitcher->estimateTransform(images, rngState);
                if(status == EstimateStatus::Ok) {
                    const auto component = impl->stitcher->component();
                    if(component.size() != images.size()) {
                        if(logger) {
                            logger->debug("Stitching used {} of {} inputs, the rest did not match confidently", component.size(), images.size());
                        }
                        recordRegistrationFailure("some inputs did not match confidently");
                        continue;
                    }

                    const auto candidateGeometry = impl->estimatedPanoramaGeometry(images, currentProperties);
                    if(!impl->panoramaFits(candidateGeometry.canvas.size(), currentProperties)) {
                        if(logger) {
                            logger->debug("Stitching rejected a {}x{} panorama exceeding the configured {}x{} maximum",
                                          candidateGeometry.canvas.width,
                                          candidateGeometry.canvas.height,
                                          currentProperties.maxPanoramaWidth,
                                          currentProperties.maxPanoramaHeight);
                        }
                        continue;
                    }

                    Impl::RegistrationCandidate candidate(impl->stitcher->score(), impl->stitcher->cameras());
                    auto& bestCandidate = impl->bestCandidate;
                    if(!bestCandidate.has_value() || candidate.isBetterThan(*bestCandidate)) {
                        bestCandidate = std::move(candidate);
                    }
                    ++impl->candidatesEvaluated;
                    if(impl->candidatesEvaluated < currentProperties.estimationFrames) continue;

                    status = impl->stitcher->setTransform(images, bestCandidate->cameras);
                    if(status == EstimateStatus::Ok) {
                        impl->prepareEstimatedPanorama(images, currentProperties, transformations.front());
                        composeFixedPanorama();
                        impl->transformFixed = true;
                        if(logger) {
                            const auto size = impl->fixedPanorama.getCanvasSize();
                            logger->info("Panorama composition fixed at {}x{}; reusing warp maps and seams", size.width, size.height);
                        }
                    }
                }
            }
        } catch(const std::exception& e) {
            if(logger) logger->warn("Stitching failed: {}", e.what());
            impl->transformFixed = false;
            impl->fixedPanorama.reset();
            continue;
        }

        if(status != EstimateStatus::Ok || stitched == nullptr) {
            if(status != EstimateStatus::Ok) {
                if(usedAllInputs) recordRegistrationFailure(statusToString(status));
            }
            if(logger) logger->debug("Stitching failed: {}", statusToString(status));
            continue;
        }

        stitched->setBufferMetadataFrom(first);
        stitched->setTransformation(view);
        out.send(stitched);
    }
}

}  // namespace node
}  // namespace dai
