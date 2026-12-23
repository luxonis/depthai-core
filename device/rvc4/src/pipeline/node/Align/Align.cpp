#include "Align.hpp"

#include <malloc.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/datatype/AlignConfig.hpp"
#include "depthai/pipeline/datatype/AprilTags.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/DatatypeEnum.hpp"
#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/SegmentationMask.hpp"
#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
#include "depthai/pipeline/datatype/Tracklets.hpp"
#include "depthai/pipeline/datatype/Transformable.hpp"
#include "depthai/utility/ImageAlignDepth.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "imgproc/Calib.hpp"
#include "pipeline/utilities/Alignment/AlignGroup.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"
#include "utilities/ImageRemap.hpp"

namespace dai {
namespace gate {

namespace {

bool isTransformableDatatype(DatatypeEnum datatype) {
    return datatype == DatatypeEnum::Transformable || isDatatypeSubclassOf(DatatypeEnum::Transformable, datatype);
}

bool isPlanarRgb(ImgFrame::Type type) {
    return type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p;
}

float frameBytesPerPixel(ImgFrame::Type type) {
    switch(type) {
        case ImgFrame::Type::YUV420p:
        case ImgFrame::Type::NV12:
            return 1.5f;
        case ImgFrame::Type::RGB888p:
        case ImgFrame::Type::BGR888p:
        case ImgFrame::Type::RGB888i:
        case ImgFrame::Type::BGR888i:
            return 3.0f;
        case ImgFrame::Type::RAW8:
        case ImgFrame::Type::GRAY8:
            return 1.0f;
        case ImgFrame::Type::RAW16:
        case ImgFrame::Type::GRAYF16:
            return 2.0f;
        default:
            return 0.0f;
    }
}

void setTightFrameLayout(ImgFrame& frame, int width, int height, ImgFrame::Type type) {
    frame.setWidth(width);
    frame.setHeight(height);
    frame.setType(type);
    frame.fb.stride = frame.fb.width * frame.getBytesPerPixel();
    frame.fb.p1Offset = 0;
    frame.fb.p2Offset = frame.fb.stride * frame.getHeight();
    frame.fb.p3Offset = isPlanarRgb(type) ? 2 * frame.fb.p2Offset : frame.fb.p2Offset;
    if(type == ImgFrame::Type::YUV420p) {
        frame.fb.p3Offset += (frame.getStride() / 2) * (frame.getHeight() / 2);
    }
}

imgproc::FramePlanes framePlanes(ImgFrame& frame) {
    const auto type = frame.getType();
    if(isYuv420(type)) return yuvPlanes(frame);
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const size_t stride = frame.getStride();
    imgproc::FramePlanes planes;
    if(isPlanarRgb(type)) {
        const size_t planeSize = stride * frame.getHeight();
        const std::array<size_t, 3> offsets = {frame.fb.p1Offset,
                                               frame.fb.p2Offset > frame.fb.p1Offset ? frame.fb.p2Offset : frame.fb.p1Offset + planeSize,
                                               frame.fb.p3Offset > frame.fb.p2Offset ? frame.fb.p3Offset : frame.fb.p1Offset + 2 * planeSize};
        planes.count = 3;
        for(size_t plane = 0; plane < 3; ++plane) planes.view[plane] = planeImageView(frame, offsets[plane], height, width, imgproc::Elem::U8, 1, stride);
        return planes;
    }
    auto elem = imgproc::Elem::U8;
    int channels = 1;
    if(type == ImgFrame::Type::RAW16) {
        elem = imgproc::Elem::U16;
    } else if(type == ImgFrame::Type::GRAYF16) {
        elem = imgproc::Elem::F16;
    } else if(type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i) {
        channels = 3;
    }
    planes.count = 1;
    planes.view[0] = planeImageView(frame, frame.fb.p1Offset, height, width, elem, channels, stride);
    return planes;
}

imgproc::ImageView asU16(const imgproc::ImageView& view) {
    return imgproc::ImageView::wrap(view.data(), view.spanBytes(), view.width(), view.height(), view.stride(), imgproc::Elem::U16, view.channels());
}

int pitchOf(const imgproc::ConstImageView& view) {
    const auto elem = static_cast<std::int64_t>(imgproc::elemSize(view.elem()));
    if(view.stride() % elem != 0) throw std::runtime_error("Align image plane stride is not a multiple of its element size");
    return static_cast<int>(view.stride() / elem);
}

void remapThrough(ImgFrame& input, ImgFrame& output, detail::FrameMap& map) {
    detail::remapPlanes(input.getType(), constPlanes(framePlanes(input)), framePlanes(output), map);
}

DatatypeEnum classifyInputDatatype(const std::shared_ptr<Buffer>& buffer) {
    const auto datatype = buffer->getDatatype();
    if(datatype == DatatypeEnum::PointCloudData) {
        throw std::runtime_error("Align node does not support PointCloudData. Align the depth frame before you calculate the point cloud.");
    }
    if(datatype == DatatypeEnum::ImgFrame || isTransformableDatatype(datatype)) {
        return datatype;
    }

    throw std::runtime_error("Unsupported datatype on input, cannot initialize calibration!");
}

std::shared_ptr<ImgFrame> extractFrameForWarp(const std::shared_ptr<Buffer>& buffer) {
    DatatypeEnum datatype = classifyInputDatatype(buffer);
    switch(datatype) {
        case DatatypeEnum::ImgFrame:
            return std::dynamic_pointer_cast<ImgFrame>(buffer);
        case DatatypeEnum::ImgDetections: {
            auto imgDetections = std::dynamic_pointer_cast<ImgDetections>(buffer);
            if(auto segMask = imgDetections->getSegmentationMask()) {
                return std::make_shared<ImgFrame>(*segMask);
            }
            break;
        }
        case DatatypeEnum::SpatialImgDetections: {
            auto spatialImgDetections = std::dynamic_pointer_cast<SpatialImgDetections>(buffer);
            if(auto segMask = spatialImgDetections->getSegmentationMask()) {
                return std::make_shared<ImgFrame>(*segMask);
            }
            break;
        }
        case DatatypeEnum::SegmentationMask: {
            auto segmentationMask = std::dynamic_pointer_cast<SegmentationMask>(buffer);
            if(segmentationMask->data->getSize() != 0) {
                return std::make_shared<ImgFrame>(segmentationMask->getFrame());
            }
            break;
        }
        default:
            break;
    }

    return nullptr;
}

ImgFrame::Type extractFrameTypeForWarp(const std::shared_ptr<Buffer>& buffer) {
    switch(classifyInputDatatype(buffer)) {
        case DatatypeEnum::ImgFrame: {
            auto imgFrame = std::dynamic_pointer_cast<ImgFrame>(buffer);
            return imgFrame ? imgFrame->getType() : ImgFrame::Type::NONE;
        }
        case DatatypeEnum::ImgDetections:
        case DatatypeEnum::SpatialImgDetections:
        case DatatypeEnum::SegmentationMask:
            return buffer->data->getSize() != 0 ? ImgFrame::Type::GRAY8 : ImgFrame::Type::NONE;
        default:
            return ImgFrame::Type::NONE;
    }
}

constexpr imgproc::BorderValue kMaskBorder{255.0, 255.0, 255.0, 0.0};

std::string frameTypeToString(ImgFrame::Type type) {  // todo (aljazkonec): make a helper header or use magic_enum
    switch(type) {
        case ImgFrame::Type::YUV422i:
            return "YUV422i";
        case ImgFrame::Type::YUV444p:
            return "YUV444p";
        case ImgFrame::Type::YUV420p:
            return "YUV420p";
        case ImgFrame::Type::YUV422p:
            return "YUV422p";
        case ImgFrame::Type::YUV400p:
            return "YUV400p";
        case ImgFrame::Type::RGBA8888:
            return "RGBA8888";
        case ImgFrame::Type::RGB161616:
            return "RGB161616";
        case ImgFrame::Type::RGB888p:
            return "RGB888p";
        case ImgFrame::Type::BGR888p:
            return "BGR888p";
        case ImgFrame::Type::RGB888i:
            return "RGB888i";
        case ImgFrame::Type::BGR888i:
            return "BGR888i";
        case ImgFrame::Type::LUT2:
            return "LUT2";
        case ImgFrame::Type::LUT4:
            return "LUT4";
        case ImgFrame::Type::LUT16:
            return "LUT16";
        case ImgFrame::Type::RAW16:
            return "RAW16";
        case ImgFrame::Type::RAW14:
            return "RAW14";
        case ImgFrame::Type::RAW12:
            return "RAW12";
        case ImgFrame::Type::RAW10:
            return "RAW10";
        case ImgFrame::Type::RAW8:
            return "RAW8";
        case ImgFrame::Type::PACK10:
            return "PACK10";
        case ImgFrame::Type::PACK12:
            return "PACK12";
        case ImgFrame::Type::YUV444i:
            return "YUV444i";
        case ImgFrame::Type::NV12:
            return "NV12";
        case ImgFrame::Type::NV21:
            return "NV21";
        case ImgFrame::Type::BITSTREAM:
            return "BITSTREAM";
        case ImgFrame::Type::HDR:
            return "HDR";
        case ImgFrame::Type::RGBF16F16F16p:
            return "RGBF16F16F16p";
        case ImgFrame::Type::BGRF16F16F16p:
            return "BGRF16F16F16p";
        case ImgFrame::Type::RGBF16F16F16i:
            return "RGBF16F16F16i";
        case ImgFrame::Type::BGRF16F16F16i:
            return "BGRF16F16F16i";
        case ImgFrame::Type::GRAY8:
            return "GRAY8";
        case ImgFrame::Type::GRAYF16:
            return "GRAYF16";
        case ImgFrame::Type::RAW32:
            return "RAW32";
        case ImgFrame::Type::NONE:
            return "NONE";
    }
    return fmt::format("<unknown {}>", static_cast<int>(type));
}

}  // namespace

const bool Align::PRINT_DEBUG = false;

std::pair<bool, std::string> Align::allocatePools(int width, int height, int alignWidth, int alignHeight, ImgFrame::Type inputFrameType) {
    uint32_t poolFrames = properties.numFramesPool;

    const float bpp = frameBytesPerPixel(inputFrameType);
    if(bpp == 0.0f) {
        return {false,
                fmt::format("Align does not support input frame type {}. Supported types are: NV12, YUV420p, RGB888p, BGR888p, RGB888i, BGR888i, "
                            "GRAY8, RAW8, RAW16 and GRAYF16.",
                            frameTypeToString(inputFrameType))};
    }

    uint32_t frameSize = roundf(width * height * bpp);
    uint32_t outFrameSize = roundf(alignWidth * alignHeight * bpp);
    if(allocated && allocatedIntermediateFrameSize == frameSize && allocatedOutputFrameSize == outFrameSize) return {true, ""};

    up_plgWarpPool1 = std::make_shared<Pool<ImgFrame>>(poolFrames, frameSize);
    up_plgWarpPool2 = std::make_shared<Pool<ImgFrame>>(poolFrames, outFrameSize);

    allocatedIntermediateFrameSize = frameSize;
    allocatedOutputFrameSize = outFrameSize;
    allocated = true;
    return {true, ""};
}

void Align::extractCalibrationData(const dai::ImgTransformation& inputTransformation,
                                   const dai::ImgTransformation& alignToTransformation,
                                   int inputWidth,
                                   int inputHeight) {
    if(calibrationSet) return;

    auto inputDistortionCoefficients = inputTransformation.getDistortionCoefficients();
    auto alignDistortionCoefficients = alignToTransformation.getDistortionCoefficients();

    alignSourceIntrinsics = alignToTransformation.getIntrinsicMatrix();

    std::array<std::array<float, 3>, 3> inputToAlignRotation;
    std::array<float, 3> translationVec;
    try {
        inputToAlignRotation = inputTransformation.getRotationMatrixTo(alignToTransformation);
        translationVec = inputTransformation.getTranslationVectorTo(alignToTransformation, false, LengthUnit::MILLIMETER);
    } catch(const std::exception& e) {
        throw std::runtime_error(
            fmt::format("Target camera sockets are not set for extrinsics. Align node requires input and alignTo messages to carry complete transformation "
                        "extrinsics. Input message toCameraSocket: {}, alignTo message toCameraSocket: {}. Underlying error: {}",
                        toString(inputTransformation.getExtrinsics().toCameraSocket),
                        toString(alignToTransformation.getExtrinsics().toCameraSocket),
                        e.what()));
    }

    const auto M1 = inputTransformation.getIntrinsicMatrix();
    const auto& M2 = alignSourceIntrinsics;
    const auto& d1 = inputDistortionCoefficients;
    const std::vector<float> dNone(alignDistortionCoefficients.size(), 0.0f);
    const auto& R = inputToAlignRotation;
    const auto& T = translationVec;

    const float translationNorm =
        std::sqrt(translationVec[0] * translationVec[0] + translationVec[1] * translationVec[1] + translationVec[2] * translationVec[2]);
    degenerateStereoTransform = translationNorm <= 1e-6f;
    const std::array<std::array<float, 3>, 3> identityRotation = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    const bool rotationOnlyDegenerateTransform = degenerateStereoTransform && !matrix::mateq(inputToAlignRotation, identityRotation, 1e-4f);

    detail::Matrix3x3f R1 = identityRotation, R2 = identityRotation;
    if(!degenerateStereoTransform) {
        const auto rectification = detail::computeRectificationMatrices(M1, d1, M2, dNone, {inputWidth, inputHeight}, R, T);
        R1 = rectification.r1;
        R2 = rectification.r2;
    }

    detail::Matrix3x3f newR = identityRotation;
    detail::Vector3f newT{0.0f, 0.0f, 0.0f};
    if(rotationOnlyDegenerateTransform) {
        newR = R;
    } else if(!degenerateStereoTransform) {
        newR = detail::product(R2, detail::productTransposedB(R, R1));
        newT = detail::productTransposedB(R2, T);
    }

    for(size_t i = 0; i < 3; i++) {
        for(size_t j = 0; j < 3; j++) {
            this->depthToAlignExtrinsics[i][j] = newR[i][j];
        }
    }
    for(size_t i = 0; i < 3; i++) {
        this->depthToAlignExtrinsics[i][3] = newT[i];
    }

    const auto R_back = rotationOnlyDegenerateTransform ? R : detail::transposed(R2);

    const auto [outputWidth, outputHeight] = alignOutputSize();
    const auto d1Values = detail::doublesOf(d1);
    const auto rectifiedK = detail::toMatrix3x3f(detail::rectifiedCameraMatrix(detail::toMat3(M1)));
    const auto bounds = detail::rectifiedBounds({inputWidth, inputHeight},
                                                detail::toMat3(M1),
                                                d1Values,
                                                detail::toMat3(R1),
                                                {outputWidth, outputHeight},
                                                detail::toMat3(M2),
                                                detail::toMat3(detail::transposed(R_back)),
                                                logger.get(),
                                                detail::toMat3(rectifiedK));
    auto cv_meshSize = bounds.size();
    if(isYuv420(inputFrameType) || inputIsGroup) {
        cv_meshSize.width += cv_meshSize.width % 2;
        cv_meshSize.height += cv_meshSize.height % 2;
    }
    auto targetCamMatrix = rectifiedK;
    targetCamMatrix[0][2] -= static_cast<float>(bounds.x);
    targetCamMatrix[1][2] -= static_cast<float>(bounds.y);
    depthSourceIntrinsics = targetCamMatrix;   // The depth shift (DSP) works on the rectified image
    auto shiftedProjection = targetCamMatrix;  // Shift the projection, not the map: after rotation rectified X/Y can map to both source axes
    if(staticDepthPlane != 0) {                // No rounding: it is magnified at the output resolution
        shiftedProjection[0][2] += depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0] / static_cast<float>(staticDepthPlane);
        shiftedProjection[1][2] += depthToAlignExtrinsics[1][3] * depthSourceIntrinsics[1][1] / static_cast<float>(staticDepthPlane);
    }
    rectifiedSize = cv_meshSize;

    if(inputFrameType == ImgFrame::Type::RAW16) {
        auto tables = detail::depthAlignTables(R1, targetCamMatrix, cv_meshSize, R, M2, T, {outputWidth, outputHeight});
        rectifiedRayZ = std::move(tables.rectifiedRayZ);
        alignedDepthScales = std::move(tables.alignedDepthScales);
        alignedDepthOffset = tables.alignedDepthOffset;
        detail::fillDepthShiftLut(depthShiftLut, depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0]);
    }

    makeFloatMaps = [=, outputSize = imgproc::Size{outputWidth, outputHeight}] {
        FloatMaps maps;
        for(size_t i = 0; i < maps.size(); ++i) {
            const auto size = i < 2 ? cv_meshSize : outputSize;
            maps[i] = imgproc::Image(size.width, size.height, imgproc::Elem::F32, 1);
        }
        detail::initRectifyMap(detail::toMat3(M1), d1Values, detail::toMat3(R1), detail::toMat3(shiftedProjection), maps[0].view(), maps[1].view());
        imgproc::UndistortMaps alignMaps;
        alignMaps.x = maps[2].view();
        alignMaps.y = maps[3].view();
        imgproc::initUndistortRectifyMap({detail::toMat3(targetCamMatrix), detail::doublesOf(dNone), detail::toMat3(R_back), detail::cameraValues(M2)},
                                         alignMaps);
        return maps;
    };

    if(logger->should_log(spdlog::level::debug)) {
        const auto combinedExtrinsics = detail::combinedExtrinsics(newR, newT);
        logger->debug("R = {}", detail::matToString(R));
        logger->debug("T = {}", detail::matToString(T.data(), 1, 3));
        logger->debug("M1 = {}", detail::matToString(M1));
        logger->debug("M2 = {}", detail::matToString(M2));
        logger->debug("R1 = {}", detail::matToString(R1));
        logger->debug("R2 = {}", detail::matToString(R2));
        logger->debug("TARGET_MATRIX = {}", detail::matToString(targetCamMatrix));
        logger->debug("newT = {}", detail::matToString(newT.data(), 3, 1));
        logger->debug("newR = {}", detail::matToString(newR));
        logger->debug("combinedExtrinsics = {}", detail::matToString(combinedExtrinsics.data(), 4, 4));
        logger->debug("R_back = {}", detail::matToString(R_back));
    }

    remapMaps.clear();
    composedGathers.clear();
    depthCachesDirty = true;
    calibrationSet = true;
}

std::shared_ptr<ImgFrame> Align::alignImgFrame(std::shared_ptr<ImgFrame> inputImg,
                                               const imgproc::BorderValue& borderColor,
                                               imgproc::Interp interpolation,
                                               FramePools* depthFollowerPools) {
    using namespace std::chrono;

    if(!makeFloatMaps) {
        throw std::runtime_error("Maps for remap are empty, cannot align image!");
    }

    const ImgFrame::Type frameType = inputImg->getType();
    const bool followsGroupDepth = depthFollowerPools != nullptr;
    const bool inputIsDepth = frameType == ImgFrame::Type::RAW16 && !followsGroupDepth;
    const auto& intermediatePool = followsGroupDepth ? depthFollowerPools->intermediate : up_plgWarpPool1;
    const auto& outputPool = followsGroupDepth ? depthFollowerPools->output : up_plgWarpPool2;
    const uint32_t width = inputImg->getWidth();
    const uint32_t height = inputImg->getHeight();
    const auto [transformWidth, transformHeight] = currentInputTransformation.getSize();
    if(width != transformWidth || height != transformHeight) {
        throw std::runtime_error(
            fmt::format("Input frame size {}x{} does not match its transformation size {}x{}", width, height, transformWidth, transformHeight));
    }

    decltype(steady_clock::now()) t1, t2;
    if(PRINT_DEBUG) {
        t1 = steady_clock::now();
    }

    const bool fusedDepth = inputIsDepth && staticDepthPlane == 0 && !degenerateStereoTransform;
    const bool gathered = followsGroupDepth && gathersThroughGroupDepth(frameType, interpolation);
    const bool groupShift = followsGroupDepth && groupDepthShifted;
    const bool composed = !fusedDepth && !gathered && !groupShift && interpolation == imgproc::Interp::Nearest;
    RemapMaps* maps = !fusedDepth && !gathered && !composed ? &frameMaps(interpolation, borderColor) : nullptr;
    std::shared_ptr<ImgFrame> warp2Input;
    if(fusedDepth) {
        const auto inputFrame = framePlanes(*inputImg).view[0];
        const std::int64_t inputStride = pitchOf(inputFrame);
        if(depthCachesDirty || cachedInputStride != inputStride) {
            const auto& floats = floatMaps();
            rectifiedOffsets = imgproc::GatherMap::fromFloat(floats[0].view(), floats[1].view(), inputFrame.size(), static_cast<int>(inputStride));
            alignedOffsets = imgproc::GatherMap::fromFloat(floats[2].view(), floats[3].view(), rectifiedSize, rectifiedSize.width);
            cachedInputStride = inputStride;
            rectifiedFrameOffsetsByStride.clear();
            depthCachesDirty = false;
        }
        imgproc::ensureImage(shiftedDepth, rectifiedSize.width, rectifiedSize.height, imgproc::Elem::U16, 1);
        if(inputIsGroup) imgproc::ensureImage(groupDepthShiftSources, rectifiedSize.width, rectifiedSize.height, imgproc::Elem::S32, 1);
        const auto sources = groupDepthShiftSources.view();
        detail::remapAndShiftDepth(inputFrame,
                                   shiftedDepth.view(),
                                   rectifiedOffsets.view().offsets.row<int32_t>(0),
                                   depthShiftLut,
                                   depthToAlignExtrinsics[0][3] > 0,
                                   rectifiedRayZ.data(),
                                   detail::ImageAlignCpuParallelFor{},
                                   inputIsGroup ? &sources : nullptr);
    } else if(maps != nullptr) {
        auto depthImgRectified = intermediatePool->get();
        setTightFrameLayout(*depthImgRectified, rectifiedSize.width, rectifiedSize.height, frameType);
        depthImgRectified->setBufferMetadataFrom(inputImg);
        depthImgRectified->setInstanceNum(inputImg->getInstanceNum());
        remapThrough(*inputImg, *depthImgRectified, maps->rectify);

        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align step1 took '{}' ms.", elapsed);
            t1 = steady_clock::now();
        }
        warp2Input = depthImgRectified;
        if(groupShift) {
            auto shifted = intermediatePool->get();
            setTightFrameLayout(*shifted, rectifiedSize.width, rectifiedSize.height, frameType);
            shiftRectifiedFrame(*depthImgRectified, *shifted, borderColor);
            warp2Input = shifted;
        }
    }

    if(PRINT_DEBUG) {
        t2 = steady_clock::now();
        auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
        logger->warn("Align step2 took '{}' ms.", elapsed);
        t1 = steady_clock::now();
    }

    if(PRINT_DEBUG) {
        t1 = steady_clock::now();
    }

    if(PRINT_DEBUG) {
        t2 = steady_clock::now();
        auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
        logger->warn("Align output pool took '{}' ms.", elapsed);
        t1 = steady_clock::now();
    }

    auto alignedImg = outputPool->get();

    alignedImg->setBufferMetadataFrom(inputImg);
    alignedImg->setInstanceNum(inputImg->getInstanceNum());
    alignedImg->cam = inputImg->cam;
    alignedImg->category = inputImg->category;

    const auto [alignedWidth, alignedHeight] = alignOutputSize();
    setTightFrameLayout(*alignedImg, alignedWidth, alignedHeight, frameType);

    const auto [targetSourceWidth, targetSourceHeight] = currentAlignToTransformation.getSourceSize();  // setSourceSize resets the transformation: set it first
    alignedImg->setSourceSize(targetSourceWidth, targetSourceHeight);
    alignedImg->setTransformation(this->currentAlignToTransformation);
    alignedImg->transformation.setSize(alignedWidth, alignedHeight);
    auto alignedDistortion = alignedImg->transformation.getDistortionCoefficients();
    alignedImg->transformation.setDistortionCoefficients(std::vector<float>(alignedDistortion.size(), 0.0f));

    if(fusedDepth) {
        const auto alignedFrame = framePlanes(*alignedImg).view[0];
        const auto offsets = alignedOffsets.view().offsets;
        detail::requireDepthViews(shiftedDepth.view(), alignedFrame, static_cast<size_t>(offsets.width()) * offsets.height(), alignedDepthScales.size());
        detail::remapAndConvertDepth(shiftedDepth.view(), alignedFrame, offsets.row<int32_t>(0), alignedDepthScales.data(), alignedDepthOffset);
    } else if(gathered) {
        gatherShiftedFrame(*inputImg, *alignedImg);
    } else if(composed) {
        gatherComposed(*inputImg, *alignedImg, borderColor);
    } else {
        remapThrough(*warp2Input, *alignedImg, maps->align);
    }

    if(PRINT_DEBUG) {
        t2 = steady_clock::now();
        auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
        logger->warn("Align step3 took '{}' ms.", elapsed);
    }

    if(inputIsDepth && !fusedDepth) {
        const auto alignedFrame = framePlanes(*alignedImg).view[0];
        impl::imageAlignConvertDepth(
            alignedFrame.data(), alignedWidth, alignedHeight, static_cast<int>(alignedFrame.stride()), alignedDepthScales.data(), alignedDepthOffset);
    }
    return alignedImg;
}

ImgTransformation Align::extractTransformationFromBuffer(const std::shared_ptr<Buffer>& buffer) {
    DatatypeEnum datatype = classifyInputDatatype(buffer);

    ImgTransformation transform;
    if(isTransformableDatatype(datatype)) {
        auto transformable = std::dynamic_pointer_cast<Transformable>(buffer);
        if(!transformable || !transformable->getTransformation().has_value()) {
            logger->error("Input connected to inputAlignTo does not have a ImgTransformation set, cannot use it as alignTo target!");
            throw std::runtime_error("Missing ImgTransformation on inputAlignTo");
        }

        transform = *transformable->getTransformation();
    } else if(datatype == DatatypeEnum::ImgFrame) {
        auto alignToImg = std::dynamic_pointer_cast<ImgFrame>(buffer);
        transform = alignToImg->transformation;
    } else {
        logger->error("Unsupported datatype on inputAlignTo: {}", (int)datatype);
        throw std::runtime_error("Unsupported datatype on inputAlignTo");
    }
    return transform;
}

std::pair<int, int> Align::alignOutputSize() const {
    const auto [width, height] = currentAlignToTransformation.getSize();
    return {static_cast<int>(width), static_cast<int>(height)};
}

void Align::updateMaps() {
    auto inputWidth = static_cast<int>(this->currentInputTransformation.getSize().first);
    auto inputHeight = static_cast<int>(this->currentInputTransformation.getSize().second);

    try {
        extractCalibrationData(currentInputTransformation, currentAlignToTransformation, inputWidth, inputHeight);
    } catch(const std::exception& e) {
        throw std::runtime_error(e.what());
    }
}

imgproc::Interp Align::frameInterpolation(ImgFrame::Type type) const {
    if(type == ImgFrame::Type::RAW16) return imgproc::Interp::Nearest;  // Do not mix depth values across discontinuities
    switch(properties.interpolation) {
        case Interpolation::AUTO:
        case Interpolation::NEAREST_NEIGHBOR:
            return imgproc::Interp::Nearest;
        case Interpolation::BILINEAR:
            return imgproc::Interp::Linear;
        case Interpolation::BICUBIC:
            return imgproc::Interp::Cubic;
        default:
            throw std::invalid_argument("Unsupported Align interpolation");
    }
}

Align::FramePools& Align::groupEntryPools(const std::string& name, ImgFrame::Type type) {
    constexpr size_t kRectifiedAndShifted = 2;
    const float bpp = frameBytesPerPixel(type);
    const auto [outputWidth, outputHeight] = alignOutputSize();
    const uint32_t intermediateFrameSize = roundf(rectifiedSize.width * rectifiedSize.height * bpp);
    const uint32_t outputFrameSize = roundf(outputWidth * outputHeight * bpp);
    auto& pools = groupPools[name];
    if(pools.intermediateFrameSize != intermediateFrameSize) {
        pools.intermediate = std::make_shared<Pool<ImgFrame>>(kRectifiedAndShifted, intermediateFrameSize);
        pools.intermediateFrameSize = intermediateFrameSize;
    }
    if(pools.outputFrameSize != outputFrameSize) {
        pools.output = std::make_shared<Pool<ImgFrame>>(properties.numFramesPool, outputFrameSize);
        pools.outputFrameSize = outputFrameSize;
    }
    return pools;
}

Align::FloatMaps& Align::floatMaps() {
    if(messageFloatMaps[0].width() == 0) messageFloatMaps = makeFloatMaps();
    return messageFloatMaps;
}

Align::RemapMaps& Align::frameMaps(imgproc::Interp interpolation, const imgproc::BorderValue& border) {
    for(auto& maps : remapMaps) {
        if(maps.interp == interpolation && maps.border == border) return maps;
    }
    detail::FrameMapOptions options;
    options.interp = interpolation;
    options.border = border;
    options.yuv = detail::YuvRemap::Planes;
    auto& floats = floatMaps();
    detail::FrameMap rectify(floats[0].view(), floats[1].view(), options), align(floats[2].view(), floats[3].view(), options);
    auto kept = interpolation == imgproc::Interp::Nearest ? std::exchange(floats, {}) : FloatMaps{};
    remapMaps.push_back({interpolation, border, std::move(kept), std::move(rectify), std::move(align)});
    return remapMaps.back();
}

imgproc::GatherMapView Align::composedGather(const imgproc::ConstImageView& source, bool chroma) {
    const int pitch = pitchOf(source);
    for(const auto& gather : composedGathers) {
        if(gather.source == source.size() && gather.pitch == pitch && gather.channels == source.channels() && gather.chroma == chroma) return gather.map.view();
    }
    const auto& floats = floatMaps();
    std::array<imgproc::ConstImageView, 4> maps{floats[0].view(), floats[1].view(), floats[2].view(), floats[3].view()};
    std::array<imgproc::Image, 4> halves;
    if(chroma) {
        for(size_t i = 0; i < maps.size(); ++i) {
            if(maps[i].width() % 2 || maps[i].height() % 2) throw std::runtime_error("Align requires even rectified and output sizes for 4:2:0 frames");
            halves[i] = imgproc::Image(maps[i].width() / 2, maps[i].height() / 2, imgproc::Elem::F32, 1);
            imgproc::halfMap(maps[i], halves[i].view());
            maps[i] = halves[i].view();
        }
    }
    const auto outer = imgproc::GatherMap::fromFloat(maps[0], maps[1], source.size(), pitch, source.channels());
    const auto inner = imgproc::GatherMap::fromFloat(maps[2], maps[3], maps[0].size(), maps[0].width());
    if(composedGathers.size() >= 8) composedGathers.clear();
    composedGathers.push_back({source.size(), pitch, source.channels(), chroma, imgproc::GatherMap::compose(outer.view(), inner.view())});
    return composedGathers.back().map.view();
}

void Align::gatherComposed(ImgFrame& input, ImgFrame& output, const imgproc::BorderValue& border) {
    constexpr double kNeutralChroma = 128.0;
    constexpr double kGrayF16Nan = 65535.0;
    const auto type = input.getType();
    const auto in = framePlanes(input);
    const auto out = framePlanes(output);
    if(isYuv420(type)) {
        imgproc::gather(composedGather(in.view[0], false), in.view[0], out.view[0], {border[0]});
        const auto chroma = composedGather(in.view[1], true);
        const std::array<imgproc::GatherPlane, 2> planes = {imgproc::GatherPlane{in.view[1], out.view[1], {kNeutralChroma, kNeutralChroma}},
                                                            imgproc::GatherPlane{in.view[2], out.view[2], {kNeutralChroma}}};
        imgproc::gather(chroma, planes.data(), type == ImgFrame::Type::NV12 ? 1 : 2);
    } else if(isPlanarRgb(type)) {
        std::array<imgproc::GatherPlane, 3> planes;
        for(size_t plane = 0; plane < 3; ++plane) planes[plane] = {in.view[plane], out.view[plane], {border[plane]}};
        imgproc::gather(composedGather(in.view[0], false), planes.data(), planes.size());
    } else if(type == ImgFrame::Type::GRAYF16) {
        const auto source = asU16(in.view[0]);
        imgproc::gather(composedGather(source, false), source, asU16(out.view[0]), {kGrayF16Nan});
    } else {
        imgproc::gather(composedGather(in.view[0], false), in.view[0], out.view[0], border);
    }
}

void Align::shiftRectifiedFrame(ImgFrame& input, ImgFrame& output, const imgproc::BorderValue& border) {
    constexpr double kNeutralChroma = 128.0;
    constexpr double kGrayF16Nan = 65535.0;
    constexpr float kOutsideAlsoAtHalfResolution = -2.0f;
    const auto type = input.getType();
    const auto in = framePlanes(input);
    const auto out = framePlanes(output);
    const auto sources = groupDepthShiftSources.view();
    const int width = sources.width();
    const imgproc::GatherMapView shift{sources, width, 1};
    const auto requirePitch = [](const imgproc::ConstImageView& view, int pitch) {
        if(pitchOf(view) != pitch) throw std::runtime_error("Align group shift needs a tight rectified frame");
    };
    if(isYuv420(type)) {
        requirePitch(in.view[0], width);
        imgproc::gather(shift, in.view[0], out.view[0], {border[0]});
        const imgproc::Size chromaSize = in.view[1].size();
        imgproc::Image chromaX(chromaSize.width, chromaSize.height, imgproc::Elem::F32, 1);
        imgproc::Image chromaY(chromaSize.width, chromaSize.height, imgproc::Elem::F32, 1);
        for(int y = 0; y < chromaSize.height; ++y) {
            const int* row = sources.row<int>(2 * y);
            auto* mapX = chromaX.view().row<float>(y);
            auto* mapY = chromaY.view().row<float>(y);
            for(int x = 0; x < chromaSize.width; ++x) {
                const int source = row[2 * x];
                const bool shifted = source != detail::kNoShiftSource;
                mapX[x] = (shifted ? static_cast<float>(source - 2 * y * width) : kOutsideAlsoAtHalfResolution) * 0.5f;
                mapY[x] = (shifted ? static_cast<float>(2 * y) : kOutsideAlsoAtHalfResolution) * 0.5f;
            }
        }
        const auto chroma = imgproc::GatherMap::fromFloat(chromaX.view(), chromaY.view(), chromaSize, pitchOf(in.view[1]), in.view[1].channels());
        const std::array<imgproc::GatherPlane, 2> planes = {imgproc::GatherPlane{in.view[1], out.view[1], {kNeutralChroma, kNeutralChroma}},
                                                            imgproc::GatherPlane{in.view[2], out.view[2], {kNeutralChroma}}};
        imgproc::gather(chroma.view(), planes.data(), type == ImgFrame::Type::NV12 ? 1 : 2);
    } else if(isPlanarRgb(type)) {
        requirePitch(in.view[0], width);
        std::array<imgproc::GatherPlane, 3> planes;
        for(size_t plane = 0; plane < 3; ++plane) planes[plane] = {in.view[plane], out.view[plane], {border[plane]}};
        imgproc::gather(shift, planes.data(), planes.size());
    } else if(in.view[0].channels() == 3) {
        requirePitch(in.view[0], 3 * width);
        if(!groupShiftOffsets3Valid) {
            imgproc::ensureImage(groupShiftOffsets3, groupDepthShiftSources.width(), groupDepthShiftSources.height(), imgproc::Elem::S32, 1);
            for(int y = 0; y < sources.height(); ++y) {
                const int* row = sources.row<int>(y);
                auto* offsets = groupShiftOffsets3.view().row<int>(y);
                for(int x = 0; x < width; ++x) offsets[x] = row[x] == detail::kNoShiftSource ? -1 : 3 * row[x];
            }
            groupShiftOffsets3Valid = true;
        }
        imgproc::gather({groupShiftOffsets3.view(), 3 * width, 3}, in.view[0], out.view[0], border);
    } else if(type == ImgFrame::Type::GRAYF16) {
        requirePitch(in.view[0], width);
        imgproc::gather(shift, asU16(in.view[0]), asU16(out.view[0]), {kGrayF16Nan});
    } else {
        requirePitch(in.view[0], width);
        imgproc::gather(shift, in.view[0], out.view[0], border);
    }
}

bool Align::gathersThroughGroupDepth(ImgFrame::Type type, imgproc::Interp interpolation) const {
    const bool gatherableType = type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8 || type == ImgFrame::Type::NV12;
    return groupDepthShifted && interpolation == imgproc::Interp::Nearest && gatherableType;
}

const std::vector<int32_t>& Align::groupRectifiedFrameOffsets(std::ptrdiff_t frameStride) {
    const auto cached = rectifiedFrameOffsetsByStride.find(frameStride);
    if(cached != rectifiedFrameOffsetsByStride.end()) return cached->second;
    constexpr size_t kMinCachedStrides = 4;
    const size_t maxCachedStrides = std::max(kMinCachedStrides, groupGatheredFrames);
    while(rectifiedFrameOffsetsByStride.size() >= maxCachedStrides) rectifiedFrameOffsetsByStride.erase(rectifiedFrameOffsetsByStride.begin());
    const auto offsets = rectifiedOffsets.view().offsets;
    auto frameOffsets = detail::restrideOffsets(
        offsets.row<int32_t>(0), static_cast<size_t>(offsets.width()) * offsets.height(), static_cast<std::ptrdiff_t>(cachedInputStride), frameStride);
    return rectifiedFrameOffsetsByStride.emplace(frameStride, std::move(frameOffsets)).first->second;
}

const std::vector<int32_t>& Align::groupSourceOffsets(const detail::ShiftedSourceLookup<int32_t>& lookup, std::ptrdiff_t frameStride) {
    if(groupSourceStride != frameStride) {
        const auto [width, height] = alignOutputSize();
        detail::composeSourceOffsets(lookup, {width, height}, groupOffsets);
        groupSourceStride = frameStride;
    }
    return groupOffsets;
}

void Align::gatherShiftedFrame(ImgFrame& input, ImgFrame& output) {
    const bool nv12 = input.getType() == ImgFrame::Type::NV12;
    const auto in = framePlanes(input);
    const auto out = framePlanes(output);
    const auto& source = in.view[0];
    const auto& target = out.view[0];
    const std::ptrdiff_t stride = input.getStride();
    const auto& frameOffsets = groupRectifiedFrameOffsets(stride);
    const auto aligned = alignedOffsets.view().offsets;
    const auto sources = groupDepthShiftSources.view();
    const size_t targetPixels = static_cast<size_t>(target.width()) * target.height();
    if(static_cast<size_t>(aligned.width()) * aligned.height() != targetPixels
       || frameOffsets.size() != static_cast<size_t>(sources.width()) * sources.height()) {
        throw std::runtime_error("Align group maps do not fit the frames");
    }
    const detail::ShiftedSourceLookup<int32_t> lookup{aligned.row<int32_t>(0), sources.row<int>(0), frameOffsets.data()};
    const bool sharesComposedMap = groupGatheredFrames > 1;
    const int32_t* composed = nullptr;
    if(sharesComposedMap) {
        const auto& offsets = groupSourceOffsets(lookup, stride);
        composed = offsets.data();
        const auto offsetView = imgproc::ConstImageView::wrap(
            composed, offsets.size() * sizeof(int32_t), target.width(), target.height(), static_cast<std::int64_t>(target.width()) * 4, imgproc::Elem::S32, 1);
        imgproc::gather({offsetView, static_cast<int>(stride), 1}, source, target);
    } else {
        detail::gatherPlane(source.data(), target, lookup);
    }
    if(!nv12) return;

    constexpr uint8_t kNeutralChroma = 128;
    const auto& sourceChroma = in.view[1];
    const auto& targetChroma = out.view[1];
    const auto targetWidth = static_cast<size_t>(target.width());
    detail::ImageAlignCpuParallelFor{}(
        detail::RowRange(0, targetChroma.height()),
        [&, lookup, composed](const detail::RowRange& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = targetChroma.row<uint8_t>(y);
                const size_t row = static_cast<size_t>(2 * y) * targetWidth;
                for(int x = 0; x < targetChroma.width(); ++x) {
                    const auto offset = composed != nullptr ? composed[row + 2 * x] : lookup(row + 2 * x);
                    if(offset < 0) {
                        aligned[2 * x] = kNeutralChroma;
                        aligned[2 * x + 1] = kNeutralChroma;
                        continue;
                    }
                    const auto* chroma = sourceChroma.row<uint8_t>(static_cast<int>(offset / stride / 2)) + 2 * (offset % stride / 2);
                    aligned[2 * x] = chroma[0];
                    aligned[2 * x + 1] = chroma[1];
                }
            }
        },
        std::max(1.0, static_cast<double>(targetPixels) / 16384.0));
}

std::shared_ptr<MessageGroup> Align::alignGroup(MessageGroup& group, const std::shared_ptr<ImgFrame>& depth, bool& warnedAboutDistortion) {
    detail::validateAlignGroup(group, *depth, currentAlignToTransformation);
    for(auto pools = groupPools.begin(); pools != groupPools.end();) {
        pools = group.group.count(pools->first) != 0 ? std::next(pools) : groupPools.erase(pools);
    }

    groupDepthShifted = staticDepthPlane == 0 && !degenerateStereoTransform;
    auto output = std::make_shared<MessageGroup>();
    output->setBufferMetadataFrom(&group);
    output->setTimestampSource(group.getTimestampSource());
    output->add(detail::kAlignGroupDepthName, alignInputMsg(depth, warnedAboutDistortion));
    groupShiftOffsets3Valid = false;
    groupSourceStride.reset();
    groupGatheredFrames = static_cast<size_t>(std::count_if(group.group.begin(), group.group.end(), [&](const auto& entry) {
        if(entry.first == detail::kAlignGroupDepthName) return false;
        const auto type = std::static_pointer_cast<ImgFrame>(entry.second)->getType();
        return gathersThroughGroupDepth(type, frameInterpolation(type));
    }));
    for(const auto& entry : group.group) {
        if(entry.first == detail::kAlignGroupDepthName) continue;
        const auto frame = std::static_pointer_cast<ImgFrame>(entry.second);
        auto& pools = groupEntryPools(entry.first, frame->getType());
        output->add(entry.first, alignImgFrame(frame, {}, frameInterpolation(frame->getType()), &pools));
    }
    return output;
}

std::shared_ptr<Buffer> Align::alignInputMsg(const std::shared_ptr<Buffer>& inputMsg, bool& warnedAboutDistortion) {
    DatatypeEnum inputType = classifyInputDatatype(inputMsg);

    const auto alignToDistortion = this->currentAlignToTransformation.getDistortionCoefficients();
    bool hasDistortion = std::any_of(alignToDistortion.begin(), alignToDistortion.end(), [](float value) { return std::abs(value) > 0.0f; });

    auto warnAboutDistortion = [&]() {
        if(!warnedAboutDistortion && hasDistortion) {
            logger->warn(
                "The input connected to inputAlignTo is distorted. The aligned image / segmentation mask will still be undistorted, meaning it won't be "
                "perfectly aligned.");
            warnedAboutDistortion = true;
        }
    };

    ImgTransformation undistortedTransform = this->currentAlignToTransformation;
    if(!alignToDistortion.empty()) {
        undistortedTransform.setDistortionCoefficients(std::vector<float>(alignToDistortion.size(), 0.0f));
    }

    switch(inputType) {
        case DatatypeEnum::ImgFrame: {
            auto imgFrameInput = std::dynamic_pointer_cast<ImgFrame>(inputMsg);

            warnAboutDistortion();

            auto alignedImg = alignImgFrame(imgFrameInput, {}, frameInterpolation(imgFrameInput->getType()));
            alignedImg->setBufferMetadataFrom(imgFrameInput);
            alignedImg->setInstanceNum(imgFrameInput->getInstanceNum());
            const auto [outWidth, outHeight] = alignOutputSize();
            alignedImg->setSize(outWidth, outHeight);
            return alignedImg;
        }
        case DatatypeEnum::ImgDetections: {
            std::shared_ptr<ImgDetections> imgDetectionsInput = std::dynamic_pointer_cast<ImgDetections>(inputMsg);
            std::optional<ImgFrame> segMask = imgDetectionsInput->getSegmentationMask();  // With a mask, detections must use the mask's undistorted frame

            const ImgTransformation& detectionsTransform = segMask ? undistortedTransform : this->currentAlignToTransformation;
            auto alignedImg = std::make_shared<ImgDetections>(imgDetectionsInput->transformTo(detectionsTransform));

            if(segMask) {
                warnAboutDistortion();

                auto alignedSegMask = alignImgFrame(std::make_shared<ImgFrame>(*segMask), kMaskBorder, imgproc::Interp::Nearest);
                alignedImg->setSegmentationMask(*alignedSegMask);
            }

            return alignedImg;
        }
        case DatatypeEnum::SpatialImgDetections: {
            auto spatialImgDetectionsInput = std::dynamic_pointer_cast<SpatialImgDetections>(inputMsg);
            auto segMask = spatialImgDetectionsInput->getSegmentationMask();

            const ImgTransformation& detectionsTransform = segMask ? undistortedTransform : this->currentAlignToTransformation;
            auto alignedSpatialImgDetections = std::make_shared<SpatialImgDetections>(spatialImgDetectionsInput->transformTo(detectionsTransform));

            if(segMask) {
                warnAboutDistortion();

                auto alignedSegMask = alignImgFrame(std::make_shared<ImgFrame>(*segMask), kMaskBorder, imgproc::Interp::Nearest);
                alignedSpatialImgDetections->setSegmentationMask(*alignedSegMask);
            }

            return alignedSpatialImgDetections;
        }
        case DatatypeEnum::SegmentationMask: {
            auto segMaskInput = std::dynamic_pointer_cast<SegmentationMask>(inputMsg);
            auto segMaskFrame = segMaskInput->getFrame();

            warnAboutDistortion();

            auto alignedSegMaskFrame = alignImgFrame(std::make_shared<ImgFrame>(segMaskFrame), kMaskBorder, imgproc::Interp::Nearest);

            std::shared_ptr<SegmentationMask> alignedSegMask = std::make_shared<SegmentationMask>();
            alignedSegMask->setMask(*alignedSegMaskFrame);
            alignedSegMask->setBufferMetadataFrom(segMaskInput);
            alignedSegMask->setTransformation(undistortedTransform);
            alignedSegMask->setLabels(segMaskInput->getLabels());
            return alignedSegMask;
        }
        case DatatypeEnum::AprilTags: {
            auto aprilTagsInput = std::dynamic_pointer_cast<AprilTags>(inputMsg);
            return std::make_shared<AprilTags>(aprilTagsInput->transformTo(this->currentAlignToTransformation));
        }
        case DatatypeEnum::Tracklets: {
            auto trackletsInput = std::dynamic_pointer_cast<Tracklets>(inputMsg);
            return std::make_shared<Tracklets>(trackletsInput->transformTo(this->currentAlignToTransformation));
        }
        case DatatypeEnum::Transformable: {
            auto transformableInput = std::dynamic_pointer_cast<TransformableBuffer>(inputMsg);
            if(transformableInput) {
                return transformableInput->transformTo(this->currentAlignToTransformation);
            }
            break;
        }
        default:
            break;
    }

    throw std::runtime_error(fmt::format("Unsupported datatype for alignment: {}", static_cast<int>(inputType)));
}

void Align::refreshTransformations(std::shared_ptr<Buffer> inputMsg, std::shared_ptr<Buffer> alignToMsg, bool inputFromGroup) {
    ImgTransformation newInputTransform = extractTransformationFromBuffer(inputMsg);

    ImgTransformation newAlignToTransform = this->currentAlignToTransformation;
    if(alignToMsg != nullptr) {
        newAlignToTransform = extractTransformationFromBuffer(alignToMsg);
    }

    bool transformationChanged =
        !this->currentAlignToTransformation.isEqualTransformation(newAlignToTransform)
        || !this->currentInputTransformation.isEqualTransformation(newInputTransform);  // possible issue: if new transforms are also default constructed

    const ImgFrame::Type newInputFrameType = extractFrameTypeForWarp(inputMsg);
    const bool frameTypeChanged = newInputFrameType != ImgFrame::Type::NONE && newInputFrameType != this->inputFrameType;

    const bool groupModeChanged = inputFromGroup != inputIsGroup;
    inputIsGroup = inputFromGroup;

    if(transformationChanged || frameTypeChanged || groupModeChanged) {
        this->calibrationSet = false;
        this->currentAlignToTransformation = newAlignToTransform;
        this->currentInputTransformation = newInputTransform;
    }
}

void Align::setupRemappingParameters(std::shared_ptr<Buffer>& inputMsg) {
    auto frameForWarp = extractFrameForWarp(inputMsg);
    if(!frameForWarp) return;  // calibrationSet stays false, so the next frame rebuilds the maps from the stored transforms.

    if(mapsBuilt) {
        logger->info("Input or alignTo transformation, frame type or static depth plane changed, updating rectification maps.");
    }
    this->inputFrameType = frameForWarp->getType();
    updateMaps();

    auto [success, msg] = allocatePools(
        rectifiedSize.width, rectifiedSize.height, currentAlignToTransformation.getSize().first, currentAlignToTransformation.getSize().second, inputFrameType);
    if(!success) {
        throw std::runtime_error(msg);
    }

    mapsBuilt = true;
    calibrationSet = true;
}

void Align::run() {
    auto firstInput = input.get<Buffer>();
    auto firstAlignTo = inputAlignTo.get<Buffer>();
    std::shared_ptr<Buffer> alignToMsg = firstAlignTo;

    staticDepthPlane = properties.initialConfig.staticDepthPlane;

    auto nextInputMsg = [&]() -> std::shared_ptr<Buffer> {
        if(firstInput) return std::exchange(firstInput, nullptr);
        return input.get<Buffer>();
    };

    auto nextAlignToMsg = [&]() -> std::shared_ptr<Buffer> {
        if(firstAlignTo) return std::exchange(firstAlignTo, nullptr);
        return inputAlignTo.getWaitForMessage() ? inputAlignTo.get<Buffer>() : inputAlignTo.tryGet<Buffer>();
    };

    const auto groupOf = [](const std::shared_ptr<Buffer>& msg) { return std::dynamic_pointer_cast<MessageGroup>(msg); };
    const auto geometryOf = [](const std::shared_ptr<Buffer>& msg, const std::shared_ptr<MessageGroup>& group) -> std::shared_ptr<Buffer> {
        return group ? detail::alignGroupDepth(*group) : msg;
    };

    {
        const auto firstGroup = groupOf(firstInput);
        auto firstGeometry = geometryOf(firstInput, firstGroup);
        refreshTransformations(firstGeometry, alignToMsg, firstGroup != nullptr);
        setupRemappingParameters(firstGeometry);
    }

    bool warnedAboutDistortion = false;

    while(mainLoop()) {
        std::shared_ptr<Buffer> inputMsg = nullptr;
        std::shared_ptr<AlignConfig> inConfig = nullptr;

        {
            auto blockEvent = this->inputBlockEvent();

            inputMsg = nextInputMsg();
            alignToMsg = nextAlignToMsg();

            inConfig = inputConfig.getWaitForMessage() ? inputConfig.get<AlignConfig>() : inputConfig.tryGet<AlignConfig>();
        }
        auto tStart = std::chrono::steady_clock::now();

        if(inConfig && inConfig->staticDepthPlane != staticDepthPlane) {
            staticDepthPlane = inConfig->staticDepthPlane;
            calibrationSet = false;
        }

        const auto group = groupOf(inputMsg);
        auto geometry = geometryOf(inputMsg, group);
        refreshTransformations(geometry, alignToMsg, group != nullptr);
        if(!calibrationSet) {
            setupRemappingParameters(geometry);
        }

        std::shared_ptr<Buffer> alignedInputMsg;
        if(group) {
            alignedInputMsg = alignGroup(*group, std::static_pointer_cast<ImgFrame>(geometry), warnedAboutDistortion);
        } else {
            alignedInputMsg = alignInputMsg(inputMsg, warnedAboutDistortion);
        }
        if(messageFloatMaps[0].width() != 0) {
            messageFloatMaps = {};
            malloc_trim(0);
        }

        auto tStop = std::chrono::steady_clock::now();
        auto runtime = std::chrono::duration_cast<std::chrono::milliseconds>(tStop - tStart).count();
        logger->trace("Align step took {} ms", runtime);

        {
            auto blockEvent = this->outputBlockEvent();
            outputAligned.send(alignedInputMsg);
            passthroughInput.send(inputMsg);
        }
    }
}

}  // namespace gate
}  // namespace dai
