#include "Align.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <optional>
#include <sstream>
#include <stdexcept>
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
#include "pipeline/utilities/Alignment/AlignGroup.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#include "utilities/ImageRemap.hpp"

namespace dai {
namespace gate {

namespace {

template <typename T>
std::vector<T> flatten(const std::vector<std::vector<T>>& orig) {
    std::vector<T> ret;
    for(const auto& v : orig) ret.insert(ret.end(), v.begin(), v.end());
    return ret;
}

cv::Mat vecToCvMat(int rows, int cols, int type, const std::vector<std::vector<float>>& orig) {
    std::vector<float> flat = flatten(orig);
    cv::Mat cvMat = cv::Mat(rows, cols, type);
    memcpy(cvMat.data, flat.data(), flat.size() * sizeof(flat[0]));
    return cvMat;
}

cv::Mat vecToCvMat(int rows, int cols, int type, const std::vector<float>& orig) {
    cv::Mat cvMat = cv::Mat(rows, cols, type);
    memcpy(cvMat.data, orig.data(), orig.size() * sizeof(orig[0]));
    return cvMat;
}

cv::Mat arrayToCvMat(const std::array<std::array<float, 3>, 3>& orig) {
    cv::Mat cvMat = cv::Mat(3, 3, CV_32FC1);
    memcpy(cvMat.data, orig.data(), sizeof(orig));
    return cvMat;
}

std::pair<cv::Mat, cv::Mat> computeRectificationMatrices(cv::Mat M1, cv::Mat d1, cv::Mat M2, cv::Mat d2, cv::Size imageSize, cv::Mat R, cv::Mat T) {
    cv::Mat R1, R2, P1, P2, Q;
    cv::Mat _cv_M1, _cv_M2, _cv_d1, _cv_d2, _cv_R, _cv_T;
    M1.convertTo(_cv_M1, CV_64FC1);
    M2.convertTo(_cv_M2, CV_64FC1);
    d1.convertTo(_cv_d1, CV_64FC1);
    d2.convertTo(_cv_d2, CV_64FC1);
    R.convertTo(_cv_R, CV_64FC1);
    T.convertTo(_cv_T, CV_64FC1);
    _cv_T = _cv_T.t();

    cv::stereoRectify(
        _cv_M1, _cv_d1, _cv_M2, _cv_d2, imageSize, _cv_R, _cv_T, R1, R2, P1, P2, Q);  // todo expose alpha param to user for increased fov, maybe flags?

    cv::Mat cv_R1, cv_R2;
    R1.convertTo(cv_R1, CV_32FC1);
    R2.convertTo(cv_R2, CV_32FC1);

    return std::make_pair(cv_R1, cv_R2);
}

std::string matToString(const cv::Mat& mat) {
    std::ostringstream oss;
    oss << mat;
    return oss.str();
}

bool isTransformableDatatype(DatatypeEnum datatype) {
    return datatype == DatatypeEnum::Transformable || isDatatypeSubclassOf(DatatypeEnum::Transformable, datatype);
}

cv::Mat frameForRemap(ImgFrame& frame) {
    int type = CV_8UC1;
    if(frame.getType() == ImgFrame::Type::RAW16)
        type = CV_16UC1;
    else if(frame.getType() == ImgFrame::Type::GRAYF16)
        type = CV_16FC1;
    else if(frame.getType() == ImgFrame::Type::RGB888i || frame.getType() == ImgFrame::Type::BGR888i)
        type = CV_8UC3;
    return planeView(frame, frame.fb.p1Offset, frame.getHeight(), frame.getWidth(), type, frame.getStride());
}

void remapPlanarRgb(const std::shared_ptr<ImgFrame>& input,
                    const std::shared_ptr<ImgFrame>& output,
                    const cv::Mat& mapX,
                    const cv::Mat& mapY,
                    const cv::InterpolationFlags interpolation,
                    const cv::Scalar& borderColor) {
    const size_t inputPlaneSize = input->getStride() * input->getHeight();
    const size_t outputPlaneSize = output->getStride() * output->getHeight();
    const std::array<size_t, 3> inputOffsets = {input->fb.p1Offset,
                                                input->fb.p2Offset > input->fb.p1Offset ? input->fb.p2Offset : input->fb.p1Offset + inputPlaneSize,
                                                input->fb.p3Offset > input->fb.p2Offset ? input->fb.p3Offset : input->fb.p1Offset + 2 * inputPlaneSize};
    const std::array<size_t, 3> outputOffsets = {output->fb.p1Offset,
                                                 output->fb.p2Offset > output->fb.p1Offset ? output->fb.p2Offset : output->fb.p1Offset + outputPlaneSize,
                                                 output->fb.p3Offset > output->fb.p2Offset ? output->fb.p3Offset : output->fb.p1Offset + 2 * outputPlaneSize};

    for(size_t plane = 0; plane < 3; ++plane) {
        const auto inputPlane = planeView(*input, inputOffsets[plane], input->getHeight(), input->getWidth(), CV_8UC1, input->getStride());
        auto outputPlane = planeView(*output, outputOffsets[plane], output->getHeight(), output->getWidth(), CV_8UC1, output->getStride());
        cv::remap(inputPlane, outputPlane, mapX, mapY, interpolation, cv::BORDER_CONSTANT, cv::Scalar(borderColor[plane]));
    }
}

bool isChromaSubsampled(ImgFrame::Type type) {
    return type == ImgFrame::Type::NV12 || type == ImgFrame::Type::YUV420p;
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

void remapImage(const std::shared_ptr<ImgFrame>& input,
                const std::shared_ptr<ImgFrame>& output,
                const cv::Mat& mapX,
                const cv::Mat& mapY,
                const cv::InterpolationFlags interpolation,
                const cv::Scalar& borderColor) {
    if(isChromaSubsampled(input->getType())) {
        remapFrame(*input, *output, mapX, mapY, interpolation);
    } else if(isPlanarRgb(input->getType())) {
        remapPlanarRgb(input, output, mapX, mapY, interpolation, borderColor);
    } else if(input->getType() == ImgFrame::Type::GRAYF16) {
        auto outputFrame = output->getFrame();
        detail::remapGrayF16(frameForRemap(*input), outputFrame, mapX, mapY, interpolation);
    } else {
        auto outputFrame = output->getFrame();
        cv::remap(frameForRemap(*input), outputFrame, mapX, mapY, interpolation, cv::BORDER_CONSTANT, borderColor);
    }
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

    auto cv_M1 = arrayToCvMat(inputTransformation.getIntrinsicMatrix());
    auto cv_M2 = arrayToCvMat(alignSourceIntrinsics);

    cv::Mat cv_d1;
    if(inputDistortionCoefficients.size() != 0) {
        cv_d1 = vecToCvMat(1, inputDistortionCoefficients.size(), CV_32FC1, inputDistortionCoefficients);
    }
    cv::Mat cv_dNone;
    if(alignDistortionCoefficients.size() != 0) {
        cv_dNone = vecToCvMat(1, alignDistortionCoefficients.size(), CV_32FC1, std::vector<float>(alignDistortionCoefficients.size(), 0.0f));
    }

    auto cv_R = arrayToCvMat(inputToAlignRotation);
    auto cv_T = vecToCvMat(1, 3, CV_32FC1, {translationVec[0], translationVec[1], translationVec[2]});

    const float translationNorm =
        std::sqrt(translationVec[0] * translationVec[0] + translationVec[1] * translationVec[1] + translationVec[2] * translationVec[2]);
    degenerateStereoTransform = translationNorm <= 1e-6f;
    const std::array<std::array<float, 3>, 3> identityRotation = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    const bool rotationOnlyDegenerateTransform = degenerateStereoTransform && !matrix::mateq(inputToAlignRotation, identityRotation, 1e-4f);

    cv::Mat cv_R1, cv_R2;
    if(degenerateStereoTransform) {
        cv_R1 = cv::Mat::eye(3, 3, CV_32FC1);
        cv_R2 = cv::Mat::eye(3, 3, CV_32FC1);
    } else {
        cv::Size imageSize = cv::Size(inputWidth, inputHeight);
        std::tie(cv_R1, cv_R2) = computeRectificationMatrices(cv_M1, cv_d1, cv_M2, cv_dNone, imageSize, cv_R, cv_T);
    }

    cv::Mat cv_newR;
    cv::Mat cv_newT = cv::Mat::zeros(3, 1, CV_32FC1);
    if(rotationOnlyDegenerateTransform) {
        cv_newR = cv_R.clone();
    } else if(degenerateStereoTransform) {
        cv_newR = cv::Mat::eye(3, 3, CV_32FC1);
    } else {
        cv_newR = cv_R2 * (cv_R * cv_R1.t());
        cv_newT = cv_R2 * cv_T.t();
    }

    for(size_t i = 0; i < 3; i++) {
        for(size_t j = 0; j < 3; j++) {
            this->depthToAlignExtrinsics[i][j] = cv_newR.at<float>(i, j);
        }
    }
    for(size_t i = 0; i < 3; i++) {
        this->depthToAlignExtrinsics[i][3] = cv_newT.at<float>(i);
    }

    cv::Mat cv_combinedExtrinsics = cv::Mat::eye(4, 4, CV_32F);
    cv_newR.copyTo(cv_combinedExtrinsics(cv::Rect(0, 0, 3, 3)));
    cv_newT.copyTo(cv_combinedExtrinsics(cv::Rect(3, 0, 1, 3)));

    cv::Mat cv_R_back;
    if(rotationOnlyDegenerateTransform) {
        cv_R_back = cv_R.clone();
    } else {
        cv_R_back = cv_R2.t();
    }

    const auto [outputWidth, outputHeight] = alignOutputSize();
    const auto rectifiedK = detail::rectifiedCameraMatrix(cv_M1);
    const auto bounds =
        detail::rectifiedBounds({inputWidth, inputHeight}, cv_M1, cv_d1, cv_R1, {outputWidth, outputHeight}, cv_M2, cv_R_back.t(), logger.get(), rectifiedK);
    auto cv_meshSize = bounds.size();
    if(isChromaSubsampled(inputFrameType) || inputIsGroup) {
        cv_meshSize.width += cv_meshSize.width % 2;
        cv_meshSize.height += cv_meshSize.height % 2;
    }
    auto cv_targetCamMatrix = rectifiedK.clone();
    cv_targetCamMatrix.at<float>(0, 2) -= bounds.x;
    cv_targetCamMatrix.at<float>(1, 2) -= bounds.y;
    depthSourceIntrinsics = matrix::cvMatToMatrix3x3(cv_targetCamMatrix);  // The depth shift (DSP) works on the rectified image
    auto shiftedProjection = cv_targetCamMatrix.clone();  // Shift the projection, not map_x_1: after rotation rectified X/Y can map to both source axes
    if(staticDepthPlane != 0) {                           // No rounding: it is magnified at the output resolution
        shiftedProjection.at<float>(0, 2) += depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0] / static_cast<float>(staticDepthPlane);
        shiftedProjection.at<float>(1, 2) += depthToAlignExtrinsics[1][3] * depthSourceIntrinsics[1][1] / static_cast<float>(staticDepthPlane);
    }
    detail::initRectifyMap(cv_M1, cv_d1, cv_R1, shiftedProjection, cv_meshSize, map_x_1, map_y_1);

    if(inputFrameType == ImgFrame::Type::RAW16) {
        auto tables = detail::depthAlignTables(cv_R1, cv_targetCamMatrix, cv_meshSize, cv_R, cv_M2, cv_T, {outputWidth, outputHeight});
        rectifiedRayZ = std::move(tables.rectifiedRayZ);
        alignedDepthScales = std::move(tables.alignedDepthScales);
        alignedDepthOffset = tables.alignedDepthOffset;
        detail::fillDepthShiftLut(depthShiftLut, depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0]);
    }

    cv_meshSize = cv::Size(outputWidth, outputHeight);

    cv::initUndistortRectifyMap(cv_targetCamMatrix, cv_dNone, cv_R_back, cv_M2, cv_meshSize, CV_32FC1, map_x_2, map_y_2);

    logger->debug("R = {}", matToString(cv_R));
    logger->debug("T = {}", matToString(cv_T));
    logger->debug("M1 = {}", matToString(cv_M1));
    logger->debug("M2 = {}", matToString(cv_M2));
    logger->debug("R1 = {}", matToString(cv_R1));
    logger->debug("R2 = {}", matToString(cv_R2));
    logger->debug("TARGET_MATRIX = {}", matToString(cv_targetCamMatrix));
    logger->debug("newT = {}", matToString(cv_newT));
    logger->debug("newR = {}", matToString(cv_newR));
    logger->debug("combinedExtrinsics = {}", matToString(cv_combinedExtrinsics));
    logger->debug("R_back = {}", matToString(cv_R_back));

    depthCachesDirty = true;
    calibrationSet = true;
}

std::shared_ptr<ImgFrame> Align::alignImgFrame(std::shared_ptr<ImgFrame> inputImg,
                                               const cv::Scalar borderColor,
                                               const cv::InterpolationFlags interpolation,
                                               FramePools* depthFollowerPools) {
    using namespace std::chrono;

    if(map_x_1.empty() || map_y_1.empty()) {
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
    std::shared_ptr<ImgFrame> warp2Input;
    if(fusedDepth) {
        auto inputFrame = frameForRemap(*inputImg);
        if(depthCachesDirty || cachedInputStride != inputFrame.step1()) {
            rectifiedOffsets = detail::nearestDepthOffsets(map_x_1, map_y_1, inputFrame.size(), inputFrame.step1());
            alignedOffsets = detail::nearestDepthOffsets(map_x_2, map_y_2, map_x_1.size(), map_x_1.cols);
            cachedInputStride = inputFrame.step1();
            rectifiedFrameOffsetsByStride.clear();
            depthCachesDirty = false;
        }
        detail::remapAndShiftDepth(inputFrame,
                                   shiftedDepth,
                                   map_x_1.size(),
                                   rectifiedOffsets,
                                   depthShiftLut,
                                   depthToAlignExtrinsics[0][3] > 0,
                                   rectifiedRayZ,
                                   cpuExecutor,
                                   inputIsGroup ? &groupDepthShiftSources : nullptr);
    } else if(!gathered) {
        auto depthImgRectified = intermediatePool->get();
        setTightFrameLayout(*depthImgRectified, map_x_1.cols, map_x_1.rows, frameType);
        depthImgRectified->setBufferMetadataFrom(inputImg);
        depthImgRectified->setInstanceNum(inputImg->getInstanceNum());
        remapImage(inputImg, depthImgRectified, map_x_1, map_y_1, interpolation, borderColor);

        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align step1 took '{}' ms.", elapsed);
            t1 = steady_clock::now();
        }
        warp2Input = depthImgRectified;
        if(followsGroupDepth && groupDepthShifted) {
            auto shifted = intermediatePool->get();
            setTightFrameLayout(*shifted, map_x_1.cols, map_x_1.rows, frameType);
            const auto& shiftMaps = groupShiftRemapMaps();
            remapImage(depthImgRectified, shifted, shiftMaps.first, shiftMaps.second, cv::INTER_NEAREST, borderColor);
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
    alignedImg->transformation.setDistortionModel(CameraModel::Perspective);

    auto alignedImgFrame = alignedImg->getFrame();

    if(fusedDepth) {
        detail::remapAndConvertDepth(shiftedDepth, alignedImgFrame, alignedOffsets, alignedDepthScales, alignedDepthOffset, cpuExecutor);
    } else if(gathered) {
        gatherShiftedFrame(*inputImg, *alignedImg);
    } else {
        remapImage(warp2Input, alignedImg, map_x_2, map_y_2, interpolation, borderColor);
    }

    if(PRINT_DEBUG) {
        t2 = steady_clock::now();
        auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
        logger->warn("Align step3 took '{}' ms.", elapsed);
    }

    if(inputIsDepth && !fusedDepth) {
        impl::imageAlignConvertDepth(alignedImgFrame.data, alignedWidth, alignedHeight, alignedImgFrame.step, alignedDepthScales.data(), alignedDepthOffset);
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

cv::InterpolationFlags Align::frameInterpolation(ImgFrame::Type type) const {
    if(type == ImgFrame::Type::RAW16) return cv::INTER_NEAREST;  // Do not mix depth values across discontinuities
    switch(properties.interpolation) {
        case Interpolation::AUTO:
        case Interpolation::NEAREST_NEIGHBOR:
            return cv::INTER_NEAREST;
        case Interpolation::BILINEAR:
            return cv::INTER_LINEAR;
        case Interpolation::BICUBIC:
            return cv::INTER_CUBIC;
        default:
            throw std::invalid_argument("Unsupported Align interpolation");
    }
}

Align::FramePools& Align::groupEntryPools(const std::string& name, ImgFrame::Type type) {
    constexpr size_t kRectifiedAndShifted = 2;
    const float bpp = frameBytesPerPixel(type);
    const auto [outputWidth, outputHeight] = alignOutputSize();
    const uint32_t intermediateFrameSize = roundf(map_x_1.cols * map_x_1.rows * bpp);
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

const std::pair<cv::Mat, cv::Mat>& Align::groupShiftRemapMaps() {
    if(!groupShiftMapsValid) {
        constexpr float kOutsideAlsoAtHalfResolution = -2.0f;
        const int width = groupDepthShiftSources.cols;
        groupShiftMaps.first.create(groupDepthShiftSources.size(), CV_32FC1);
        groupShiftMaps.second.create(groupDepthShiftSources.size(), CV_32FC1);
        for(int y = 0; y < groupDepthShiftSources.rows; ++y) {
            const auto* sources = groupDepthShiftSources.ptr<int>(y);
            auto* mapX = groupShiftMaps.first.ptr<float>(y);
            auto* mapY = groupShiftMaps.second.ptr<float>(y);
            for(int x = 0; x < width; ++x) {
                const bool shifted = sources[x] != detail::kNoShiftSource;
                mapX[x] = shifted ? static_cast<float>(sources[x] - y * width) : kOutsideAlsoAtHalfResolution;
                mapY[x] = shifted ? static_cast<float>(y) : kOutsideAlsoAtHalfResolution;
            }
        }
        groupShiftMapsValid = true;
    }
    return groupShiftMaps;
}

bool Align::gathersThroughGroupDepth(ImgFrame::Type type, cv::InterpolationFlags interpolation) const {
    const bool gatherableType = type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8 || type == ImgFrame::Type::NV12;
    return groupDepthShifted && interpolation == cv::INTER_NEAREST && gatherableType;
}

const std::vector<int32_t>& Align::groupRectifiedFrameOffsets(std::ptrdiff_t frameStride) {
    const auto cached = rectifiedFrameOffsetsByStride.find(frameStride);
    if(cached != rectifiedFrameOffsetsByStride.end()) return cached->second;
    constexpr size_t kMinCachedStrides = 4;
    const size_t maxCachedStrides = std::max(kMinCachedStrides, groupGatheredFrames);
    while(rectifiedFrameOffsetsByStride.size() >= maxCachedStrides) rectifiedFrameOffsetsByStride.erase(rectifiedFrameOffsetsByStride.begin());
    auto frameOffsets = detail::restrideOffsets(rectifiedOffsets, static_cast<std::ptrdiff_t>(cachedInputStride), frameStride);
    return rectifiedFrameOffsetsByStride.emplace(frameStride, std::move(frameOffsets)).first->second;
}

const std::vector<int32_t>& Align::groupSourceOffsets(const detail::ShiftedSourceMaps& maps, std::ptrdiff_t frameStride) {
    if(groupSourceStride != frameStride) {
        const auto [width, height] = alignOutputSize();
        detail::composeSourceOffsets(maps, {width, height}, groupOffsets, cpuExecutor);
        groupSourceStride = frameStride;
    }
    return groupOffsets;
}

void Align::gatherShiftedFrame(ImgFrame& input, ImgFrame& output) {
    const bool nv12 = input.getType() == ImgFrame::Type::NV12;
    const auto source = nv12 ? yuvPlaneView(input, 0) : planeView(input, input.fb.p1Offset, input.getHeight(), input.getWidth(), CV_8UC1, input.getStride());
    auto target = nv12 ? yuvPlaneView(output, 0) : output.getFrame();
    const std::ptrdiff_t stride = input.getStride();
    const detail::ShiftedSourceMaps maps{alignedOffsets, groupDepthShiftSources, groupRectifiedFrameOffsets(stride)};
    const bool sharesComposedMap = groupGatheredFrames > 1;
    const int32_t* composed = nullptr;
    if(sharesComposedMap) {
        const auto& offsets = groupSourceOffsets(maps, stride);
        composed = offsets.data();
        detail::gatherPlane(source.data, target, offsets, cpuExecutor);
    } else {
        detail::gatherPlaneThroughMaps(source.data, target, maps, cpuExecutor);
    }
    if(!nv12) return;

    constexpr uint8_t kNeutralChroma = 128;
    const auto sourceChroma = yuvPlaneView(input, 1);
    auto targetChroma = yuvPlaneView(output, 1);
    const auto frameOffset = maps.lookup(target.total());
    cpuExecutor(
        cv::Range(0, targetChroma.rows),
        [&, frameOffset, composed](const cv::Range& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = targetChroma.ptr<cv::Vec2b>(y);
                const size_t row = static_cast<size_t>(2 * y) * target.cols;
                for(int x = 0; x < targetChroma.cols; ++x) {
                    const auto offset = composed != nullptr ? composed[row + 2 * x] : frameOffset(row + 2 * x);
                    aligned[x] = offset < 0 ? cv::Vec2b(kNeutralChroma, kNeutralChroma)
                                            : sourceChroma.at<cv::Vec2b>(static_cast<int>(offset / stride / 2), static_cast<int>(offset % stride / 2));
                }
            }
        },
        std::max(1.0, static_cast<double>(target.total()) / 16384.0));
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
    groupShiftMapsValid = false;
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
        output->add(entry.first, alignImgFrame(frame, cv::Scalar(0, 0, 0), frameInterpolation(frame->getType()), &pools));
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
        undistortedTransform.setDistortionModel(CameraModel::Perspective);
    }

    switch(inputType) {
        case DatatypeEnum::ImgFrame: {
            auto imgFrameInput = std::dynamic_pointer_cast<ImgFrame>(inputMsg);

            warnAboutDistortion();

            auto alignedImg = alignImgFrame(imgFrameInput, cv::Scalar(0, 0, 0), frameInterpolation(imgFrameInput->getType()));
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

                auto alignedSegMask = alignImgFrame(std::make_shared<ImgFrame>(*segMask), cv::Scalar(255, 255, 255), cv::INTER_NEAREST);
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

                auto alignedSegMask = alignImgFrame(std::make_shared<ImgFrame>(*segMask), cv::Scalar(255, 255, 255), cv::INTER_NEAREST);
                alignedSpatialImgDetections->setSegmentationMask(*alignedSegMask);
            }

            return alignedSpatialImgDetections;
        }
        case DatatypeEnum::SegmentationMask: {
            auto segMaskInput = std::dynamic_pointer_cast<SegmentationMask>(inputMsg);
            auto segMaskFrame = segMaskInput->getFrame();

            warnAboutDistortion();

            auto alignedSegMaskFrame = alignImgFrame(std::make_shared<ImgFrame>(segMaskFrame), cv::Scalar(255, 255, 255), cv::INTER_NEAREST);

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

    auto [success, msg] =
        allocatePools(map_x_1.cols, map_x_1.rows, currentAlignToTransformation.getSize().first, currentAlignToTransformation.getSize().second, inputFrameType);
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
