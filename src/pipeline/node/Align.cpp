#include "depthai/pipeline/node/Align.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/ImgTransformations.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/utility/ImageAlignDepth.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/datatype/AprilTags.hpp"
#include "pipeline/datatype/DatatypeEnum.hpp"
#include "pipeline/datatype/ImgDetections.hpp"
#include "pipeline/datatype/ImgFrame.hpp"
#include "pipeline/datatype/MessageGroup.hpp"
#include "pipeline/datatype/PointCloudData.hpp"
#include "pipeline/datatype/SegmentationMask.hpp"
#include "pipeline/datatype/SpatialImgDetections.hpp"
#include "pipeline/datatype/Tracklets.hpp"

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
    #include <opencv2/calib3d.hpp>
    #include <opencv2/core/types.hpp>
    #include <opencv2/imgproc/imgproc.hpp>

    #include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"
    #include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#endif

namespace dai {
namespace node {

AlignProperties& Align::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

Align& Align::setNumFramesPool(int numFramesPool) {
    properties.numFramesPool = numFramesPool;
    return *this;
}

Align& Align::setInterpolation(Interpolation interpolation) {
    switch(interpolation) {
        case Interpolation::AUTO:
        case Interpolation::NEAREST_NEIGHBOR:
        case Interpolation::BILINEAR:
        case Interpolation::BICUBIC:
            properties.interpolation = interpolation;
            return *this;
        default:
            throw std::invalid_argument("Unsupported Align interpolation");
    }
}

void Align::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool Align::runOnHost() const {
    return runOnHostVar;
}

void Align::buildStage1() {
    if(!runOnHostVar && device != nullptr && device->getPlatform() == Platform::RVC2) {
        pimpl->logger->info("Align is not supported on the RVC2 device, running on host instead.");
        runOnHostVar = true;
    }
}

#if !defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
void Align::run() {
    throw std::runtime_error("Align node requires OpenCV support to run. Please enable OpenCV support in your build configuration.");
}
#else  // DEPTHAI_HAVE_OPENCV_SUPPORT

namespace {

bool isTransformableDatatype(DatatypeEnum datatype) {
    return datatype == DatatypeEnum::Transformable || isDatatypeSubclassOf(DatatypeEnum::Transformable, datatype);
}

DatatypeEnum classifyInputDatatype(const std::shared_ptr<Buffer>& buffer) {
    if(buffer == nullptr) {
        throw std::runtime_error("Message is nullptr, cannot align");
    }
    if(buffer->getDatatype() == DatatypeEnum::PointCloudData) {
        throw std::runtime_error(
            "PointCloudData should be aligned before PointCloud node creates the message. Align node does not support PointCloudData alignment.");
    }

    const auto datatype = buffer->getDatatype();
    if(datatype == DatatypeEnum::ImgFrame || isTransformableDatatype(datatype)) {
        return datatype;
    }

    throw std::runtime_error("Unsupported datatype on Align input");
}

bool isFrameLikeDatatype(DatatypeEnum datatype) {
    return datatype == DatatypeEnum::ImgFrame || datatype == DatatypeEnum::ImgDetections || datatype == DatatypeEnum::SpatialImgDetections
           || datatype == DatatypeEnum::SegmentationMask;
}

template <typename Message>
std::shared_ptr<Message> castInput(const std::shared_ptr<Buffer>& inputMsg) {
    return std::static_pointer_cast<Message>(inputMsg);
}

template <typename Message>
std::shared_ptr<Message> transformMessage(const std::shared_ptr<Buffer>& inputMsg, const ImgTransformation& targetTransform) {
    return std::make_shared<Message>(castInput<Message>(inputMsg)->transformTo(targetTransform));
}

ImgTransformation extractTransformationFromBuffer(const std::shared_ptr<Buffer>& buffer, DatatypeEnum datatype, spdlog::async_logger& logger) {
    if(buffer == nullptr) {
        throw std::runtime_error("Message is nullptr, cannot extract transformation");
    }
    ImgTransformation transform;
    if(isTransformableDatatype(datatype)) {
        auto transformable = std::dynamic_pointer_cast<Transformable>(buffer);
        if(!transformable || !transformable->getTransformation().has_value()) {
            logger.error("Input message does not have an ImgTransformation set, cannot align it.");
            throw std::runtime_error("Missing ImgTransformation on Align input");
        }

        transform = *transformable->getTransformation();
    } else if(datatype == DatatypeEnum::ImgFrame) {
        auto alignToImg = castInput<ImgFrame>(buffer);
        transform = alignToImg->transformation;
    } else {
        logger.error("Unsupported datatype on Align input: {}", (int)datatype);
        throw std::runtime_error("Unsupported datatype on Align input");
    }
    return transform;
}

struct ImgFrameRunState {
    bool inputIsDepth = false;
    std::vector<float> depthShiftLut =
        std::vector<float>(detail::kDepthShiftLutSize);  // One entry per RAW16 depth; heap, since 256 KB on the stack overflows small thread stacks
    std::vector<float> rectifiedRayZ, alignedDepthScales;
    float alignedDepthOffset = 0.0f;
    bool degenerateStereoTransform = false;
    bool rotationOnlyDegenerateTransform = false;
    std::array<std::array<float, 3>, 3> inputIntrinsics = {};
    std::array<std::array<float, 4>, 4> inputToAlignExtrinsics = {};
    uint16_t staticDepthPlane = 0;
    int shiftFactor = 0;
    int alignWidth = 0;
    int alignHeight = 0;

    cv::Size inputSize;
    cv::Mat mapX1;
    cv::Mat mapY1;
    cv::Mat mapX2;
    cv::Mat mapY2;
};

struct GroupViewMaps {
    std::array<std::array<float, 3>, 3> depthToView = {};
    cv::Size viewSize;
    std::pair<cv::Mat, cv::Mat> maps;
    cv::Rect targetRect;
};
using GroupViewCache = std::unordered_map<std::string, GroupViewMaps>;

struct GroupViewAlignment {
    const std::pair<cv::Mat, cv::Mat>& maps;
    cv::Rect targetRect;
};

float alignFrameTypeBytesPerPixel(ImgFrame::Type type) {
    if(type == ImgFrame::Type::YUV420p || type == ImgFrame::Type::NV12 || type == ImgFrame::Type::NV21) {
        return 1.5f;
    }
    if(type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8) {
        return 1.0f;
    }
    if(type == ImgFrame::Type::RAW16) {
        return 2.0f;
    }
    if(type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i || type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p) {
        return 3.0f;
    }
    return 0.0f;
}

void updateShiftFactor(ImgFrameRunState& state, uint16_t staticDepthPlane) {
    int nextShiftFactor = 0;
    if(staticDepthPlane != 0) {
        nextShiftFactor = roundf((state.inputToAlignExtrinsics[0][3] * state.inputIntrinsics[0][0]) / static_cast<float>(staticDepthPlane));
    }

    const int shiftDelta = nextShiftFactor - state.shiftFactor;
    if(shiftDelta != 0) {
        state.mapX1 = state.mapX1 + cv::Scalar(-shiftDelta);
    }

    state.staticDepthPlane = staticDepthPlane;
    state.shiftFactor = nextShiftFactor;
}

void shiftDepthImg(ImgFrame& input, ImgFrame& output, const ImgFrameRunState& state, std::pair<cv::Mat, cv::Mat>* shiftMaps = nullptr) {
    const int width = input.getWidth();
    const int height = input.getHeight();
    const auto source = input.getFrame();
    auto destination = output.getFrame();
    const bool shiftPositive = state.inputToAlignExtrinsics[0][3] > 0;
    if(shiftMaps) {
        // Source pixel of each shifted depth pixel: frames registered to the depth grid follow the same shift.
        shiftMaps->first = cv::Mat(height, width, CV_32FC1, cv::Scalar(-1));
        shiftMaps->second = cv::Mat(height, width, CV_32FC1, cv::Scalar(-1));
    }
    cv::parallel_for_(
        cv::Range(0, height),
        [&](const cv::Range& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                const auto* row = source.ptr<uint16_t>(y);
                auto* aligned = destination.ptr<uint16_t>(y);
                std::fill_n(aligned, width, 0);
                auto* sourceX = shiftMaps ? shiftMaps->first.ptr<float>(y) : nullptr;
                auto* sourceY = shiftMaps ? shiftMaps->second.ptr<float>(y) : nullptr;
                const auto write = [&](int column, int sourceColumn) {
                    aligned[column] = row[sourceColumn];
                    if(shiftMaps) {
                        sourceX[column] = static_cast<float>(sourceColumn);
                        sourceY[column] = static_cast<float>(y);
                    }
                };
                for(int x = shiftPositive ? width - 1 : 0; x >= 0 && x < width; x += shiftPositive ? -1 : 1) {
                    const uint16_t depth = row[x];
                    if(depth == 0) continue;
                    const float rayZ = state.rectifiedRayZ[static_cast<size_t>(y) * width + x];
                    if(rayZ == 0.0f) continue;
                    const float projectedX = x + state.depthShiftLut[depth] * rayZ;
                    if(!(projectedX > -1.5f && projectedX < width + 0.5f)) continue;
                    const int u = projectedX >= 0.5f ? static_cast<int>(projectedX + 0.5f) : (projectedX <= -0.5f ? -1 : 0);
                    if(u == x) {
                        write(x, x);
                        continue;
                    }
                    for(const int column : {u, u + (shiftPositive ? 1 : -1)}) {
                        if(column >= 0 && column < width) write(column, x);
                    }
                }
            }
        },
        std::max(1.0, static_cast<double>(width) * height / 65536.0));
}

void remapNv12(const cv::Mat& inputNv12, cv::Mat& outputNv12, const cv::Mat& mapX, const cv::Mat& mapY, int interpolation, const cv::Scalar& bgColor) {
    cv::Mat bgrFrame;
    cv::cvtColor(inputNv12, bgrFrame, cv::COLOR_YUV2BGR_NV12);

    cv::Mat remappedBgr;
    cv::remap(bgrFrame, remappedBgr, mapX, mapY, interpolation, cv::BORDER_CONSTANT, bgColor);

    const int w = remappedBgr.cols;
    const int h = remappedBgr.rows;
    if(h % 2 != 0 || w % 2 != 0) {
        throw std::runtime_error("Remapped image has odd width or height, cannot convert to NV12");
    }

    cv::Mat yuv420;
    cv::cvtColor(remappedBgr, yuv420, cv::COLOR_BGR2YUV_I420);
    CV_Assert(yuv420.isContinuous());

    const int cw = w / 2;
    const int ch = h / 2;

    cv::Mat yDst(h, w, CV_8UC1, outputNv12.data, outputNv12.step[0]);
    cv::Mat uvDst(ch, cw, CV_8UC2, outputNv12.data + outputNv12.step[0] * h, outputNv12.step[0]);

    uint8_t* srcY = yuv420.ptr<uint8_t>();
    uint8_t* srcU = srcY + static_cast<size_t>(w) * h;
    uint8_t* srcV = srcU + static_cast<size_t>(cw) * ch;

    cv::Mat ySrc(h, w, CV_8UC1, srcY);
    cv::Mat uSrc(ch, cw, CV_8UC1, srcU);
    cv::Mat vSrc(ch, cw, CV_8UC1, srcV);

    ySrc.copyTo(yDst);
    cv::merge(std::vector<cv::Mat>{uSrc, vSrc}, uvDst);
}

void remapYuv420(const cv::Mat& inputYuv420, cv::Mat& outputYuv420, const cv::Mat& mapX, const cv::Mat& mapY, int interpolation, const cv::Scalar& bgColor) {
    cv::Mat bgrFrame;
    cv::cvtColor(inputYuv420, bgrFrame, cv::COLOR_YUV2BGR_IYUV);

    cv::Mat remappedBgr;
    cv::remap(bgrFrame, remappedBgr, mapX, mapY, interpolation, cv::BORDER_CONSTANT, bgColor);

    cv::cvtColor(remappedBgr, outputYuv420, cv::COLOR_BGR2YUV_I420);
}

std::shared_ptr<ImgFrame> makeRemapTarget(const ImgFrame& source, int width, int height, uint32_t dataSize) {
    auto frame = std::make_shared<ImgFrame>();
    frame->setData(std::vector<uint8_t>(dataSize));

    frame->fb.type = source.fb.type;
    frame->fb.width = static_cast<unsigned int>(width);
    frame->fb.height = static_cast<unsigned int>(height);
    frame->fb.bytesPP = static_cast<unsigned int>(ImgFrame::typeToBpp(source.fb.type));
    frame->fb.stride = frame->fb.width * frame->fb.bytesPP;
    frame->fb.p1Offset = 0;
    frame->fb.p2Offset = 0;
    frame->fb.p3Offset = 0;

    frame->sourceFb = source.sourceFb;
    frame->transformation = source.transformation;
    frame->cam = source.cam;
    frame->category = source.category;
    frame->instanceNum = source.instanceNum;
    frame->event = source.event;

    frame->setBufferMetadataFrom(&source);
    frame->setSize(width, height);
    frame->setSequenceNum(source.getSequenceNum());
    frame->setInstanceNum(source.instanceNum);
    return frame;
}

void remapFrame(ImgFrame& src, ImgFrame& dst, const cv::Mat& mapX, const cv::Mat& mapY, int interpolation, const cv::Scalar& bgColor) {
    const auto inputFrameBpp = alignFrameTypeBytesPerPixel(src.getType());
    auto srcFrame = src.getFrame();
    auto dstFrame = dst.getFrame();
    if(inputFrameBpp == 1.5f) {
        if(dst.getType() == ImgFrame::Type::NV12) {
            remapNv12(srcFrame, dstFrame, mapX, mapY, interpolation, bgColor);
        } else {  // YUV420p; no other frame type has 1.5 bytes per pixel
            remapYuv420(srcFrame, dstFrame, mapX, mapY, interpolation, bgColor);
        }
    } else if(dst.getType() == ImgFrame::Type::RGB888p || dst.getType() == ImgFrame::Type::BGR888p) {
        const auto planeOffsets = [](ImgFrame& frame) {
            const size_t planeSize = static_cast<size_t>(frame.getStride()) * frame.getHeight();
            return std::array<size_t, 3>{frame.fb.p1Offset,
                                         frame.fb.p2Offset > frame.fb.p1Offset ? frame.fb.p2Offset : frame.fb.p1Offset + planeSize,
                                         frame.fb.p3Offset > frame.fb.p2Offset ? frame.fb.p3Offset : frame.fb.p1Offset + 2 * planeSize};
        };
        const auto srcOffsets = planeOffsets(src);
        const auto dstOffsets = planeOffsets(dst);
        for(size_t plane = 0; plane < 3; ++plane) {
            const cv::Mat srcPlane(src.getHeight(), src.getWidth(), CV_8UC1, src.getData().data() + srcOffsets[plane], src.getStride());
            cv::Mat dstPlane(dst.getHeight(), dst.getWidth(), CV_8UC1, dst.getData().data() + dstOffsets[plane], dst.getStride());
            const auto channel = dst.getType() == ImgFrame::Type::RGB888p ? 2 - plane : plane;
            cv::remap(srcPlane, dstPlane, mapX, mapY, interpolation, cv::BORDER_CONSTANT, cv::Scalar(bgColor[channel]));
        }
    } else {
        cv::remap(srcFrame, dstFrame, mapX, mapY, interpolation, cv::BORDER_CONSTANT, bgColor);
    }
}

std::shared_ptr<ImgFrame> alignImgFrame(ImgFrame& inputImg,
                                        const ImgFrameRunState& state,
                                        bool isSegmentationMask,
                                        std::array<uint8_t, 3> bgColorRgb,
                                        Interpolation interpolation = Interpolation::AUTO,
                                        std::pair<cv::Mat, cv::Mat>* shiftMaps = nullptr,
                                        bool followsDepth = false,
                                        const GroupViewAlignment* view = nullptr) {
    const cv::Scalar bgColor(bgColorRgb[0], bgColorRgb[1], bgColorRgb[2]);

    const ImgFrame::Type inputFrameType = inputImg.getType();
    const float inputFrameBpp = alignFrameTypeBytesPerPixel(inputFrameType);
    if(inputFrameBpp <= 0.0f) {
        throw std::runtime_error(fmt::format("Frame type '{}' is not supported in Align", static_cast<int>(inputFrameType)));
    }

    const int width = static_cast<int>(inputImg.getWidth());
    const int height = static_cast<int>(inputImg.getHeight());
    if(view == nullptr && cv::Size(width, height) != state.inputSize) {
        throw std::runtime_error(fmt::format("Input frame size {}x{} does not match the size {}x{} the rectification maps were computed for",
                                             width,
                                             height,
                                             state.inputSize.width,
                                             state.inputSize.height));
    }

    const int rectifiedWidth = state.mapX1.cols;
    const int rectifiedHeight = state.mapX1.rows;
    const auto frameSize = static_cast<uint32_t>(roundf(rectifiedWidth * rectifiedHeight * inputFrameBpp));
    const cv::Rect targetRect = view ? view->targetRect : cv::Rect(0, 0, state.alignWidth, state.alignHeight);
    const auto outFrameSize = static_cast<uint32_t>(roundf(targetRect.width * targetRect.height * inputFrameBpp));

    int interp = cv::INTER_NEAREST;
    switch(interpolation) {
        case Interpolation::AUTO:
            if(inputFrameBpp == 1.5f) interp = cv::INTER_LINEAR;
            break;
        case Interpolation::NEAREST_NEIGHBOR:
            break;
        case Interpolation::BILINEAR:
            interp = cv::INTER_LINEAR;
            break;
        case Interpolation::BICUBIC:
            interp = cv::INTER_CUBIC;
            break;
        default:
            throw std::invalid_argument("Unsupported Align interpolation");
    }
    if(isSegmentationMask || inputFrameType == ImgFrame::Type::RAW16) interp = cv::INTER_NEAREST;

    // In a MessageGroup, shiftMaps carries the shift of the "depth" frame to the frames registered to it (followsDepth).
    const bool followShiftMaps = followsDepth && shiftMaps != nullptr;
    const bool isDepth = state.inputIsDepth && !isSegmentationMask && !followsDepth;

    // warp1: undistort + rectify in the input camera frame
    auto rectified = makeRemapTarget(inputImg, rectifiedWidth, rectifiedHeight, frameSize);
    remapFrame(inputImg, *rectified, view ? view->maps.first : state.mapX1, view ? view->maps.second : state.mapY1, interp, bgColor);

    auto warp2Input = rectified;
    if(followShiftMaps) {
        // Registered to the depth grid: follow the shift the depth frame of the group recorded, if it shifted.
        if(!shiftMaps->first.empty()) {
            auto shifted = makeRemapTarget(inputImg, rectifiedWidth, rectifiedHeight, frameSize);
            remapFrame(*rectified, *shifted, shiftMaps->first, shiftMaps->second, cv::INTER_NEAREST, bgColor);
            warp2Input = shifted;
        }
    } else if(isDepth && state.staticDepthPlane == 0 && !state.degenerateStereoTransform) {
        auto shifted = makeRemapTarget(inputImg, rectifiedWidth, rectifiedHeight, frameSize);
        shiftDepthImg(*rectified, *shifted, state, shiftMaps);
        warp2Input = shifted;
    }

    auto alignedImg = makeRemapTarget(inputImg, targetRect.width, targetRect.height, outFrameSize);
    remapFrame(*warp2Input, *alignedImg, state.mapX2(targetRect), state.mapY2(targetRect), interp, bgColor);
    if(isDepth) {
        auto frame = alignedImg->getFrame();
        impl::imageAlignConvertDepth(frame.data, frame.cols, frame.rows, frame.step, state.alignedDepthScales.data(), state.alignedDepthOffset);
    }

    return alignedImg;
}

ImgFrameRunState prepareRectificationMatrices(const ImgTransformation& inputTransform,
                                              const ImgTransformation& alignToTransform,
                                              spdlog::async_logger& logger,
                                              bool inputIsDepth) {
    ImgFrameRunState state;
    state.inputIsDepth = inputIsDepth;
    try {
        state.inputIntrinsics = inputTransform.getIntrinsicMatrix();
        std::array<std::array<float, 3>, 3> alignSourceIntrinsics = alignToTransform.getIntrinsicMatrix();
        state.inputToAlignExtrinsics = inputTransform.getExtrinsics().getExtrinsicsTransformationTo(alignToTransform.getExtrinsics());
        std::vector<float> inputDistortionCoefficients = inputTransform.getDistortionCoefficients();
        std::vector<float> alignDistortionCoefficients = alignToTransform.getDistortionCoefficients();

        int alignWidth = static_cast<int>(alignToTransform.getSize().first);
        int alignHeight = static_cast<int>(alignToTransform.getSize().second);

        const auto inputToAlignRotation = inputTransform.getRotationMatrixTo(alignToTransform);
        auto translation = inputTransform.getTranslationVectorTo(alignToTransform, false, LengthUnit::MILLIMETER);
        std::vector<float> inputToAlignTranslation = {translation[0], translation[1], translation[2]};

        if(inputDistortionCoefficients.empty()) {
            inputDistortionCoefficients.assign(14, 0.0f);
        }
        int inputWidth = static_cast<int>(inputTransform.getSize().first);
        int inputHeight = static_cast<int>(inputTransform.getSize().second);

        auto inputIntrinsicsMat = dai::matrix::matrix3x3ToCvMat(state.inputIntrinsics);
        auto alignIntrinsicsMat = dai::matrix::matrix3x3ToCvMat(alignSourceIntrinsics);

        auto inputDistortion = dai::matrix::vecToCvMat(inputDistortionCoefficients);
        cv::Mat noDistortion = cv::Mat::zeros(1, static_cast<int>(alignDistortionCoefficients.size()), CV_32FC1);  // No distortion for aligned frame

        auto rotation = dai::matrix::matrix3x3ToCvMat(inputToAlignRotation);
        auto translationMat = dai::matrix::vecToCvMat(inputToAlignTranslation);

        const float translationNorm =
            std::sqrt(inputToAlignTranslation[0] * inputToAlignTranslation[0] + inputToAlignTranslation[1] * inputToAlignTranslation[1]
                      + inputToAlignTranslation[2] * inputToAlignTranslation[2]);
        state.degenerateStereoTransform = translationNorm <= 1e-6f;
        const std::array<std::array<float, 3>, 3> identityRotation = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
        state.rotationOnlyDegenerateTransform = state.degenerateStereoTransform && !dai::matrix::mateq(inputToAlignRotation, identityRotation, 1e-4f);

        cv::Mat rectificationR1;
        cv::Mat rectificationR2;
        if(state.degenerateStereoTransform) {
            rectificationR1 = cv::Mat::eye(3, 3, CV_32FC1);
            rectificationR2 = cv::Mat::eye(3, 3, CV_32FC1);
        } else {
            cv::Size imageSize = cv::Size(inputWidth, inputHeight);
            std::tie(rectificationR1, rectificationR2) = dai::matrix::computeRectificationMatrices(
                inputIntrinsicsMat, inputDistortion, alignIntrinsicsMat, noDistortion, imageSize, rotation, translationMat);
        }

        cv::Mat newRotation;
        cv::Mat newTranslation = cv::Mat::zeros(3, 1, CV_32FC1);
        if(state.rotationOnlyDegenerateTransform) {
            newRotation = rotation.clone();
        } else if(state.degenerateStereoTransform) {
            newRotation = cv::Mat::eye(3, 3, CV_32FC1);
        } else {
            newRotation = rectificationR2 * (rotation * rectificationR1.t());
            newTranslation = rectificationR2 * translationMat.t();
        }

        for(size_t i = 0; i < 3; i++) {
            for(size_t j = 0; j < 3; j++) {
                state.inputToAlignExtrinsics[i][j] = newRotation.at<float>(i, j);
            }
        }
        for(size_t i = 0; i < 3; i++) {
            state.inputToAlignExtrinsics[i][3] = newTranslation.at<float>(i);
        }

        cv::Mat backRotation;
        if(state.rotationOnlyDegenerateTransform) {
            backRotation = rotation.clone();
        } else {
            backRotation = rectificationR2.t();
        }

        state.inputSize = {inputWidth, inputHeight};
        const auto bounds = detail::rectifiedBounds(
            state.inputSize, inputIntrinsicsMat, inputDistortion, rectificationR1, {alignWidth, alignHeight}, alignIntrinsicsMat, backRotation.t(), &logger);
        auto meshSize = bounds.size();
        meshSize.width += meshSize.width % 2;  // Even size: the maps stay valid when the input changes to a chroma-subsampled format
        meshSize.height += meshSize.height % 2;
        auto targetCamMatrix = inputIntrinsicsMat.clone();
        targetCamMatrix.at<float>(0, 2) -= bounds.x;
        targetCamMatrix.at<float>(1, 2) -= bounds.y;
        cv::initUndistortRectifyMap(inputIntrinsicsMat, inputDistortion, rectificationR1, targetCamMatrix, meshSize, CV_32FC1, state.mapX1, state.mapY1);

        if(inputIsDepth) {
            auto tables =
                detail::depthAlignTables(rectificationR1, targetCamMatrix, meshSize, rotation, alignIntrinsicsMat, translationMat, {alignWidth, alignHeight});
            state.rectifiedRayZ = std::move(tables.rectifiedRayZ);
            state.alignedDepthScales = std::move(tables.alignedDepthScales);
            state.alignedDepthOffset = tables.alignedDepthOffset;
            detail::fillDepthShiftLut(state.depthShiftLut, state.inputToAlignExtrinsics[0][3] * state.inputIntrinsics[0][0]);
        }

        meshSize = cv::Size(alignWidth, alignHeight);

        cv::initUndistortRectifyMap(targetCamMatrix, noDistortion, backRotation, alignIntrinsicsMat, meshSize, CV_32FC1, state.mapX2, state.mapY2);

        state.alignWidth = alignWidth;
        state.alignHeight = alignHeight;

    } catch(const std::exception& e) {
        throw std::runtime_error(fmt::format("Failed to prepare rectification maps: {}", e.what()));
    }

    return state;
}

std::shared_ptr<Buffer> buildAlignedOutputMessage(const std::shared_ptr<Buffer>& inputMsg,
                                                  DatatypeEnum inputType,
                                                  const ImgTransformation& targetTransform,
                                                  const ImgFrameRunState& runState,
                                                  bool& warnedAboutDistortion,
                                                  spdlog::async_logger& logger,
                                                  Interpolation interpolation,
                                                  std::pair<cv::Mat, cv::Mat>* shiftMaps = nullptr,
                                                  bool followsDepth = false,
                                                  const GroupViewAlignment* view = nullptr) {
    const auto alignToDistortion = targetTransform.getDistortionCoefficients();
    bool hasDistortion = std::any_of(alignToDistortion.begin(), alignToDistortion.end(), [](float value) { return std::abs(value) > 0.0f; });

    ImgTransformation undistortedTransform = targetTransform;
    if(!alignToDistortion.empty()) {
        undistortedTransform.setDistortionCoefficients(std::vector<float>(alignToDistortion.size(), 0.0f));
    }

    auto warnAboutDistortion = [&]() {
        if(!warnedAboutDistortion && hasDistortion) {
            logger.warn(
                "The input connected to inputAlignTo is distorted. The aligned image / segmentation mask will still be undistorted, meaning it won't be "
                "perfectly aligned.");
            warnedAboutDistortion = true;
        };
    };

    if(inputType == DatatypeEnum::ImgFrame) {
        auto imgFrameInput = castInput<ImgFrame>(inputMsg);

        warnAboutDistortion();

        auto alignedImg = alignImgFrame(*imgFrameInput, runState, false, {0, 0, 0}, interpolation, shiftMaps, followsDepth, view);
        const auto [sourceWidth, sourceHeight] = undistortedTransform.getSourceSize();
        alignedImg->setSourceSize(static_cast<unsigned int>(sourceWidth), static_cast<unsigned int>(sourceHeight));
        if(view) undistortedTransform.addCrop(view->targetRect.x, view->targetRect.y, view->targetRect.width, view->targetRect.height);
        alignedImg->setTransformation(undistortedTransform);
        return alignedImg;
    }

    if(inputType == DatatypeEnum::ImgDetections) {
        auto imgDetectionsInput = castInput<ImgDetections>(inputMsg);
        std::optional<ImgFrame> segMask = imgDetectionsInput->getSegmentationMask();

        auto alignedImg = transformMessage<ImgDetections>(inputMsg, segMask ? undistortedTransform : targetTransform);  // Must overlap the undistorted mask

        if(segMask) {
            warnAboutDistortion();

            auto alignedSegMask = alignImgFrame(*segMask, runState, true, {255, 255, 255});
            alignedImg->setSegmentationMask(*alignedSegMask);
        }

        return alignedImg;
    }

    if(inputType == DatatypeEnum::SpatialImgDetections) {
        auto spatialImgDetectionsInput = castInput<SpatialImgDetections>(inputMsg);
        auto segMask = spatialImgDetectionsInput->getSegmentationMask();

        auto alignedSpatialImgDetections = transformMessage<SpatialImgDetections>(inputMsg, segMask ? undistortedTransform : targetTransform);

        if(segMask) {
            warnAboutDistortion();
            auto alignedSegMask = alignImgFrame(*segMask, runState, true, {255, 255, 255});
            alignedSpatialImgDetections->setSegmentationMask(*alignedSegMask);
        }

        return alignedSpatialImgDetections;
    }

    if(inputType == DatatypeEnum::SegmentationMask) {
        auto segMaskInput = castInput<SegmentationMask>(inputMsg);
        auto segMaskFrame = segMaskInput->getFrame();

        warnAboutDistortion();

        auto alignedSegMaskFrame = alignImgFrame(segMaskFrame, runState, true, {255, 255, 255});

        std::shared_ptr<SegmentationMask> alignedSegMask = std::make_shared<SegmentationMask>();
        alignedSegMask->setMask(*alignedSegMaskFrame);
        alignedSegMask->setTimestamp(segMaskInput->getTimestamp());
        alignedSegMask->setTimestampDevice(segMaskInput->getTimestampDevice());
        alignedSegMask->setSequenceNum(segMaskInput->getSequenceNum());
        alignedSegMask->setTransformation(undistortedTransform);
        alignedSegMask->setLabels(segMaskInput->getLabels());
        return alignedSegMask;
    }

    if(inputType == DatatypeEnum::AprilTags) {
        return transformMessage<AprilTags>(inputMsg, targetTransform);
    }

    if(inputType == DatatypeEnum::Tracklets) {
        return transformMessage<Tracklets>(inputMsg, targetTransform);
    }

    if(inputType == DatatypeEnum::PointCloudData) {
        logger.warn("Alignment of PointCloudData should be handled before PointCloud node creates the message. Returning identity transformation");
        return transformMessage<PointCloudData>(inputMsg, targetTransform);
    }

    if(inputType == DatatypeEnum::Transformable) {                                           // custom python messages
        auto transformableInput = std::dynamic_pointer_cast<TransformableBuffer>(inputMsg);  // Runtime-checked: the tag covers every custom subtype
        if(transformableInput) {
            return transformableInput->transformTo(targetTransform);
        }
    }

    throw std::runtime_error(fmt::format("Unsupported datatype for alignment: {}", static_cast<int>(inputType)));
}

constexpr const char* GROUP_DEPTH_NAME = "depth";
constexpr const char* GROUP_DEPTH_GUIDE_NAME = "depth_guide";

struct GroupDepth {
    std::string name;
    std::shared_ptr<ImgFrame> frame;
    bool isOutput = true;
};

GroupDepth groupDepth(const MessageGroup& group) {
    const auto aligned = group.group.find(GROUP_DEPTH_NAME);
    const auto guide = group.group.find(GROUP_DEPTH_GUIDE_NAME);
    if(aligned != group.group.end() && guide != group.group.end()) {
        throw std::runtime_error(fmt::format("Align MessageGroup has both '{}' and '{}': send only one depth frame", GROUP_DEPTH_NAME, GROUP_DEPTH_GUIDE_NAME));
    }
    const bool isOutput = guide == group.group.end();
    const auto entry = isOutput ? aligned : guide;
    auto depth = entry == group.group.end() ? nullptr : std::dynamic_pointer_cast<ImgFrame>(entry->second);
    if(!depth || depth->getType() != ImgFrame::Type::RAW16) {
        throw std::runtime_error(
            fmt::format("Align MessageGroup requires a RAW16 '{}' or '{}' ImgFrame in millimeters", GROUP_DEPTH_NAME, GROUP_DEPTH_GUIDE_NAME));
    }
    return {entry->first, depth, isOutput};
}

bool isViewOfDepthSensor(const ImgTransformation& view, const ImgTransformation& depth) {
    return matrix::mateq(view.getSourceIntrinsicMatrix(), depth.getSourceIntrinsicMatrix()) && view.getDistortionModel() == depth.getDistortionModel()
           && view.getDistortionCoefficients() == depth.getDistortionCoefficients() && view.getExtrinsics().isEqualExtrinsics(depth.getExtrinsics())
           && view.getSourceSize() == depth.getSourceSize();
}

std::pair<cv::Mat, cv::Mat> viewRectificationMaps(const ImgFrameRunState& state, const std::array<std::array<float, 3>, 3>& depthToView) {
    cv::Mat depthPixels;
    cv::merge(std::vector<cv::Mat>{state.mapX1, state.mapY1}, depthPixels);
    cv::Mat viewPixels;
    cv::perspectiveTransform(depthPixels, viewPixels, dai::matrix::matrix3x3ToCvMat(depthToView));
    std::vector<cv::Mat> planes;
    cv::split(viewPixels, planes);
    return {planes[0], planes[1]};
}

cv::Rect viewTargetRect(const ImgFrameRunState& state, const std::pair<cv::Mat, cv::Mat>& viewMaps, cv::Size viewSize) {
    cv::Mat viewX;
    cv::Mat viewY;
    cv::remap(viewMaps.first, viewX, state.mapX2, state.mapY2, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(-1));
    cv::remap(viewMaps.second, viewY, state.mapX2, state.mapY2, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(-1));
    const cv::Mat covered = (viewX > -0.5f) & (viewX < viewSize.width - 0.5f) & (viewY > -0.5f) & (viewY < viewSize.height - 0.5f);
    return cv::boundingRect(covered);
}

cv::Rect withEvenSize(cv::Rect rect, cv::Size bounds) {
    if(rect.width % 2 != 0) {
        if(rect.br().x == bounds.width) --rect.x;
        ++rect.width;
    }
    if(rect.height % 2 != 0) {
        if(rect.br().y == bounds.height) --rect.y;
        ++rect.height;
    }
    return rect;
}

std::shared_ptr<MessageGroup> alignGroup(MessageGroup& group,
                                         const ImgTransformation& target,
                                         const ImgFrameRunState& state,
                                         GroupViewCache& viewCache,
                                         bool& warnedAboutDistortion,
                                         spdlog::async_logger& logger,
                                         Interpolation interpolation) {
    const auto groupedDepth = groupDepth(group);
    const auto& depth = groupedDepth.frame;
    const auto& source = depth->transformation;
    const auto [targetWidth, targetHeight] = target.getSize();
    for(const auto& entry : group.group) {
        const auto frame = std::dynamic_pointer_cast<ImgFrame>(entry.second);
        if(!frame || alignFrameTypeBytesPerPixel(frame->getType()) <= 0 || frame->getType() == ImgFrame::Type::NV21) {
            throw std::runtime_error(fmt::format("Align MessageGroup entry '{}' must be a supported ImgFrame", entry.first));
        }
        const auto width = frame->getWidth();
        const auto height = frame->getHeight();
        if(width == 0 || height == 0 || width >= 32767 || height >= 32767) {
            throw std::runtime_error("Align MessageGroup dimensions must be between 1 and 32766");
        }
        if(frame->transformation.getSize() != std::pair<size_t, size_t>(width, height)) {
            throw std::runtime_error(fmt::format("Align MessageGroup entry '{}' has a transformation of a different size than the frame", entry.first));
        }
        if(!isViewOfDepthSensor(frame->transformation, source)) {
            throw std::runtime_error(fmt::format(
                "Align MessageGroup entry '{}' must be a view (the same pixel grid, a crop or a resize) of the sensor of depth: the same source intrinsics, "
                "extrinsics, distortion and source size",
                entry.first));
        }
        const auto layout = frame->getFrame();
        const size_t required = (layout.rows - 1) * layout.step[0] + layout.cols * layout.elemSize();
        if(required > frame->getData().size()) {
            throw std::runtime_error("Align MessageGroup frame buffer is smaller than its strided layout");
        }
        if(alignFrameTypeBytesPerPixel(frame->getType()) == 1.5f
           && ((width % 2) != 0 || (height % 2) != 0 || (targetWidth % 2) != 0 || (targetHeight % 2) != 0)) {
            throw std::runtime_error("Align MessageGroup YUV frames require even dimensions");
        }
    }
    std::pair<cv::Mat, cv::Mat> shiftMaps;
    auto output = std::make_shared<MessageGroup>();
    output->setBufferMetadataFrom(&group);
    output->setTimestampSource(group.getTimestampSource());
    const auto alignedDepth = buildAlignedOutputMessage(depth, DatatypeEnum::ImgFrame, target, state, warnedAboutDistortion, logger, interpolation, &shiftMaps);
    if(groupedDepth.isOutput) output->add(groupedDepth.name, alignedDepth);
    GroupViewCache usedViews;
    for(const auto& entry : group.group) {
        if(entry.first == groupedDepth.name) continue;
        const auto frame = std::static_pointer_cast<ImgFrame>(entry.second);
        std::optional<GroupViewAlignment> view;
        if(!frame->transformation.isEqualTransformation(source)) {
            const auto depthToView = matrix::matMul(frame->transformation.getMatrix(), source.getMatrixInv());
            auto cached = viewCache.find(entry.first);
            const cv::Size viewSize(static_cast<int>(frame->getWidth()), static_cast<int>(frame->getHeight()));
            GroupViewMaps maps;
            if(cached != viewCache.end() && cached->second.depthToView == depthToView && cached->second.viewSize == viewSize) {
                maps = std::move(cached->second);
            } else {
                maps.depthToView = depthToView;
                maps.viewSize = viewSize;
                maps.maps = viewRectificationMaps(state, depthToView);
                maps.targetRect = viewTargetRect(state, maps.maps, viewSize);
            }
            const auto& used = usedViews.insert_or_assign(entry.first, std::move(maps)).first->second;
            if(used.targetRect.empty()) {
                throw std::runtime_error(fmt::format("Align MessageGroup entry '{}' does not cover any pixel of the inputAlignTo frame", entry.first));
            }
            const bool chromaSubsampled = alignFrameTypeBytesPerPixel(frame->getType()) == 1.5f;
            view.emplace(GroupViewAlignment{
                used.maps,
                chromaSubsampled ? withEvenSize(used.targetRect, cv::Size(static_cast<int>(targetWidth), static_cast<int>(targetHeight))) : used.targetRect});
        }
        output->add(entry.first,
                    buildAlignedOutputMessage(
                        frame, DatatypeEnum::ImgFrame, target, state, warnedAboutDistortion, logger, interpolation, &shiftMaps, true, view ? &*view : nullptr));
    }
    viewCache = std::move(usedViews);
    return output;
}

}  // namespace

void Align::run() {
    auto& logger = pimpl->logger;

    auto latestConfig = initialConfig;
    bool warnedAboutDistortion = false;

    ImgTransformation inputTransform;
    ImgTransformation alignToTransform;
    GroupViewCache groupViewCache;
    ImgFrameRunState runState;
    bool initialized = false;
    bool runStateValid = false;

    while(mainLoop()) {
        std::shared_ptr<Buffer> inputMsg = nullptr;
        std::shared_ptr<Buffer> alignToMsg = nullptr;
        std::shared_ptr<AlignConfig> inConfig = nullptr;

        {
            auto blockEvent = this->inputBlockEvent();

            inputMsg = input.get<Buffer>();
            if(!initialized) {
                alignToMsg = inputAlignTo.get<Buffer>();
            } else {
                alignToMsg = inputAlignTo.getWaitForMessage() ? inputAlignTo.get<Buffer>() : inputAlignTo.tryGet<Buffer>();
            }

            inConfig = inputConfig.getWaitForMessage() ? inputConfig.get<AlignConfig>() : inputConfig.tryGet<AlignConfig>();
        }
        auto tStart = std::chrono::steady_clock::now();

        if(inConfig) latestConfig = inConfig;

        ImgTransformation newAlignToTransform = alignToTransform;
        if(alignToMsg) {
            const DatatypeEnum alignToDatatype = classifyInputDatatype(alignToMsg);
            newAlignToTransform = extractTransformationFromBuffer(alignToMsg, alignToDatatype, *logger);
        }
        const auto group = std::dynamic_pointer_cast<MessageGroup>(inputMsg);
        const std::shared_ptr<Buffer> geometry = group ? groupDepth(*group).frame : inputMsg;
        const DatatypeEnum inputDatatype = classifyInputDatatype(geometry);
        ImgTransformation newInputTransform = extractTransformationFromBuffer(geometry, inputDatatype, *logger);

        const bool transformChanged =
            !initialized || !alignToTransform.isEqualTransformation(newAlignToTransform) || !inputTransform.isEqualTransformation(newInputTransform);

        if(isFrameLikeDatatype(inputDatatype)) {
            const bool inputIsDepth = inputDatatype == DatatypeEnum::ImgFrame && castInput<ImgFrame>(geometry)->getType() == ImgFrame::Type::RAW16;
            if(!runStateValid || transformChanged || runState.inputIsDepth != inputIsDepth) {
                if(runStateValid) {
                    logger->info("Input or alignTo transformation changed, updating rectification maps.");
                }
                runState = prepareRectificationMatrices(newInputTransform, newAlignToTransform, *logger, inputIsDepth);
                runStateValid = true;
                warnedAboutDistortion = false;
                groupViewCache.clear();
            }
            const int previousShiftFactor = runState.shiftFactor;
            updateShiftFactor(runState, latestConfig->staticDepthPlane);
            if(runState.shiftFactor != previousShiftFactor) groupViewCache.clear();
        } else if(transformChanged) {
            runStateValid = false;  // Non-frame messages do not use the maps; the next frame rebuilds them from the transforms stored below.
        }

        alignToTransform = newAlignToTransform;
        inputTransform = newInputTransform;
        initialized = true;

        std::shared_ptr<Buffer> alignedInputMsg;
        if(group) {
            alignedInputMsg = alignGroup(*group, alignToTransform, runState, groupViewCache, warnedAboutDistortion, *logger, properties.interpolation);
        } else {
            alignedInputMsg =
                buildAlignedOutputMessage(inputMsg, inputDatatype, alignToTransform, runState, warnedAboutDistortion, *logger, properties.interpolation);
        }

        auto tStop = std::chrono::steady_clock::now();
        auto runtime = std::chrono::duration_cast<std::chrono::milliseconds>(tStop - tStart).count();
        logger->trace("Generic align step took {} ms", runtime);

        {
            auto blockEvent = this->outputBlockEvent();
            outputAligned.send(alignedInputMsg);
            passthroughInput.send(inputMsg);
        }
    }
}

#endif  // DEPTHAI_HAVE_OPENCV_SUPPORT

}  // namespace node
}  // namespace dai
