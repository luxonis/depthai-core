#include "depthai/pipeline/node/Align.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "common/ImgTransformations.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/utility/ImageAlignDepth.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Remap.hpp"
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
#include "pipeline/utilities/Alignment/AlignGroup.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"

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

using Matrix3x3f = detail::Matrix3x3f;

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

using dai::detail::doublesOf;
using dai::detail::product;
using dai::detail::productTransposedB;
using dai::detail::transposed;

struct CachedFrameMap {
    int map = 0;
    imgproc::Interp interp = imgproc::Interp::Nearest;
    imgproc::BorderValue border{};
    detail::FrameMap frameMap;
};

struct ImgFrameRunState {
    bool inputIsDepth = false;
    std::vector<float> depthShiftLut =
        std::vector<float>(detail::kDepthShiftLutSize);  // One entry per RAW16 depth; heap, since 256 KB on the stack overflows small thread stacks
    std::vector<float> rectifiedRayZ, alignedDepthScales;
    float alignedDepthOffset = 0.0f;
    bool degenerateStereoTransform = false;
    bool rotationOnlyDegenerateTransform = false;
    std::array<std::array<float, 4>, 4> inputToAlignExtrinsics = {};
    uint16_t staticDepthPlane = 0;
    int alignWidth = 0;
    int alignHeight = 0;

    imgproc::Size inputSize;
    imgproc::Size rectifiedSize;
    Matrix3x3f inputIntrinsics{}, rectificationR1{}, rectifiedIntrinsics{};
    std::vector<float> inputDistortion;
    imgproc::Image mapX1, mapY1;
    imgproc::Image mapX2, mapY2;
    std::vector<CachedFrameMap> frameMaps;

    detail::FrameMap& frameMap(int map, imgproc::Interp interp, const imgproc::BorderValue& border) {
        for(auto& cached : frameMaps) {
            if(cached.map == map && cached.interp == interp && cached.border == border) return cached.frameMap;
        }
        detail::FrameMapOptions options;
        options.interp = interp;
        options.border = border;
        const auto& x = map == 1 ? mapX1 : mapX2;
        const auto& y = map == 1 ? mapY1 : mapY2;
        frameMaps.push_back({map, interp, border, detail::FrameMap(x.view(), y.view(), options)});
        return frameMaps.back().frameMap;
    }
};

struct ShiftMaps {
    imgproc::Image x, y;
    bool empty() const {
        return x.width() == 0;
    }
};

float alignFrameTypeBytesPerPixel(ImgFrame::Type type) {
    if(type == ImgFrame::Type::YUV420p || type == ImgFrame::Type::NV12 || type == ImgFrame::Type::NV21) {
        return 1.5f;
    }
    if(type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8) {
        return 1.0f;
    }
    if(type == ImgFrame::Type::RAW16 || type == ImgFrame::Type::GRAYF16) {
        return 2.0f;
    }
    if(type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i || type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p) {
        return 3.0f;
    }
    return 0.0f;
}

void shiftRectifiedMap(ImgFrameRunState& state, uint16_t staticDepthPlane) {
    auto shiftedProjection = state.rectifiedIntrinsics;  // Shift the projection, not mapX1: after rotation rectified X/Y can map to both source axes
    if(staticDepthPlane != 0) {
        shiftedProjection[0][2] += state.inputToAlignExtrinsics[0][3] * state.rectifiedIntrinsics[0][0] / static_cast<float>(staticDepthPlane);
        shiftedProjection[1][2] += state.inputToAlignExtrinsics[1][3] * state.rectifiedIntrinsics[1][1] / static_cast<float>(staticDepthPlane);
    }
    if(state.mapX1.width() != state.rectifiedSize.width || state.mapX1.height() != state.rectifiedSize.height) {
        state.mapX1 = imgproc::Image(state.rectifiedSize.width, state.rectifiedSize.height, imgproc::Elem::F32, 1);
        state.mapY1 = imgproc::Image(state.rectifiedSize.width, state.rectifiedSize.height, imgproc::Elem::F32, 1);
    }
    detail::initRectifyMap(detail::toMat3(state.inputIntrinsics),
                           doublesOf(state.inputDistortion),
                           detail::toMat3(state.rectificationR1),
                           detail::toMat3(shiftedProjection),
                           state.mapX1.view(),
                           state.mapY1.view());
    state.frameMaps.erase(std::remove_if(state.frameMaps.begin(), state.frameMaps.end(), [](const CachedFrameMap& cached) { return cached.map == 1; }),
                          state.frameMaps.end());
    state.staticDepthPlane = staticDepthPlane;
}

void shiftDepthImg(const ImgFrame& input, ImgFrame& output, const ImgFrameRunState& state, ShiftMaps* shiftMaps = nullptr) {
    const int width = input.getWidth();
    const int height = input.getHeight();
    const auto source = imgproc::planeView(input, 0);
    const auto destination = imgproc::planeView(output, 0);
    const bool shiftPositive = state.inputToAlignExtrinsics[0][3] > 0;
    if(shiftMaps && (shiftMaps->x.width() != width || shiftMaps->x.height() != height)) {
        shiftMaps->x = imgproc::Image(width, height, imgproc::Elem::F32, 1);
        shiftMaps->y = imgproc::Image(width, height, imgproc::Elem::F32, 1);
    }
    const auto mapX = shiftMaps ? shiftMaps->x.view() : imgproc::ImageView();
    const auto mapY = shiftMaps ? shiftMaps->y.view() : imgproc::ImageView();
    detail::ImageAlignCpuParallelFor{}(
        detail::RowRange(0, height),
        [&](const detail::RowRange& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                const auto* row = source.row<uint16_t>(y);
                auto* aligned = destination.row<uint16_t>(y);
                std::fill_n(aligned, width, 0);
                auto* sourceX = shiftMaps ? mapX.row<float>(y) : nullptr;
                auto* sourceY = shiftMaps ? mapY.row<float>(y) : nullptr;
                if(shiftMaps) {
                    std::fill_n(sourceX, width, -1.0f);
                    std::fill_n(sourceY, width, -1.0f);
                }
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
        std::max(1.0, static_cast<double>(width) * height * 8.0 / 16384.0));
}

std::shared_ptr<ImgFrame> makeRemapTarget(const ImgFrame& source, int width, int height, uint32_t dataSize) {
    auto frame = std::make_shared<ImgFrame>();
    frame->data = std::make_shared<imgproc::UninitMemory>(dataSize);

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

imgproc::BorderValue planeBorder(ImgFrame::Type type, const imgproc::BorderValue& border) {
    return type == ImgFrame::Type::RGB888p ? imgproc::BorderValue{border[2], border[1], border[0], border[3]} : border;
}

void remapAlignFrame(const ImgFrame& src, ImgFrame& dst, detail::FrameMap& map) {
    if(src.getType() == ImgFrame::Type::RGB888p || src.getType() == ImgFrame::Type::BGR888p) {
        ImgFrame source = src;
        const auto planeSize = src.getStride() * src.getHeight();
        source.fb.p2Offset = src.fb.p2Offset > src.fb.p1Offset ? src.fb.p2Offset : src.fb.p1Offset + planeSize;
        source.fb.p3Offset = src.fb.p3Offset > src.fb.p2Offset ? src.fb.p3Offset : src.fb.p1Offset + 2 * planeSize;
        detail::remapFrame(source, dst, map);
        return;
    }
    if(src.getType() != ImgFrame::Type::NV21) {
        detail::remapFrame(src, dst, map);
        return;
    }
    ImgFrame source = src, target = dst;
    source.setType(ImgFrame::Type::YUV420p);
    target.setType(ImgFrame::Type::YUV420p);
    detail::remapFrame(source, target, map);
}

std::shared_ptr<ImgFrame> alignImgFrame(const ImgFrame& inputImg,
                                        ImgFrameRunState& state,
                                        bool isSegmentationMask,
                                        std::array<uint8_t, 3> bgColorRgb,
                                        Interpolation interpolation = Interpolation::AUTO,
                                        ShiftMaps* shiftMaps = nullptr,
                                        bool followsDepth = false) {
    const imgproc::BorderValue bgColor{static_cast<double>(bgColorRgb[0]), static_cast<double>(bgColorRgb[1]), static_cast<double>(bgColorRgb[2]), 0.0};

    const ImgFrame::Type inputFrameType = inputImg.getType();
    const float inputFrameBpp = alignFrameTypeBytesPerPixel(inputFrameType);
    if(inputFrameBpp <= 0.0f) {
        throw std::runtime_error(fmt::format("Frame type '{}' is not supported in Align", static_cast<int>(inputFrameType)));
    }

    const int width = static_cast<int>(inputImg.getWidth());
    const int height = static_cast<int>(inputImg.getHeight());
    if(imgproc::Size{width, height} != state.inputSize) {
        throw std::runtime_error(fmt::format("Input frame size {}x{} does not match the size {}x{} the rectification maps were computed for",
                                             width,
                                             height,
                                             state.inputSize.width,
                                             state.inputSize.height));
    }

    const int rectifiedWidth = state.mapX1.width();
    const int rectifiedHeight = state.mapX1.height();
    const auto frameSize = static_cast<uint32_t>(roundf(rectifiedWidth * rectifiedHeight * inputFrameBpp));
    const auto outFrameSize = static_cast<uint32_t>(roundf(state.alignWidth * state.alignHeight * inputFrameBpp));

    auto interp = imgproc::Interp::Nearest;
    switch(interpolation) {
        case Interpolation::AUTO:
            if(inputFrameBpp == 1.5f) interp = imgproc::Interp::Linear;
            break;
        case Interpolation::NEAREST_NEIGHBOR:
            break;
        case Interpolation::BILINEAR:
            interp = imgproc::Interp::Linear;
            break;
        case Interpolation::BICUBIC:
            interp = imgproc::Interp::Cubic;
            break;
        default:
            throw std::invalid_argument("Unsupported Align interpolation");
    }
    if(isSegmentationMask || inputFrameType == ImgFrame::Type::RAW16) interp = imgproc::Interp::Nearest;
    const auto border = planeBorder(inputFrameType, bgColor);

    const bool followsGroupDepthShift = followsDepth && shiftMaps != nullptr;
    const bool isDepth = state.inputIsDepth && !isSegmentationMask && !followsDepth;

    auto rectified = makeRemapTarget(inputImg, rectifiedWidth, rectifiedHeight, frameSize);
    remapAlignFrame(inputImg, *rectified, state.frameMap(1, interp, border));

    auto warp2Input = rectified;
    if(followsGroupDepthShift) {
        const bool groupDepthShifted = !shiftMaps->empty();
        if(groupDepthShifted) {
            auto shifted = makeRemapTarget(inputImg, rectifiedWidth, rectifiedHeight, frameSize);
            detail::FrameMapOptions options;
            options.interp = imgproc::Interp::Nearest;
            options.border = border;
            auto shiftMap = detail::FrameMap::convertEachCall(shiftMaps->x.view(), shiftMaps->y.view(), options);
            remapAlignFrame(*rectified, *shifted, shiftMap);
            warp2Input = shifted;
        }
    } else if(isDepth && state.staticDepthPlane == 0 && !state.degenerateStereoTransform) {
        auto shifted = makeRemapTarget(inputImg, rectifiedWidth, rectifiedHeight, frameSize);
        shiftDepthImg(*rectified, *shifted, state, shiftMaps);
        warp2Input = shifted;
    }

    auto alignedImg = makeRemapTarget(inputImg, state.alignWidth, state.alignHeight, outFrameSize);
    remapAlignFrame(*warp2Input, *alignedImg, state.frameMap(2, interp, border));
    if(isDepth) {
        const auto frame = imgproc::planeView(*alignedImg, 0);
        impl::imageAlignConvertDepth(
            frame.data(), frame.width(), frame.height(), static_cast<int>(frame.stride()), state.alignedDepthScales.data(), state.alignedDepthOffset);
    }

    return alignedImg;
}

ImgFrameRunState prepareRectificationMatrices(const ImgTransformation& inputTransform,
                                              const ImgTransformation& alignToTransform,
                                              uint16_t staticDepthPlane,
                                              spdlog::async_logger& logger,
                                              bool inputIsDepth) {
    ImgFrameRunState state;
    state.inputIsDepth = inputIsDepth;
    try {
        std::array<std::array<float, 3>, 3> alignSourceIntrinsics = alignToTransform.getIntrinsicMatrix();
        state.inputToAlignExtrinsics = inputTransform.getExtrinsics().getExtrinsicsTransformationTo(alignToTransform.getExtrinsics());
        std::vector<float> inputDistortionCoefficients = inputTransform.getDistortionCoefficients();
        std::vector<float> alignDistortionCoefficients = alignToTransform.getDistortionCoefficients();

        int alignWidth = static_cast<int>(alignToTransform.getSize().first);
        int alignHeight = static_cast<int>(alignToTransform.getSize().second);

        const auto inputToAlignRotation = inputTransform.getRotationMatrixTo(alignToTransform);
        const auto translation = inputTransform.getTranslationVectorTo(alignToTransform, false, LengthUnit::MILLIMETER);

        if(inputDistortionCoefficients.empty()) {
            inputDistortionCoefficients.assign(14, 0.0f);
        }
        int inputWidth = static_cast<int>(inputTransform.getSize().first);
        int inputHeight = static_cast<int>(inputTransform.getSize().second);

        const auto inputIntrinsics = inputTransform.getIntrinsicMatrix();
        const std::vector<float> noDistortion(alignDistortionCoefficients.size(), 0.0f);  // No distortion for aligned frame

        const float translationNorm = std::sqrt(translation[0] * translation[0] + translation[1] * translation[1] + translation[2] * translation[2]);
        state.degenerateStereoTransform = translationNorm <= 1e-6f;
        const std::array<std::array<float, 3>, 3> identityRotation = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
        state.rotationOnlyDegenerateTransform = state.degenerateStereoTransform && !dai::matrix::mateq(inputToAlignRotation, identityRotation, 1e-4f);

        Matrix3x3f rectificationR1 = identityRotation;
        Matrix3x3f rectificationR2 = identityRotation;
        if(!state.degenerateStereoTransform) {
            const auto rectification = detail::computeRectificationMatrices(inputIntrinsics,
                                                                            inputDistortionCoefficients,
                                                                            alignSourceIntrinsics,
                                                                            noDistortion,
                                                                            {inputWidth, inputHeight},
                                                                            inputToAlignRotation,
                                                                            translation);
            rectificationR1 = rectification.r1;
            rectificationR2 = rectification.r2;
        }

        Matrix3x3f newRotation = identityRotation;
        std::array<float, 3> newTranslation{};
        if(state.rotationOnlyDegenerateTransform) {
            newRotation = inputToAlignRotation;
        } else if(!state.degenerateStereoTransform) {
            newRotation = product(rectificationR2, productTransposedB(inputToAlignRotation, rectificationR1));
            newTranslation = productTransposedB(rectificationR2, translation);
        }

        for(size_t i = 0; i < 3; i++) {
            for(size_t j = 0; j < 3; j++) {
                state.inputToAlignExtrinsics[i][j] = newRotation[i][j];
            }
        }
        for(size_t i = 0; i < 3; i++) {
            state.inputToAlignExtrinsics[i][3] = newTranslation[i];
        }

        const Matrix3x3f backRotation = state.rotationOnlyDegenerateTransform ? inputToAlignRotation : transposed(rectificationR2);

        state.inputSize = {inputWidth, inputHeight};
        const auto rectifiedK = detail::toMatrix3x3f(detail::rectifiedCameraMatrix(detail::toMat3(inputIntrinsics)));
        const auto bounds = detail::rectifiedBounds(state.inputSize,
                                                    detail::toMat3(inputIntrinsics),
                                                    doublesOf(inputDistortionCoefficients),
                                                    detail::toMat3(rectificationR1),
                                                    {alignWidth, alignHeight},
                                                    detail::toMat3(alignSourceIntrinsics),
                                                    detail::toMat3(transposed(backRotation)),
                                                    &logger,
                                                    detail::toMat3(rectifiedK));
        auto meshSize = bounds.size();
        meshSize.width += meshSize.width % 2;  // Even size: the maps stay valid when the input changes to a chroma-subsampled format
        meshSize.height += meshSize.height % 2;
        auto targetCamMatrix = rectifiedK;
        targetCamMatrix[0][2] -= bounds.x;
        targetCamMatrix[1][2] -= bounds.y;
        state.inputIntrinsics = inputIntrinsics;
        state.inputDistortion = inputDistortionCoefficients;
        state.rectificationR1 = rectificationR1;
        state.rectifiedIntrinsics = targetCamMatrix;
        state.rectifiedSize = meshSize;

        if(inputIsDepth) {
            auto tables = detail::depthAlignTables(
                rectificationR1, targetCamMatrix, meshSize, inputToAlignRotation, alignSourceIntrinsics, translation, {alignWidth, alignHeight});
            state.rectifiedRayZ = std::move(tables.rectifiedRayZ);
            state.alignedDepthScales = std::move(tables.alignedDepthScales);
            state.alignedDepthOffset = tables.alignedDepthOffset;
            detail::fillDepthShiftLut(state.depthShiftLut, state.inputToAlignExtrinsics[0][3] * targetCamMatrix[0][0]);
        }

        state.mapX2 = imgproc::Image(alignWidth, alignHeight, imgproc::Elem::F32, 1);
        state.mapY2 = imgproc::Image(alignWidth, alignHeight, imgproc::Elem::F32, 1);
        const auto newCamera = detail::toMat3(alignSourceIntrinsics).values();
        imgproc::UndistortMaps maps;
        maps.x = state.mapX2.view();
        maps.y = state.mapY2.view();
        imgproc::initUndistortRectifyMap(
            {detail::toMat3(targetCamMatrix), doublesOf(noDistortion), detail::toMat3(backRotation), {newCamera.begin(), newCamera.end()}}, maps);

        state.alignWidth = alignWidth;
        state.alignHeight = alignHeight;
        shiftRectifiedMap(state, staticDepthPlane);

    } catch(const std::exception& e) {
        throw std::runtime_error(fmt::format("Failed to prepare rectification maps: {}", e.what()));
    }

    return state;
}

std::shared_ptr<Buffer> buildAlignedOutputMessage(const std::shared_ptr<Buffer>& inputMsg,
                                                  DatatypeEnum inputType,
                                                  const ImgTransformation& targetTransform,
                                                  ImgFrameRunState& runState,
                                                  bool& warnedAboutDistortion,
                                                  spdlog::async_logger& logger,
                                                  Interpolation interpolation,
                                                  ShiftMaps* shiftMaps = nullptr,
                                                  bool followsDepth = false) {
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

        auto alignedImg = alignImgFrame(*imgFrameInput, runState, false, {0, 0, 0}, interpolation, shiftMaps, followsDepth);
        const auto [sourceWidth, sourceHeight] = undistortedTransform.getSourceSize();
        alignedImg->setSourceSize(static_cast<unsigned int>(sourceWidth), static_cast<unsigned int>(sourceHeight));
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

std::shared_ptr<MessageGroup> alignGroup(MessageGroup& group,
                                         const ImgTransformation& target,
                                         ImgFrameRunState& state,
                                         bool& warnedAboutDistortion,
                                         spdlog::async_logger& logger,
                                         Interpolation interpolation) {
    const auto depth = detail::alignGroupDepth(group);
    detail::validateAlignGroup(group, *depth, target);
    ShiftMaps shiftMaps;
    auto output = std::make_shared<MessageGroup>();
    output->setBufferMetadataFrom(&group);
    output->setTimestampSource(group.getTimestampSource());
    output->add(detail::kAlignGroupDepthName,
                buildAlignedOutputMessage(depth, DatatypeEnum::ImgFrame, target, state, warnedAboutDistortion, logger, interpolation, &shiftMaps));
    for(const auto& entry : group.group) {
        if(entry.first == detail::kAlignGroupDepthName) continue;
        output->add(entry.first,
                    buildAlignedOutputMessage(std::static_pointer_cast<ImgFrame>(entry.second),
                                              DatatypeEnum::ImgFrame,
                                              target,
                                              state,
                                              warnedAboutDistortion,
                                              logger,
                                              interpolation,
                                              &shiftMaps,
                                              true));
    }
    return output;
}

}  // namespace

void Align::run() {
    auto& logger = pimpl->logger;

    auto latestConfig = initialConfig;
    bool warnedAboutDistortion = false;

    ImgTransformation inputTransform;
    ImgTransformation alignToTransform;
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
        const std::shared_ptr<Buffer> geometry = group ? detail::alignGroupDepth(*group) : inputMsg;
        const DatatypeEnum inputDatatype = classifyInputDatatype(geometry);
        ImgTransformation newInputTransform = extractTransformationFromBuffer(geometry, inputDatatype, *logger);

        const bool transformChanged =
            !initialized || !alignToTransform.isEqualTransformation(newAlignToTransform) || !inputTransform.isEqualTransformation(newInputTransform);

        if(transformChanged) warnedAboutDistortion = false;
        if(isFrameLikeDatatype(inputDatatype)) {
            const bool inputIsDepth = inputDatatype == DatatypeEnum::ImgFrame && castInput<ImgFrame>(geometry)->getType() == ImgFrame::Type::RAW16;
            if(!runStateValid || transformChanged || runState.inputIsDepth != inputIsDepth) {
                if(runStateValid) {
                    logger->info("Input or alignTo transformation changed, updating rectification maps.");
                }
                runState = prepareRectificationMatrices(newInputTransform, newAlignToTransform, latestConfig->staticDepthPlane, *logger, inputIsDepth);
                runStateValid = true;
            } else if(runState.staticDepthPlane != latestConfig->staticDepthPlane) {
                shiftRectifiedMap(runState, latestConfig->staticDepthPlane);
            }
        } else if(transformChanged) {
            runStateValid = false;  // Non-frame messages do not use the maps; the next frame rebuilds them from the transforms stored below.
        }

        alignToTransform = newAlignToTransform;
        inputTransform = newInputTransform;
        initialized = true;

        std::shared_ptr<Buffer> alignedInputMsg;
        if(group) {
            alignedInputMsg = alignGroup(*group, alignToTransform, runState, warnedAboutDistortion, *logger, properties.interpolation);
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
