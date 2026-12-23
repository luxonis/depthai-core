#include "depthai/pipeline/node/ImageAlign.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "depthai/utility/ImageAlignDepth.hpp"
#include "imgproc/Arith.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Remap.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"

namespace dai {
namespace node {

static constexpr const bool PRINT_DEBUG = false;

ImageAlignProperties& ImageAlign::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

ImageAlign& ImageAlign::setOutputSize(int alignWidth, int alignHeight) {
    properties.alignWidth = alignWidth;
    properties.alignHeight = alignHeight;
    return *this;
}
ImageAlign& ImageAlign::setOutKeepAspectRatio(bool keep) {
    properties.outKeepAspectRatio = keep;
    return *this;
}

ImageAlign& ImageAlign::setInterpolation(Interpolation interp) {
    properties.interpolation = interp;
    return *this;
}

ImageAlign& ImageAlign::setNumShaves(int numShaves) {
    properties.numShaves = numShaves;
    return *this;
}

ImageAlign& ImageAlign::setNumFramesPool(int numFramesPool) {
    properties.numFramesPool = numFramesPool;
    return *this;
}

ImageAlign& ImageAlign::setBackend(Backend backend) {
    switch(backend) {
        case Backend::CPU:
        case Backend::GPU:
        case Backend::AUTO:
        case Backend::HW:
            properties.backend = backend;
            return *this;
    }
    throw std::invalid_argument("Unknown ImageAlign backend");
}

ImageAlign::Backend ImageAlign::getBackend() const {
    return properties.backend;
}

void ImageAlign::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool ImageAlign::runOnHost() const {
    return runOnHostVar;
}

#if !defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
void ImageAlign::run() {
    throw std::runtime_error("ImageAlign node requires OpenCV support to run. Please enable OpenCV support in your build configuration.");
}
#else  // DEPTHAI_HAVE_OPENCV_SUPPORT

namespace {

using Matrix3x3f = dai::detail::Matrix3x3f;

using dai::detail::doublesOf;
using dai::detail::product;
using dai::detail::productTransposedB;
using dai::detail::transposed;

void initUndistortMap(const Matrix3x3f& camera,
                      const std::vector<float>& distortion,
                      const Matrix3x3f& rotation,
                      const Matrix3x3f& newCamera,
                      imgproc::Size size,
                      imgproc::Image& mapX,
                      imgproc::Image& mapY) {
    mapX = imgproc::Image(size.width, size.height, imgproc::Elem::F32, 1);
    mapY = imgproc::Image(size.width, size.height, imgproc::Elem::F32, 1);
    const auto target = dai::detail::toMat3(newCamera).values();
    imgproc::UndistortMaps maps;
    maps.x = mapX.view();
    maps.y = mapY.view();
    imgproc::initUndistortRectifyMap({dai::detail::toMat3(camera), doublesOf(distortion), dai::detail::toMat3(rotation), {target.begin(), target.end()}}, maps);
}

struct DepthLoopParallelFor {
    template <typename Range, typename Body>
    void operator()(const Range& range, const Body& body, double stripes) const {
        detail::ImageAlignCpuParallelFor{}(range, body, stripes * 8.0);
    }
};

const int32_t* offsetsOf(const imgproc::GatherMap& map) {
    return map.view().offsets.row<int32_t>(0);
}

void yv12Views(uint8_t* data, int width, int height, imgproc::ImageView& y, imgproc::ImageView& u, imgproc::ImageView& v) {
    const auto lumaBytes = static_cast<size_t>(width) * height;
    const auto chromaBytes = static_cast<size_t>(width / 2) * (height / 2);
    y = imgproc::ImageView::wrap(data, lumaBytes, width, height, width, imgproc::Elem::U8, 1);
    v = imgproc::ImageView::wrap(data + lumaBytes, chromaBytes, width / 2, height / 2, width / 2, imgproc::Elem::U8, 1);
    u = imgproc::ImageView::wrap(data + lumaBytes + chromaBytes, chromaBytes, width / 2, height / 2, width / 2, imgproc::Elem::U8, 1);
}

void remapNv12AsYv12(const imgproc::ConstImageView& y,
                     const imgproc::ConstImageView& uv,
                     uint8_t* output,
                     int outputWidth,
                     int outputHeight,
                     dai::detail::FrameMap& map,
                     imgproc::Image& sourceBgr,
                     imgproc::Image& outputBgr) {
    if(sourceBgr.width() != y.width() || sourceBgr.height() != y.height()) sourceBgr = imgproc::Image(y.width(), y.height(), imgproc::Elem::U8, 3);
    if(outputBgr.width() != outputWidth || outputBgr.height() != outputHeight) outputBgr = imgproc::Image(outputWidth, outputHeight, imgproc::Elem::U8, 3);
    imgproc::yuv420spToBgr(y, uv, {sourceBgr.view()});
    map.remapPlane(sourceBgr.view(), outputBgr.view(), {});
    imgproc::ImageView outY, outU, outV;
    yv12Views(output, outputWidth, outputHeight, outY, outU, outV);
    imgproc::bgrToYuv420p(outputBgr.view(), outY, outU, outV);
}

}  // namespace

void ImageAlign::run() {
    using namespace std::chrono;
    auto& logger = pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    if(properties.backend == Backend::GPU) logger->warn("GPU backend is selected but the GPU is not available. Using the CPU backend instead.");
    if(properties.backend == Backend::HW) logger->warn("HW backend is selected but the hardware is not available. Using the CPU backend instead.");

    bool calibrationSet = false;
    std::array<std::array<float, 3>, 3> depthSourceIntrinsics;
    std::array<std::array<float, 3>, 3> alignSourceIntrinsics;
    std::array<std::array<float, 4>, 4> depthToAlignExtrinsics;
    std::vector<float> depthDistortionCoefficients;
    ImgTransformation depthSourceTransformation;
    ImgTransformation alignToTransformation;

    dai::CameraBoardSocket alignFrom;
    dai::CameraBoardSocket alignTo;
    ImgFrame::Type inputFrameType;

    int alignWidth;
    int alignHeight;

    imgproc::Image map_x_1, map_y_1;
    imgproc::Image map_x_2, map_y_2;
    detail::FrameMap frameMap1, frameMap2;
    bool frameMapsDirty = true;

    ImgFrame depthImgRectifiedFrame;
    imgproc::Image rectifiedYv12, shiftedOutput;
    imgproc::Image sourceBgr, rectifiedBgr, alignedBgr;
    std::vector<float> depthShiftLut(detail::kDepthShiftLutSize);  // Heap: 256 KB would overflow small thread stacks
    std::vector<float> rectifiedRayZ, alignedDepthScales;
    float alignedDepthOffset = 0.0f;
    imgproc::GatherMap rectifiedOffsets, alignedOffsets;
    size_t cachedInputStride = 0;
    bool depthMapsDirty = true;

    std::unordered_set<ImgFrame::Type> hwSupportedFrameTypes = {ImgFrame::Type::YUV420p, ImgFrame::Type::NV12, ImgFrame::Type::GRAY8, ImgFrame::Type::RAW8};
    std::unordered_set<ImgFrame::Type> supportedFrameTypes = hwSupportedFrameTypes;
    supportedFrameTypes.insert(ImgFrame::Type::RAW16);

    std::unordered_map<ImgFrame::Type, float> frameTypeToBpp = {
        {ImgFrame::Type::YUV420p, 1.5f},
        {ImgFrame::Type::NV12, 1.5f},
        {ImgFrame::Type::GRAY8, 1.0f},
        {ImgFrame::Type::RAW8, 1.0f},
        {ImgFrame::Type::RAW16, 2.0f},
    };

    auto extractCalibrationData = [&](int depthWidth, int depthHeight, int alignWidth, int alignHeight) {
        if(calibrationSet) return;
        depthMapsDirty = true;
        frameMapsDirty = true;

        if(depthDistortionCoefficients.empty()) {
            depthDistortionCoefficients.assign(14, 0.0f);
        }
        const auto alignDistortionCoefficients = alignToTransformation.getDistortionCoefficients();
        const auto depthToAlignRotation = depthSourceTransformation.getRotationMatrixTo(alignToTransformation);
        const auto T = depthSourceTransformation.getTranslationVectorTo(alignToTransformation, false, LengthUnit::MILLIMETER);

        const auto& M1 = depthSourceIntrinsics;
        const auto& M2 = alignSourceIntrinsics;
        const std::vector<float> noDistortion(alignDistortionCoefficients.size(), 0.0f);  // No distortion for aligned frame

        const imgproc::Size imageSize{depthWidth, depthHeight};
        const auto rectification = detail::computeRectificationMatrices(M1, depthDistortionCoefficients, M2, noDistortion, imageSize, depthToAlignRotation, T);
        const auto& R1 = rectification.r1;
        const auto& R2 = rectification.r2;

        auto targetCamMatrix = M1;
        const auto bounds = detail::rectifiedBounds(imageSize,
                                                    detail::toMat3(M1),
                                                    doublesOf(depthDistortionCoefficients),
                                                    detail::toMat3(R1),
                                                    {alignWidth, alignHeight},
                                                    detail::toMat3(M2),
                                                    detail::toMat3(R2),
                                                    logger.get());
        auto rectifiedSize = bounds.size();
        if(inputFrameType == ImgFrame::Type::NV12 || inputFrameType == ImgFrame::Type::YUV420p) {  // Chroma planes need even intermediate dimensions
            rectifiedSize.width += rectifiedSize.width % 2;
            rectifiedSize.height += rectifiedSize.height % 2;
        }
        targetCamMatrix[0][2] -= bounds.x;
        targetCamMatrix[1][2] -= bounds.y;

        initUndistortMap(M1, depthDistortionCoefficients, R1, targetCamMatrix, rectifiedSize, map_x_1, map_y_1);

        const auto newR = product(R2, productTransposedB(depthToAlignRotation, R1));
        const auto newT = productTransposedB(R2, T);

        for(size_t i = 0; i < 3; i++) {
            for(size_t j = 0; j < 3; j++) {
                depthToAlignExtrinsics[i][j] = newR[i][j];
            }
        }
        for(size_t i = 0; i < 3; i++) {
            depthToAlignExtrinsics[i][3] = newT[i];
        }

        detail::fillDepthShiftLut(depthShiftLut, depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0]);

        const auto R_back = transposed(R2);

        initUndistortMap(targetCamMatrix, noDistortion, R_back, M2, {alignWidth, alignHeight}, map_x_2, map_y_2);

        if(inputFrameType == ImgFrame::Type::RAW16) {
            auto tables = detail::depthAlignTables(R1, targetCamMatrix, rectifiedSize, depthToAlignRotation, M2, T, {alignWidth, alignHeight});
            rectifiedRayZ = std::move(tables.rectifiedRayZ);
            alignedDepthScales = std::move(tables.alignedDepthScales);
            alignedDepthOffset = tables.alignedDepthOffset;
        }

        const auto combinedExtrinsics = dai::detail::combinedExtrinsics(newR, newT);
        logger->debug("R = {}", detail::matToString(depthToAlignRotation));
        logger->debug("T = {}", detail::matToString(std::vector<float>(T.begin(), T.end())));
        logger->debug("M1 = {}", detail::matToString(M1));
        logger->debug("M2 = {}", detail::matToString(M2));
        logger->debug("R1 = {}", detail::matToString(R1));
        logger->debug("R2 = {}", detail::matToString(R2));
        logger->debug("TARGET_MATRIX = {}", detail::matToString(targetCamMatrix));
        logger->debug("newT = {}", detail::matToString(newT.data(), 3, 1));
        logger->debug("newR = {}", detail::matToString(newR));
        logger->debug("combinedExtrinsics = {}", detail::matToString(combinedExtrinsics.data(), 4, 4));
        logger->debug("R_back = {}", detail::matToString(R_back));

        calibrationSet = true;
    };

    auto shiftMesh = [](imgproc::Image& meshX, int shiftX) { imgproc::floatOp(meshX.view(), imgproc::FloatOp::Add, shiftX); };

    alignWidth = properties.alignWidth;
    alignHeight = properties.alignHeight;

    bool initialized = false;

    auto latestConfig = initialConfig;

    int previousShiftFactor = 0;

    ImgTransformation inputAlignToTransform;
    ImageAlignInputState previousInputs;
    std::shared_ptr<ImgFrame> inputAlignToImg = nullptr;
    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        std::shared_ptr<ImgFrame> inputImg = nullptr;
        std::shared_ptr<ImageAlignConfig> inConfig = nullptr;
        bool hasConfig = false;
        {
            auto blockEvent = this->inputBlockEvent();

            inputImg = input.get<ImgFrame>();
            auto newInputAlignToImg = inputAlignTo.tryGet<ImgFrame>();  // Non-blocking: a slower inputAlignTo must not stall the main input
            if(newInputAlignToImg) {
                inputAlignToImg = newInputAlignToImg;
            } else if(inputAlignToImg == nullptr) {
                inputAlignToImg = inputAlignTo.get<ImgFrame>();
            }

            const ImageAlignInputState currentInputs{inputImg->transformation,
                                                     inputAlignToImg->transformation,
                                                     {inputImg->getWidth(), inputImg->getHeight()},
                                                     {inputAlignToImg->getWidth(), inputAlignToImg->getHeight()},
                                                     inputImg->getType()};
            if(currentInputs.differsFrom(previousInputs)) {
                initialized = false;
                calibrationSet = false;
                previousShiftFactor = 0;
            }

            if(!initialized) {
                alignToTransformation = inputAlignToImg->transformation;
                inputAlignToTransform = alignToTransformation;
                const auto alignToDistortion = inputAlignToTransform.getDistortionCoefficients();
                const bool hasDistortion = std::any_of(alignToDistortion.begin(), alignToDistortion.end(), [](float value) { return std::abs(value) > 0.0f; });
                if(hasDistortion) {
                    logger->warn(
                        "The input connected to inputAlignTo is distorted. The aligned image will still be undistorted, meaning it won't be perfectly "
                        "aligned.");
                }

                alignTo = static_cast<CameraBoardSocket>(inputAlignToImg->getInstanceNum());
                alignWidth = properties.alignWidth;  // Re-derived on each init: the alignTo frame may have changed resolution
                alignHeight = properties.alignHeight;
                if(alignWidth == 0 || alignHeight == 0) {
                    alignWidth = inputAlignToImg->getWidth();
                    alignHeight = inputAlignToImg->getHeight();
                }

                auto alignTransformForIntrinsics = inputAlignToTransform;
                auto [alignTransformWidth, alignTransformHeight] = alignTransformForIntrinsics.getSize();
                if(static_cast<int>(alignTransformWidth) != alignWidth || static_cast<int>(alignTransformHeight) != alignHeight) {
                    float scaleX = static_cast<float>(alignWidth) / static_cast<float>(alignTransformWidth);
                    float scaleY = static_cast<float>(alignHeight) / static_cast<float>(alignTransformHeight);
                    alignTransformForIntrinsics.addScale(scaleX, scaleY);
                    alignTransformForIntrinsics.setSize(alignWidth, alignHeight);
                }

                alignSourceIntrinsics = alignTransformForIntrinsics.getIntrinsicMatrix();
                inputAlignToTransform = alignTransformForIntrinsics;

                previousInputs = currentInputs;
                initialized = true;
            }

            if(inputConfig.getWaitForMessage()) {
                logger->trace("Receiving ImageAlign config message!");
                inConfig = inputConfig.get<ImageAlignConfig>();
                hasConfig = true;
            } else {
                inConfig = inputConfig.tryGet<ImageAlignConfig>();
                if(inConfig != nullptr) {
                    hasConfig = true;
                }
            }
        }
        auto tGotInput = steady_clock::now();

        if(hasConfig) {
            latestConfig = inConfig;
        }

        bool inputIsDepth = inputImg->getType() == ImgFrame::Type::RAW16;

        uint32_t width = inputImg->getWidth();
        uint32_t height = inputImg->getHeight();

        alignFrom = (dai::CameraBoardSocket)inputImg->getInstanceNum();
        inputFrameType = inputImg->getType();

        depthSourceIntrinsics = inputImg->transformation.getIntrinsicMatrix();
        depthDistortionCoefficients = inputImg->transformation.getDistortionCoefficients();

        if(alignFrom == alignTo) {
            logger->error("Cannot align image to itself (camera socket {}), possible misconfiguration, skipping frame!", (int)alignFrom);
            continue;
        }

        if(!supportedFrameTypes.count(inputFrameType)) {
            logger->error("Frame type '{}' is not supported in ImageAlign.", (int)inputFrameType);  // todo toStr
            continue;
        }
        float inputFrameBpp = frameTypeToBpp[inputFrameType];

        depthSourceTransformation = inputImg->transformation;

        try {
            extractCalibrationData(width, height, alignWidth, alignHeight);
        } catch(const std::exception& e) {
            throw std::runtime_error(e.what());
        }

        auto staticDepthPlane = latestConfig->staticDepthPlane;
        int constantShiftFactor = 0;
        if(staticDepthPlane != 0) {
            constantShiftFactor = roundf((depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0]) / (float)staticDepthPlane);
        }

        int currentShiftFactor = constantShiftFactor - previousShiftFactor;

        if(currentShiftFactor != 0) {
            depthMapsDirty = true;
            frameMapsDirty = true;
            shiftMesh(map_x_1, -currentShiftFactor);
        }

        previousShiftFactor = constantShiftFactor;

        decltype(steady_clock::now()) t1, t2;
        if(PRINT_DEBUG) {
            t1 = steady_clock::now();
        }

        imgproc::Image unalignedInput;
        const auto inputFrame = imgproc::alignedPlaneView(*inputImg, 0, unalignedInput);
        const bool yuv = inputFrameBpp == 1.5f;
        const bool nv12AsYv12 = inputFrameType == ImgFrame::Type::NV12;
        const imgproc::Size rectifiedSize{map_x_1.width(), map_x_1.height()};

        const bool fusedDepth = inputIsDepth && staticDepthPlane == 0;
        if(fusedDepth) {
            const size_t inputStride = inputFrame.stride() / 2;
            if(depthMapsDirty || cachedInputStride != inputStride) {
                rectifiedOffsets = imgproc::GatherMap::fromFloat(map_x_1.view(), map_y_1.view(), inputFrame.size(), static_cast<int>(inputStride), 1);
                alignedOffsets = imgproc::GatherMap::fromFloat(map_x_2.view(), map_y_2.view(), rectifiedSize, rectifiedSize.width, 1);
                cachedInputStride = inputStride;
                depthMapsDirty = false;
            }
        } else {
            if(frameMapsDirty) {
                detail::FrameMapOptions options;
                options.interp = yuv ? imgproc::Interp::Linear : imgproc::Interp::Nearest;
                frameMap1 = detail::FrameMap(map_x_1.view(), map_y_1.view(), options);
                frameMap2 = detail::FrameMap(map_x_2.view(), map_y_2.view(), options);
                frameMapsDirty = false;
            }
            if(nv12AsYv12) {
                if(rectifiedYv12.width() != rectifiedSize.width || rectifiedYv12.height() != rectifiedSize.height * 3 / 2) {
                    rectifiedYv12 = imgproc::Image(rectifiedSize.width, rectifiedSize.height * 3 / 2, imgproc::Elem::U8, 1);
                }
                remapNv12AsYv12(inputFrame,
                                imgproc::planeView(*inputImg, 1),
                                rectifiedYv12.view().data(),
                                rectifiedSize.width,
                                rectifiedSize.height,
                                frameMap1,
                                sourceBgr,
                                rectifiedBgr);
            } else {
                imgproc::prepareOutput(depthImgRectifiedFrame, inputFrameType, rectifiedSize.width, rectifiedSize.height);
                detail::remapFrame(*inputImg, depthImgRectifiedFrame, frameMap1);
            }
        }

        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align step1 took '{}' ms.", elapsed);
        }

        if(PRINT_DEBUG) {
            t1 = steady_clock::now();
        }

        if(fusedDepth) {
            auto startProcessing = high_resolution_clock::now();
            if(shiftedOutput.width() != rectifiedSize.width || shiftedOutput.height() != rectifiedSize.height) {
                shiftedOutput = imgproc::Image(rectifiedSize.width, rectifiedSize.height, imgproc::Elem::U16, 1);
            }
            detail::remapAndShiftDepth(inputFrame,
                                       shiftedOutput.view(),
                                       offsetsOf(rectifiedOffsets),
                                       depthShiftLut,
                                       depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0] > 0,
                                       rectifiedRayZ.data(),
                                       DepthLoopParallelFor{});

            auto stopProcessing = high_resolution_clock::now();

            auto durationProcessing = duration_cast<microseconds>(stopProcessing - startProcessing);
            logger->debug("ImageAlign depth shift took {} ms.", durationProcessing.count() / 1000.0f);
        }

        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align step2 took '{}' ms.", elapsed);
        }

        if(PRINT_DEBUG) {
            t1 = steady_clock::now();
        }

        auto alignedImg = std::make_shared<ImgFrame>();
        alignedImg->data = std::make_shared<imgproc::UninitMemory>(static_cast<size_t>(alignWidth * alignHeight * inputFrameBpp));
        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align output pool took '{}' ms.", elapsed);
            t1 = steady_clock::now();
        }

        alignedImg->cam = inputImg->cam;
        alignedImg->category = inputImg->category;
        alignedImg->event = inputImg->event;
        alignedImg->sourceFb = inputAlignToImg->sourceFb;
        alignedImg->setWidth(alignWidth);
        alignedImg->setHeight(alignHeight);
        alignedImg->setType(inputImg->getType());
        alignedImg->fb.stride = alignedImg->fb.width * alignedImg->getBytesPerPixel();
        alignedImg->fb.p1Offset = 0;
        alignedImg->fb.p2Offset = 0;
        alignedImg->fb.p3Offset = 0;
        if(alignedImg->getType() == ImgFrame::Type::NV12) {
            alignedImg->fb.p2Offset = alignedImg->fb.stride * alignedImg->fb.height;
            alignedImg->fb.p3Offset = alignedImg->fb.p2Offset;
        } else if(alignedImg->getType() == ImgFrame::Type::YUV420p) {
            alignedImg->fb.p2Offset = alignedImg->fb.stride * alignedImg->fb.height;
            alignedImg->fb.p3Offset = alignedImg->fb.p2Offset + (alignedImg->fb.stride / 2) * (alignedImg->fb.height / 2);
        }

        const auto alignedImgFrame = imgproc::planeView(*alignedImg, 0);
        if(fusedDepth) {
            detail::remapAndConvertDepth(
                shiftedOutput.view(), alignedImgFrame, offsetsOf(alignedOffsets), alignedDepthScales.data(), alignedDepthOffset, DepthLoopParallelFor{});
        } else if(nv12AsYv12) {
            const auto rectified = rectifiedYv12.view();
            const auto lumaBytes = static_cast<size_t>(rectifiedSize.width) * rectifiedSize.height;
            const auto rectifiedY = imgproc::ConstImageView::wrap(
                rectified.data(), lumaBytes, rectifiedSize.width, rectifiedSize.height, rectifiedSize.width, imgproc::Elem::U8, 1);
            const auto rectifiedUv = imgproc::ConstImageView::wrap(
                rectified.data() + lumaBytes, lumaBytes / 2, rectifiedSize.width / 2, rectifiedSize.height / 2, rectifiedSize.width, imgproc::Elem::U8, 2);
            remapNv12AsYv12(rectifiedY, rectifiedUv, alignedImg->getData().data(), alignWidth, alignHeight, frameMap2, rectifiedBgr, alignedBgr);
        } else {
            detail::remapFrame(depthImgRectifiedFrame, *alignedImg, frameMap2);
        }
        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align step3 took '{}' ms.", elapsed);
        }

        if(inputIsDepth && !fusedDepth) {
            impl::imageAlignConvertDepth(
                alignedImgFrame.data(), alignWidth, alignHeight, static_cast<int>(alignedImgFrame.stride()), alignedDepthScales.data(), alignedDepthOffset);
        }

        alignedImg->setInstanceNum((uint32_t)alignTo);
        alignedImg->setBufferMetadataFrom(inputImg);
        alignedImg->transformation = inputAlignToTransform;
        const auto alignToDistortion = inputAlignToTransform.getDistortionCoefficients();
        alignedImg->transformation.setDistortionCoefficients(std::vector<float>(alignToDistortion.size(), 0.0f));

        auto tProcessed = steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            outputAligned.send(alignedImg);
            passthroughInput.send(inputImg);
        }
        auto tAbsoluteEnd = steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
}

#endif  // DEPTHAI_HAVE_OPENCV_SUPPORT

}  // namespace node
}  // namespace dai
