#include "ImageAlign.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <unordered_set>
#include <vector>

#include "ImageAlignGPU.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/datatype/ImageAlignConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/ImageAlignDepth.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "imgproc/Arith.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Remap.hpp"
#include "pipeline/NodeTiming.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"
#include "utilities/GpuAvailability.hpp"
#include "utilities/ImageRemap.hpp"

namespace dai {
namespace gate {

namespace {

bool isDsxSizeSupported(int inputWidth, int inputHeight, int outputWidth, int outputHeight) {
    const auto supportedAxis = [](std::int64_t input, std::int64_t output) {
        return input > 0 && output > 0 && (input == output || (input * 4 >= output * 5 && input <= output * 4));
    };
    return supportedAxis(inputWidth, outputWidth) && supportedAxis(inputHeight, outputHeight);
}

bool isIdentityIntrinsics(const std::array<std::array<float, 3>, 3>& matrix, float eps = 1e-6f) {
    for(size_t row = 0; row < 3; ++row) {
        for(size_t col = 0; col < 3; ++col) {
            const float expected = (row == col) ? 1.0f : 0.0f;
            if(std::abs(matrix[row][col] - expected) > eps) {
                return false;
            }
        }
    }
    return true;
}

bool hasValidIntrinsics(const std::array<std::array<float, 3>, 3>& matrix) {
    return !isIdentityIntrinsics(matrix) && std::isfinite(matrix[0][0]) && std::isfinite(matrix[1][1]) && matrix[0][0] > 0.0f && matrix[1][1] > 0.0f
           && std::isfinite(matrix[2][2]) && matrix[2][2] != 0.0f;
}

bool isContinuous(const imgproc::ConstImageView& view) {
    return view.height() == 1 || view.stride() == static_cast<std::int64_t>(view.rowBytes());
}

detail::FrameMap cpuRemapMap(const imgproc::Image& mapX, const imgproc::Image& mapY, ImgFrame::Type type) {
    detail::FrameMapOptions options;
    options.interp = isYuv420(type) ? imgproc::Interp::Linear : imgproc::Interp::Nearest;
    options.yuv = detail::YuvRemap::Planes;
    return detail::FrameMap(mapX.view(), mapY.view(), options);
}

}  // namespace

const bool ImageAlign::PRINT_DEBUG = false;

std::pair<bool, std::string> ImageAlign::allocatePools(
    int width, int height, int alignWidth, int alignHeight, ImgFrame::Type inputFrameType, uint32_t warp1MinSize, uint32_t warp2MinSize) {
    if(allocated) return {true, ""};

    uint32_t poolFrames = properties.numFramesPool;

    float bpp = 1.0f;
    switch(inputFrameType) {
        case ImgFrame::Type::YUV420p:
        case ImgFrame::Type::NV12:
            bpp = 1.5f;
            break;
        case ImgFrame::Type::RGB888p:
        case ImgFrame::Type::BGR888p:
            bpp = 3.0f;
            break;
        case ImgFrame::Type::RAW8:
        case ImgFrame::Type::GRAY8:
            bpp = 1.0f;
            break;
        case ImgFrame::Type::RAW16:
        case ImgFrame::Type::GRAYF16:
            bpp = 2.0f;
            break;
        default:
            return {false, "Unsupported frame type"};
    }

    uint32_t frameSize = std::max(static_cast<uint32_t>(roundf(width * height * bpp)), warp1MinSize);
    up_plgWarpPool1 = std::make_shared<Pool<ImgFrame>>(poolFrames, frameSize);

    uint32_t outFrameSize = std::max(static_cast<uint32_t>(roundf(alignWidth * alignHeight * bpp)), warp2MinSize);
    up_plgWarpPool2 = std::make_shared<Pool<ImgFrame>>(poolFrames, outFrameSize);

    allocated = true;
    return {true, ""};
}

void ImageAlign::extractCalibrationData(int depthWidth, int depthHeight) {
    if(depthDistortionCoefficients.empty()) {
        depthDistortionCoefficients.assign(14, 0.0f);
    }
    const auto& inputTransformation = depthSourceTransformation;
    const auto alignDistortionCoefficients = alignToTransformation.getDistortionCoefficients();

    if(!inputTransformation.getExtrinsics().hasCompatibleCoordinateSystem(alignToTransformation.getExtrinsics())) {
        throw std::runtime_error("Cannot align ImgTransformations expressed relative to different target coordinate systems");
    }

    std::array<std::array<float, 3>, 3> inputToAlignRotation;
    std::array<float, 3> translationVec;

    bool fallbackToCalibHandler = false;
    if(inputTransformation.getExtrinsics().toCameraSocket == dai::CameraBoardSocket::AUTO
       || alignToTransformation.getExtrinsics().toCameraSocket == dai::CameraBoardSocket::AUTO) {
        fallbackToCalibHandler = true;
    } else {
        try {
            inputToAlignRotation = inputTransformation.getRotationMatrixTo(alignToTransformation);
            translationVec = inputTransformation.getTranslationVectorTo(alignToTransformation, false, LengthUnit::MILLIMETER);
        } catch(const std::runtime_error& ex) {
            logger->error("Error extracting calibration data: {}. Falling back to default calibration data.", ex.what());
            fallbackToCalibHandler = true;
        }
    }

    if(fallbackToCalibHandler) {
        calibHandler = getParentPipeline().getCalibrationData();
        inputToAlignRotation = matrix::vectorMatrixToMatrix3x3(calibHandler.getCameraRotationMatrix(alignFrom, alignTo));
        auto tempVector = calibHandler.getCameraTranslationVector(alignFrom, alignTo, false);
        translationVec = {tempVector[0] * 10, tempVector[1] * 10, tempVector[2] * 10};  // convert from cm to mm
    }

    const auto& M1 = depthSourceIntrinsics;
    const auto& M2 = alignSourceIntrinsics;
    const auto& d1 = depthDistortionCoefficients;
    const std::vector<float> dNone(alignDistortionCoefficients.size(), 0.0f);
    const auto& R = inputToAlignRotation;
    const auto& T = translationVec;
    const imgproc::Size imageSize{depthWidth, depthHeight};
    const auto rectification = detail::computeRectificationMatrices(M1, d1, M2, dNone, imageSize, R, T);
    const auto& R1 = rectification.r1;
    const auto& R2 = rectification.r2;

    const auto d1Values = detail::doublesOf(d1);
    const auto bounds = detail::rectifiedBounds(
        imageSize, detail::toMat3(M1), d1Values, detail::toMat3(R1), {alignWidth, alignHeight}, detail::toMat3(M2), detail::toMat3(R2), logger.get());
    auto rectifiedSize = bounds.size();
    if(inputFrameType == ImgFrame::Type::NV12 || inputFrameType == ImgFrame::Type::YUV420p) {
        rectifiedSize.width += rectifiedSize.width % 2;
        rectifiedSize.height += rectifiedSize.height % 2;
    }
    auto targetCamMatrix = M1;
    targetCamMatrix[0][2] -= static_cast<float>(bounds.x);
    targetCamMatrix[1][2] -= static_cast<float>(bounds.y);

    imgproc::ensureImage(map_x_1, rectifiedSize.width, rectifiedSize.height, imgproc::Elem::F32, 1);
    imgproc::ensureImage(map_y_1, rectifiedSize.width, rectifiedSize.height, imgproc::Elem::F32, 1);
    imgproc::UndistortMaps rectifyMaps;
    rectifyMaps.x = map_x_1.view();
    rectifyMaps.y = map_y_1.view();
    imgproc::initUndistortRectifyMap({detail::toMat3(M1), d1Values, detail::toMat3(R1), detail::cameraValues(targetCamMatrix)}, rectifyMaps);

    const auto newR = detail::product(R2, detail::productTransposedB(R, R1));
    const auto newT = detail::productTransposedB(R2, T);

    for(size_t i = 0; i < 3; i++) {
        for(size_t j = 0; j < 3; j++) {
            this->depthToAlignExtrinsics[i][j] = newR[i][j];
        }
    }
    for(size_t i = 0; i < 3; i++) {
        this->depthToAlignExtrinsics[i][3] = newT[i];
    }

    const auto R_back = detail::transposed(R2);

    imgproc::ensureImage(map_x_2, alignWidth, alignHeight, imgproc::Elem::F32, 1);
    imgproc::ensureImage(map_y_2, alignWidth, alignHeight, imgproc::Elem::F32, 1);
    imgproc::UndistortMaps alignMaps;
    alignMaps.x = map_x_2.view();
    alignMaps.y = map_y_2.view();
    imgproc::initUndistortRectifyMap({detail::toMat3(targetCamMatrix), detail::doublesOf(dNone), detail::toMat3(R_back), detail::cameraValues(M2)}, alignMaps);

    if(inputFrameType == ImgFrame::Type::RAW16) {
        auto tables = detail::depthAlignTables(R1, targetCamMatrix, rectifiedSize, R, M2, T, {alignWidth, alignHeight});
        rectifiedRayZ = std::move(tables.rectifiedRayZ);
        alignedDepthScales = std::move(tables.alignedDepthScales);
        alignedDepthOffset = tables.alignedDepthOffset;
    }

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
}

void ImageAlign::shiftMesh(imgproc::Image& meshX, int shiftX) {
    imgproc::floatOp(meshX.view(), imgproc::FloatOp::Add, shiftX);
}

void ImageAlign::initialize(const std::shared_ptr<ImgFrame>& inputImg,
                            const std::shared_ptr<ImgFrame>& inputAlignToImg,
                            ImgTransformation& inputAlignToTransform,
                            bool& hwSupportedFrameType,
                            bool& warpInited) {
    alignToTransformation = inputAlignToImg->transformation;
    inputAlignToTransform = alignToTransformation;
    const auto alignToDistortion = inputAlignToTransform.getDistortionCoefficients();
    const bool hasDistortion = std::any_of(alignToDistortion.begin(), alignToDistortion.end(), [](float value) { return std::abs(value) > 0.0f; });
    if(hasDistortion) {
        logger->warn("The input connected to inputAlignTo is distorted. The aligned image will still be undistorted, meaning it won't be perfectly aligned.");
    }

    alignTo = static_cast<CameraBoardSocket>(inputAlignToImg->getInstanceNum());
    const int previousAlignWidth = alignWidth;
    const int previousAlignHeight = alignHeight;
    alignWidth = properties.alignWidth;
    alignHeight = properties.alignHeight;
    if(alignWidth == 0 || alignHeight == 0) {
        alignWidth = inputAlignToImg->getWidth();
        alignHeight = inputAlignToImg->getHeight();
    }
    if(allocated && (alignWidth != previousAlignWidth || alignHeight != previousAlignHeight)) {
        allocated = false;
        if(warpInited) {
            warp1.Close();
            warp2.Close();
            warpInited = false;
        }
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

    const auto previousRectifiedSize = map_x_1.view().size();
    extractCalibrationData(inputImg->getWidth(), inputImg->getHeight());
    if(allocated && map_x_1.view().size() != previousRectifiedSize) {
        allocated = false;
        if(warpInited) {
            warp1.Close();
            warp2.Close();
            warpInited = false;
        }
    }

    if(hwSupportedFrameType
       && (!isDsxSizeSupported(inputImg->getWidth(), inputImg->getHeight(), map_x_1.width(), map_x_1.height())
           || !isDsxSizeSupported(map_x_1.width(), map_x_1.height(), alignWidth, alignHeight))) {
        hwSupportedFrameType = false;
        if(warpInited) {
            warp1.Close();
            warp2.Close();
            warpInited = false;
        }
        allocated = false;
        logger->debug("ImageAlign dimensions are unsupported by the hardware accelerator; using CPU remapping.");
    }

    if(warpInited && hwSupportedFrameType) {
        warp1.SetWarpMesh(map_x_1.view(), map_y_1.view());
        warp2.SetWarpMesh(map_x_2.view(), map_y_2.view());
    }

    if(!warpInited && hwSupportedFrameType) {
        allocated = false;  // Rebuild pools with the accelerator's buffer requirements when switching back from CPU.
        warpInited = true;
        dai::WarpProperties warp1Config;
        warp1Config.outputWidth = map_x_1.width();
        warp1Config.outputHeight = map_x_1.height();
        warp1Config.meshWidth = map_x_1.width();
        warp1Config.meshHeight = map_x_1.height();
        warp1Config.interpolation = dai::Interpolation::BILINEAR;

        int warpErr = warp1.Init(warp1Config, inputImg->getWidth(), inputImg->getHeight(), inputFrameType, inputFrameType);
        if(warpErr) {
            throw std::runtime_error(fmt::format("Failed initializing left warp node: {}!", warpErr));
        }
        warp1.SetWarpMesh(map_x_1.view(), map_y_1.view());

        dai::WarpProperties warp2Config;
        warp2Config.outputWidth = alignWidth;
        warp2Config.outputHeight = alignHeight;
        warp2Config.meshWidth = alignWidth;
        warp2Config.meshHeight = alignHeight;
        warp2Config.interpolation = dai::Interpolation::BILINEAR;

        warpErr = warp2.Init(warp2Config, map_x_1.width(), map_x_1.height(), inputFrameType, inputFrameType);
        if(warpErr) {
            throw std::runtime_error(fmt::format("Failed initializing right warp node: {}!", warpErr));
        }
        warp2.SetWarpMesh(map_x_2.view(), map_y_2.view());
    }

    auto [success, msg] = allocatePools(map_x_1.width(),
                                        map_x_1.height(),
                                        alignWidth,
                                        alignHeight,
                                        inputFrameType,
                                        hwSupportedFrameType ? warp1.getMinOutImgSize() : 0,
                                        hwSupportedFrameType ? warp2.getMinOutImgSize() : 0);
    if(!success) {
        logger->error(msg);
        throw std::runtime_error(msg);
    }
}

void ImageAlign::run() {
    using namespace std::chrono;
    logger->info("{} running on device.", this->getName());

    auto pipeline = getParentPipeline();

    if(pipeline.isCalibrationDataAvailable()) {
        logger->debug("Calibration data available. Using it as an extrinsics fallback.");
        calibHandler = pipeline.getCalibrationData();
    } else {
        throw std::runtime_error("No calibration data available.");
    }

    this->alignWidth = properties.alignWidth;
    this->alignHeight = properties.alignHeight;
    this->keepAspectRatio = properties.outKeepAspectRatio;

    std::unordered_set<ImgFrame::Type> hwSupportedFrameTypes = {
        ImgFrame::Type::YUV420p, ImgFrame::Type::NV12, ImgFrame::Type::GRAY8, ImgFrame::Type::RAW8};  // TODO (aljaz): not true
    std::unordered_set<ImgFrame::Type> supportedFrameTypes = hwSupportedFrameTypes;
    supportedFrameTypes.insert(ImgFrame::Type::RAW16);

    auto latestConfig = this->initialConfig;

    int previousShiftFactor = 0;

    if(properties.backend != Backend::GPU) logger->info("ImageAlign CPU backend enabled");
    imgproc::Image cpuShifted;
    std::vector<float> cpuDepthLut(detail::kDepthShiftLutSize);  // Heap: 256 KB would overflow the node thread stack
    imgproc::GatherMap cpuFirstMap, cpuSecondMap;
    bool cpuConfigurationDirty = true;
    std::int64_t cpuInputStride = -1;
    std::optional<detail::FrameMap> cpuRectifyMap, cpuAlignMap;
    std::unique_ptr<ImageAlignGPU> gpu;
    bool gpuConfigurationDirty = true;
    bool gpuAttempted = false;
    bool hwFallbackLogged = false;

    bool warpInited = false;
    bool hwSupportedFrameType = false;
    ImgTransformation inputAlignToTransform;
    ImageAlignInputState previousInputs;
    std::shared_ptr<ImgFrame> inputAlignToImg;

    while(mainLoop()) {
        std::shared_ptr<ImgFrame> inputImg = nullptr;
        std::shared_ptr<ImageAlignConfig> inConfig = nullptr;
        bool hasConfig = false;
        {
            auto blockEvent = this->inputBlockEvent();

            inputImg = input.get<ImgFrame>();
            auto newInputAlignToImg = inputAlignTo.tryGet<ImgFrame>();
            if(newInputAlignToImg) {
                inputAlignToImg = newInputAlignToImg;
            } else if(!inputAlignToImg) {
                inputAlignToImg = inputAlignTo.get<ImgFrame>();
            }

            if(!hasValidIntrinsics(inputImg->transformation.getIntrinsicMatrix())
               || !hasValidIntrinsics(inputAlignToImg->transformation.getIntrinsicMatrix())) {
                throw std::runtime_error("ImageAlign requires valid intrinsics on both input and inputAlignTo frames.");
            }

            hasConfig = false;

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
        if(hasConfig) {
            latestConfig = inConfig;
        }

        bool inputIsDepth = inputImg->getType() == ImgFrame::Type::RAW16;

        alignFrom = (dai::CameraBoardSocket)inputImg->getInstanceNum();
        inputFrameType = inputImg->getType();

        depthSourceIntrinsics = inputImg->transformation.getIntrinsicMatrix();
        depthDistortionCoefficients = inputImg->transformation.getDistortionCoefficients();
        depthSourceTransformation = inputImg->transformation;

        const ImageAlignInputState currentInputs{inputImg->transformation,
                                                 inputAlignToImg->transformation,
                                                 {inputImg->getWidth(), inputImg->getHeight()},
                                                 {inputAlignToImg->getWidth(), inputAlignToImg->getHeight()},
                                                 inputFrameType};
        const bool inputConfigurationChanged =
            previousInputs.depthResolution != currentInputs.depthResolution || previousInputs.depthType != currentInputs.depthType;
        if(inputConfigurationChanged && allocated) {
            allocated = false;
            if(warpInited) {
                warp1.Close();
                warp2.Close();
                warpInited = false;
            }
        }

        if(currentInputs.differsFrom(previousInputs)) {
            gpuConfigurationDirty = true;
            cpuConfigurationDirty = true;
            cpuRectifyMap.reset();
            cpuAlignMap.reset();
            hwSupportedFrameType = hwSupportedFrameTypes.count(inputFrameType);
            initialize(inputImg, inputAlignToImg, inputAlignToTransform, hwSupportedFrameType, warpInited);
            previousInputs = currentInputs;
            previousShiftFactor = 0;
        }

        if(alignFrom == static_cast<CameraBoardSocket>(inputAlignToImg->getInstanceNum())) {
            logger->error("Cannot align image to itself (camera socket {}), possible misconfiguration, skipping frame!", (int)alignFrom);
            continue;
        }

        if(!supportedFrameTypes.count(inputFrameType)) {
            logger->error("Frame type '{}' is not supported in ImageAlign.", (int)inputFrameType);  // todo toStr
            continue;
        }

        auto staticDepthPlane = latestConfig->staticDepthPlane;
        int constantShiftFactor = 0;
        if(staticDepthPlane != 0) {
            constantShiftFactor = roundf((depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0]) / (float)staticDepthPlane);
        }

        int currentShiftFactor = constantShiftFactor - previousShiftFactor;

        if(currentShiftFactor != 0) {
            gpuConfigurationDirty = true;
            cpuConfigurationDirty = true;
            cpuRectifyMap.reset();
            shiftMesh(map_x_1, -currentShiftFactor);
            if(warpInited && hwSupportedFrameType) {
                warp1.SetWarpMesh(map_x_1.view(), map_y_1.view());
            }
        }

        previousShiftFactor = constantShiftFactor;

        const bool fusedDepth = inputIsDepth && staticDepthPlane == 0;
        const imgproc::Size rectifiedSize = map_x_1.view().size();
        const bool gpuEligible =
            fusedDepth && rectifiedSize.width <= ImageAlignGPU::kMaxWidth && isContinuous(imgproc::planeView(static_cast<const ImgFrame&>(*inputImg), 0));
        if(properties.backend == Backend::HW && inputIsDepth && !hwFallbackLogged) {
            hwFallbackLogged = true;
            logger->warn("HW backend is selected but the hardware is not available. Using the CPU backend instead.");
        }

        if(properties.backend == Backend::GPU && gpuEligible && !gpuAttempted) {
            gpuAttempted = true;
            if(dai::utils::hasGPU()) {
                try {
                    gpu = std::make_unique<ImageAlignGPU>();
                    logger->info("ImageAlign RAW16 GPU backend enabled");
                } catch(const std::exception& error) {
                    logger->warn("GPU backend is selected but the GPU is not available. Using the CPU backend instead. ({})", error.what());
                }
            } else {
                logger->warn("GPU backend is selected but the GPU is not available. Using the CPU backend instead.");
            }
        }

        auto tAbsoluteBeginning = steady_clock::now();
        auto tGotInput = tAbsoluteBeginning;
        decltype(steady_clock::now()) t1, t2;
        if(PRINT_DEBUG) {
            t1 = steady_clock::now();
        }

        bool useGpu = gpu && gpuEligible;
        std::shared_ptr<ImgFrame> warp2Input;
        const auto fusedCpuShift = [&]() {
            const auto inputFrame = imgproc::planeView(static_cast<const ImgFrame&>(*inputImg), 0);
            const std::int64_t inputStride = inputFrame.stride() / static_cast<std::int64_t>(sizeof(uint16_t));
            if(cpuConfigurationDirty || cpuInputStride != inputStride) {
                cpuFirstMap = imgproc::GatherMap::fromFloat(map_x_1.view(), map_y_1.view(), inputFrame.size(), static_cast<int>(inputStride));
                cpuSecondMap = imgproc::GatherMap::fromFloat(map_x_2.view(), map_y_2.view(), rectifiedSize, rectifiedSize.width);
                detail::fillDepthShiftLut(cpuDepthLut, depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0]);
                imgproc::ensureImage(cpuShifted, rectifiedSize.width, rectifiedSize.height, imgproc::Elem::U16, 1);
                cpuInputStride = inputStride;
                cpuConfigurationDirty = false;
            }
            detail::remapAndShiftDepth(inputFrame,
                                       cpuShifted.view(),
                                       cpuFirstMap.view().offsets.row<int32_t>(0),
                                       cpuDepthLut,
                                       depthToAlignExtrinsics[0][3] > 0,
                                       rectifiedRayZ.data(),
                                       detail::ImageAlignCpuParallelFor{2});
        };
        if(fusedDepth && !useGpu) {
            fusedCpuShift();
        } else if(!useGpu) {
            auto depthImgRectified = up_plgWarpPool1->get();

            depthImgRectified->setMetadata(*inputImg);
            depthImgRectified->setWidth(rectifiedSize.width);
            depthImgRectified->setHeight(rectifiedSize.height);
            depthImgRectified->setType(inputImg->getType());
            depthImgRectified->fb.stride = depthImgRectified->fb.width * depthImgRectified->getBytesPerPixel();
            depthImgRectified->fb.p1Offset = 0;
            depthImgRectified->fb.p2Offset = 0;
            depthImgRectified->fb.p3Offset = 0;
            if(inputFrameType == ImgFrame::Type::NV12 || inputFrameType == ImgFrame::Type::YUV420p) {
                depthImgRectified->fb.p2Offset = depthImgRectified->fb.stride * depthImgRectified->fb.height;
                depthImgRectified->fb.p3Offset = depthImgRectified->fb.p2Offset;
                if(inputFrameType == ImgFrame::Type::YUV420p) {
                    depthImgRectified->fb.p3Offset += (depthImgRectified->fb.stride / 2) * (depthImgRectified->fb.height / 2);
                }
            }

            // todo each step could run on its own thread for max throughput
            if(hwSupportedFrameType) {
                warp1.Run(inputImg, depthImgRectified);
            } else {
                if(!cpuRectifyMap) cpuRectifyMap = cpuRemapMap(map_x_1, map_y_1, inputFrameType);
                remapFrame(*inputImg, *depthImgRectified, *cpuRectifyMap);
            }

            if(PRINT_DEBUG) {
                t2 = steady_clock::now();
                auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
                logger->warn("Align step1 took '{}' ms.", elapsed);
            }

            if(PRINT_DEBUG) {
                t1 = steady_clock::now();
            }

            warp2Input = depthImgRectified;

            if(PRINT_DEBUG) {
                t2 = steady_clock::now();
                auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
                logger->warn("Align step2 took '{}' ms.", elapsed);
            }

            if(PRINT_DEBUG) {
                t1 = steady_clock::now();
            }
        }
        auto alignedImg = up_plgWarpPool2->get();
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

        const auto fusedCpuConvert = [&]() {
            const auto outputFrame = imgproc::planeView(*alignedImg, 0);
            const auto offsets = cpuSecondMap.view().offsets;
            detail::requireDepthViews(cpuShifted.view(), outputFrame, static_cast<size_t>(offsets.width()) * offsets.height(), alignedDepthScales.size());
            detail::remapAndConvertDepth(
                cpuShifted.view(), outputFrame, offsets.row<int32_t>(0), alignedDepthScales.data(), alignedDepthOffset, detail::ImageAlignCpuParallelFor{2});
        };
        if(useGpu) {
            useGpu = detail::runGpuWithCpuFallback(
                gpu,
                [&](ImageAlignGPU& backend) {
                    if(gpuConfigurationDirty) {
                        backend.configure(map_x_1.view(),
                                          map_y_1.view(),
                                          map_x_2.view(),
                                          map_y_2.view(),
                                          inputImg->getWidth(),
                                          inputImg->getHeight(),
                                          rectifiedRayZ,
                                          alignedDepthScales);
                        gpuConfigurationDirty = false;
                    }
                    backend.run(imgproc::planeView(static_cast<const ImgFrame&>(*inputImg), 0),
                                imgproc::planeView(*alignedImg, 0),
                                depthToAlignExtrinsics[0][3] * depthSourceIntrinsics[0][0],
                                alignedDepthOffset);
                },
                [&]() {
                    fusedCpuShift();
                    fusedCpuConvert();
                },
                [&](const std::exception& error) { logger->warn("ImageAlign GPU failed; using CPU from this frame on: {}", error.what()); });
        } else if(fusedDepth) {
            fusedCpuConvert();
        } else if(hwSupportedFrameType) {
            warp2.Run(warp2Input, alignedImg);
        } else {
            if(!cpuAlignMap) cpuAlignMap = cpuRemapMap(map_x_2, map_y_2, inputFrameType);
            remapFrame(*warp2Input, *alignedImg, *cpuAlignMap);
        }

        if(PRINT_DEBUG) {
            t2 = steady_clock::now();
            auto elapsed = duration_cast<microseconds>(t2 - t1).count() / 1000.f;
            logger->warn("Align step3 took '{}' ms.", elapsed);
        }

        if(inputIsDepth && !fusedDepth) {
            const auto alignedFrame = imgproc::planeView(*alignedImg, 0);
            impl::imageAlignConvertDepth(
                alignedFrame.data(), alignWidth, alignHeight, static_cast<int>(alignedFrame.stride()), alignedDepthScales.data(), alignedDepthOffset);
        }

        alignedImg->setInstanceNum((uint32_t)alignTo);

        alignedImg->setBufferMetadataFrom(inputImg);

        alignedImg->transformation = inputAlignToTransform;

        auto tProcessed = steady_clock::now();
        const char* backendName = useGpu ? "gpu" : "cpu";  // image_align_node_test.cpp parses this last word of the log line.
        logger->debug("ImageAlign processing {} ms, backend {}", duration<double, std::milli>(tProcessed - tGotInput).count(), backendName);
        auto alignedDistortion = alignedImg->transformation.getDistortionCoefficients();
        alignedImg->transformation.setDistortionCoefficients(std::vector<float>(alignedDistortion.size(), 0.0f));
        {
            auto blockEvent = this->outputBlockEvent();
            outputAligned.send(alignedImg);
            passthroughInput.send(inputImg);
        }
        auto tAbsoluteEnd = steady_clock::now();
        dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
    if(warpInited) {
        warp1.Close();
        warp2.Close();
    }
}

}  // namespace gate
}  // namespace dai
