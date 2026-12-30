#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

#include "../DsImgDispatcher.hpp"
#include "../ImageManip.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/properties/ImageManipProperties.hpp"
#include "depthai/utility/ImageManipImpl.hpp"
#include "depthai/utility/OffsetMemory.hpp"
#include "depthai/utility/RectificationAlpha.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "fastcv/fastcv.h"
#include "gpu/ImageManipGPU.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Gpu.hpp"
#include "imgproc/Remap.hpp"
#include "imgproc/Resize.hpp"
#include "imgproc/Warp.hpp"
#include "pipeline/DmaFramePool.hpp"
#include "pipeline/NodeTiming.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/DmaHeapMemory.hpp"
#include "utilities/FastCvUtils.hpp"
#include "utilities/GpuAvailability.hpp"
#include "utility/DistortionRefinementUtils.hpp"
#include "utility/UndistortMap.hpp"

namespace dai::gate {

using namespace impl;

constexpr float SIZE_EQUALITY_THRESHOLD_MULTIPLIER = 0.001;
constexpr std::size_t AUTO_GPU_MIN_FRAME_WIDTH = 1000;
constexpr std::size_t AUTO_GPU_MIN_FRAME_HEIGHT = 1000;

inline std::array<float, 9> flatten(std::array<std::array<float, 3>, 3> mat) {
    return {mat[0][0], mat[0][1], mat[0][2], mat[1][0], mat[1][1], mat[1][2], mat[2][0], mat[2][1], mat[2][2]};
}

std::array<std::array<float, 3>, 3> getUndistortBaseIntrinsics(const ImgTransformation& transformation,
                                                               size_t width,
                                                               size_t height,
                                                               std::optional<float> alpha) {
    const auto intrinsics = transformation.getIntrinsicMatrix();
    const auto distortionCoefficients = transformation.getDistortionCoefficients();
    if(!alpha.has_value() || distortionCoefficients.empty() || transformation.getDistortionModel() != CameraModel::Perspective) {
        return intrinsics;
    }

    return impl::undistortionAlphaCameraMatrix(intrinsics, distortionCoefficients, static_cast<int>(width), static_cast<int>(height), *alpha);
}

uint32_t getNumPlanes(ImgFrame::Type imgType) {
    switch(imgType) {
        case ImgFrame::Type::RGB888i:
        case ImgFrame::Type::BGR888i:
        case ImgFrame::Type::RAW8:
        case ImgFrame::Type::GRAY8:
        case ImgFrame::Type::RAW16:
            return 1;
        case ImgFrame::Type::NV12:
            return 2;
        case ImgFrame::Type::BGR888p:
        case ImgFrame::Type::RGB888p:
        case ImgFrame::Type::YUV420p:
            return 3;
        case ImgFrame::Type::YUV422i:
        case ImgFrame::Type::YUV444p:
        case ImgFrame::Type::YUV422p:
        case ImgFrame::Type::YUV400p:
        case ImgFrame::Type::RGBA8888:
        case ImgFrame::Type::RGB161616:
        case ImgFrame::Type::LUT2:
        case ImgFrame::Type::LUT4:
        case ImgFrame::Type::LUT16:
        case ImgFrame::Type::RAW14:
        case ImgFrame::Type::RAW12:
        case ImgFrame::Type::RAW10:
        case ImgFrame::Type::PACK10:
        case ImgFrame::Type::PACK12:
        case ImgFrame::Type::YUV444i:
        case ImgFrame::Type::NV21:
        case ImgFrame::Type::BITSTREAM:
        case ImgFrame::Type::HDR:
        case ImgFrame::Type::RGBF16F16F16p:
        case ImgFrame::Type::BGRF16F16F16p:
        case ImgFrame::Type::RGBF16F16F16i:
        case ImgFrame::Type::BGRF16F16F16i:
        case ImgFrame::Type::GRAYF16:
        case ImgFrame::Type::RAW32:
        case ImgFrame::Type::NONE:
            throw std::runtime_error("Unsupported image format. Only YUV420p, RGB888p, BGR888p, RGB888i, BGR888i, RAW8, RAW16, NV12, GRAY8 are supported");
    }
    throw std::runtime_error("Unsupported image format");
}

namespace {

bool validUndistortMatrix(const std::array<float, 9>& matrix, float epsilon = 1e-6) {
    auto floatEq = [epsilon](float a, float b) { return std::fabs(a - b) <= epsilon; };
    return !floatEq(matrix[0], 0.f) && floatEq(matrix[1], 0.f) && floatEq(matrix[3], 0.f) && !floatEq(matrix[4], 0.f) && floatEq(matrix[6], 0.f)
           && floatEq(matrix[7], 0.f) && floatEq(matrix[8], 1.f);
}

class UndistortGpuImpl : public Undistort {
    struct Plane {
        std::shared_ptr<DmaHeapMemory> cropMemory, frameMemory;
        std::optional<FrameUndistortMap> frame;
        imgproc::gpu::MapCopy map;
    };
    Plane full, half;
    imgproc::gpu::ImportCache imports;
    std::vector<imgproc::gpu::PlaneJob> jobs;
    std::vector<std::shared_ptr<const imgproc::gpu::Buffer>> held;
    std::deque<imgproc::Image> srcCopies;
    std::deque<imgproc::AlignedTarget> dstTargets;
    bool gpuFailed = false;

    const imgproc::gpu::Buffer* importBuffer(const std::shared_ptr<OffsetMemory>& memory, const char* role) {
        const auto known = imports.size();
        auto buffer = memory != nullptr ? gpu::importOf(imports, memory) : nullptr;
        if(!buffer || imports.size() != known) logger->trace("ImageManip GPU created {} buffer as {}", role, buffer ? "zero-copy import" : "staged copy");
        return buffer ? held.emplace_back(std::move(buffer)).get() : nullptr;
    }

    static std::array<imgproc::ImageView, 2> mapViews(std::shared_ptr<DmaHeapMemory>& memory, imgproc::Size size) {
        const auto pixels = static_cast<std::size_t>(size.width) * size.height;
        constexpr std::size_t IMPORT_PADDING = 4096;
        if(!memory || memory->getMaxSize() < 6 * pixels + IMPORT_PADDING) memory = std::make_shared<DmaHeapMemory>(6 * pixels + IMPORT_PADDING);
        auto* data = memory->getData().data();
        return {imgproc::ImageView::wrap(data, 4 * pixels, size.width, size.height, 4 * size.width, imgproc::Elem::S16, 2),
                imgproc::ImageView::wrap(data + 4 * pixels, 2 * pixels, size.width, size.height, 2 * size.width, imgproc::Elem::U16, 1)};
    }

    void initPlane(Plane& plane, int scale, bool cropMoved) {
        const auto params = undistortParams(cameraMatrix, newCameraMatrix, distCoeffs, static_cast<float>(scale));
        const imgproc::Size frameSize{static_cast<int>(srcWidth) / scale, static_cast<int>(srcHeight) / scale};
        const imgproc::Size cropSize{static_cast<int>(dstWidth) / scale, static_cast<int>(dstHeight) / scale};
        const auto window = windowOfFrame(params, frameSize, cropSize);
        if(!window || !cropMoved) {
            const auto [xy, frac] = mapViews(plane.cropMemory, cropSize);
            initUndistortMap(params, refinement.get(), xy, frac);
            const auto buffer = gpu::importOf(imports, plane.cropMemory);
            plane.map = buffer ? imgproc::gpu::MapCopy({xy, frac}, buffer) : imgproc::gpu::MapCopy({xy, frac});
            return;
        }
        if(!plane.frame) {
            const auto [xy, frac] = mapViews(plane.frameMemory, frameSize);
            plane.frame.emplace(xy, frac);
        }
        plane.map = imgproc::gpu::MapCopy(plane.frame->window(params, refinement.get(), *window), gpu::importOf(imports, plane.frameMemory));
    }

    void initMaps(std::array<float, 9> cameraMatrix,
                  std::array<float, 9> newCameraMatrix,
                  std::vector<float> distCoeffs,
                  dai::ImgFrame::Type type,
                  uint32_t srcWidth,
                  uint32_t srcHeight,
                  uint32_t dstWidth,
                  uint32_t dstHeight) {
        const bool cropMoved = !full.map.view().xy.empty() && cameraMatrix == this->cameraMatrix && distCoeffs == this->distCoeffs && srcWidth == this->srcWidth
                               && srcHeight == this->srcHeight;
        if(!cropMoved) full = {};
        if(!cropMoved || type != this->type) half = {};
        this->cameraMatrix = std::move(cameraMatrix);
        this->newCameraMatrix = std::move(newCameraMatrix);
        this->distCoeffs = std::move(distCoeffs);
        this->type = type;
        this->srcWidth = srcWidth;
        this->srcHeight = srcHeight;
        this->dstWidth = dstWidth;
        this->dstHeight = dstHeight;
        initPlane(full, 1, cropMoved);
        if(type == ImgFrame::Type::NV12 || type == ImgFrame::Type::YUV420p) initPlane(half, 2, cropMoved);
    }

   public:
    using Undistort::Undistort;

    BuildStatus build(std::array<float, 9> cameraMatrix,
                      std::array<float, 9> newCameraMatrix,
                      std::vector<float> distCoeffs,
                      dai::ImgFrame::Type type,
                      uint32_t srcWidth,
                      uint32_t srcHeight,
                      uint32_t dstWidth,
                      uint32_t dstHeight) override {
        if(distCoeffs.empty()) return BuildStatus::NOT_USED;
        if(!validUndistortMatrix(cameraMatrix)) {
            logger->error("Invalid camera matrix provided for undistortion, will not be applied ({},{},{},{},{},{},{},{},{})",
                          cameraMatrix[0],
                          cameraMatrix[1],
                          cameraMatrix[2],
                          cameraMatrix[3],
                          cameraMatrix[4],
                          cameraMatrix[5],
                          cameraMatrix[6],
                          cameraMatrix[7],
                          cameraMatrix[8]);
            return BuildStatus::ERROR;
        }
        try {
            if(!validUndistortMatrix(newCameraMatrix)) {
                if(type != this->type || srcWidth != this->srcWidth || srcHeight != this->srcHeight || distCoeffs != this->distCoeffs
                   || cameraMatrix != this->cameraMatrix || this->dstWidth != srcWidth || this->dstHeight != srcHeight
                   || this->newCameraMatrix != cameraMatrix) {  // Undistort alpha is not applied here: fine for resizers only
                    initMaps(cameraMatrix, cameraMatrix, std::move(distCoeffs), type, srcWidth, srcHeight, srcWidth, srcHeight);
                    return BuildStatus::TWO_SHOT;
                }
                return BuildStatus::TWO_SHOT_REUSED;
            }

            if(type != this->type || srcWidth != this->srcWidth || srcHeight != this->srcHeight || dstWidth != this->dstWidth || dstHeight != this->dstHeight
               || distCoeffs != this->distCoeffs || cameraMatrix != this->cameraMatrix || newCameraMatrix != this->newCameraMatrix) {
                initMaps(cameraMatrix, newCameraMatrix, std::move(distCoeffs), type, srcWidth, srcHeight, dstWidth, dstHeight);
                return BuildStatus::ONE_SHOT;
            }
            return BuildStatus::ONE_SHOT_REUSED;
        } catch(const std::exception& ex) {
            logger->warn("ImageManip | Undistort on the GPU | {}", ex.what());
            return BuildStatus::ERROR;
        }
    }

    void undistort(const UndistortInput& srcI, const UndistortInput& dstI, uint32_t) override {
        const bool isHalf = !half.map.view().xy.empty() && dstI.width == dstWidth / 2 && dstI.height == dstHeight / 2;
        if(full.map.view().xy.empty() || (!isHalf && (dstI.width != dstWidth || dstI.height != dstHeight))) {
            throw std::runtime_error("UndistortGpuImpl: the maps of this output size are not initialized");
        }
        const auto elem = srcI.bpp == 2 ? imgproc::Elem::U16 : imgproc::Elem::U8;
        const auto s = srcI.data->getOffsetData();
        const auto d = dstI.data->getOffsetData();
        const auto src = imgproc::ConstImageView::wrap(s.data(),
                                                       s.size(),
                                                       static_cast<int>(srcI.width),
                                                       static_cast<int>(srcI.height),
                                                       static_cast<std::int64_t>(srcI.stride),
                                                       elem,
                                                       static_cast<int>(srcI.channels));
        const auto dst = imgproc::ImageView::wrap(d.data(),
                                                  d.size(),
                                                  static_cast<int>(dstI.width),
                                                  static_cast<int>(dstI.height),
                                                  static_cast<std::int64_t>(dstI.stride),
                                                  elem,
                                                  static_cast<int>(dstI.channels));
        const imgproc::BorderValue value = isHalf ? imgproc::BorderValue{127, 127, 0, 0} : imgproc::BorderValue{0, 0, 0, 0};
        const auto& map = isHalf ? half.map : full.map;
        const bool gpuSupported = (elem == imgproc::Elem::U8 && srcI.channels >= 1 && srcI.channels <= 3) || (elem == imgproc::Elem::U16 && srcI.channels == 1);
        if(!gpuSupported || gpuFailed) {
            imgproc::Image alignedSrc;
            imgproc::AlignedTarget target(dst);
            imgproc::remapLinear(imgproc::alignedView(src, alignedSrc), target.view(), map.view(), imgproc::Border::Constant, value);
            target.commit();
            return;
        }
        const auto alignedSrc = imgproc::alignedView(src, srcCopies.emplace_back());
        const auto& target = dstTargets.emplace_back(dst);
        imgproc::gpu::PlaneJob job;
        job.src = alignedSrc;
        job.dst = target.view();
        job.value = value;
        job.remap = &map;
        job.srcBuffer = importBuffer(alignedSrc.data() == src.data() ? srcI.data : nullptr, "source");
        job.dstBuffer = importBuffer(target.view().data() == dst.data() ? dstI.data : nullptr, "destination");
        jobs.push_back(job);
    }

    void finish() override {
        auto pending = std::move(jobs);
        jobs.clear();
        if(!pending.empty() && !imgproc::gpu::planes(pending.data(), pending.size())) {
            gpuFailed = true;
            logger->warn("ImageManip | Undistort on the GPU failed, falling back to the CPU");
        }
        for(const auto& target : dstTargets) target.commit();
        dstTargets.clear();
        srcCopies.clear();
        held.clear();
    }
};

}  // namespace

class WarpQ : public Warp {
    enum class OptOp : uint8_t {
        PERSPECTIVE,
        AFFINE,
        CROP,
        SCALE_DOWN,
        SCALE_UP,
        SCALE,
    } optOp = OptOp::PERSPECTIVE;

    using Backend = dai::ImageManipProperties::Backend;

    Backend backend;

    bool gpuEnabled = false;
    imgproc::gpu::ImportCache gpuImports;
    std::vector<imgproc::gpu::PlaneJob> gpuJobs;
    std::vector<std::shared_ptr<const imgproc::gpu::Buffer>> gpuHeld;
    std::deque<imgproc::Image> gpuSrcCopies;
    std::deque<imgproc::AlignedTarget> gpuDstTargets;

    bool hwScalerEnabled = true;
    bool dsImgInitialized = false;
    ImgFrame::Type dsImgType = ImgFrame::Type::NONE;
    bool firstFrameOver = false;
    DsImgDispatcher dsImg;
    std::shared_ptr<AcceleratorMemory> dsImgAux;
    FrameSpecs dsImgAuxSpecs;
    bool canUseAccelerator();
    bool hwDownscale(const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst, const ImgFrame::Type type);
    bool fastCvDownscaleu8(const std::shared_ptr<OffsetMemory> src,
                           std::shared_ptr<OffsetMemory> dst,
                           size_t srcWidth,
                           size_t srcHeight,
                           size_t srcStride,
                           size_t dstWidth,
                           size_t dstHeight,
                           size_t dstStride,
                           uint16_t numChannels);

    bool fastCvEnabled = true;
    bool fastCvInitialized = false;

    std::shared_ptr<DmaHeapMemory> auxFrame;

    std::unique_ptr<Undistort> undistortImpl;

    struct WarpMap {
        std::array<float, 9> matrix{};
        bool perspective = false;
        std::size_t width = 0;
        std::size_t height = 0;
        imgproc::FixedMap map;
    };
    std::array<WarpMap, 2> warpMaps;
    std::array<imgproc::ResizePlan, 2> resizePlans;
    struct GpuCopies {
        imgproc::gpu::MapCopy map;
        imgproc::gpu::AffineTables tables;
        imgproc::gpu::ResizeTables resize;
    };
    std::array<GpuCopies, 2> gpuCopies;
    struct GpuPlane {
        const imgproc::gpu::Buffer* src = nullptr;
        const imgproc::gpu::Buffer* dst = nullptr;
    };

    void transform(const std::shared_ptr<OffsetMemory> srcData,
                   std::shared_ptr<OffsetMemory> dstData,
                   const size_t srcWidth,
                   const size_t srcHeight,
                   const size_t srcStride,
                   const size_t dstWidth,
                   const size_t dstHeight,
                   const size_t dstStride,
                   const uint16_t numChannels,
                   const uint16_t bpp,
                   const std::array<std::array<float, 3>, 3> matrix,
                   const std::array<uint32_t, 3>& backgroundColor,
                   const GpuPlane* gpu = nullptr);
    bool shouldUseGpuForFrame(std::size_t dstFrameWidth, std::size_t dstFrameHeight) const;
    bool shouldUseGpuWarp() const;

   public:
    void init(const ImageManipProperties& props) override {
        fastCvEnabled = props.performanceMode != ImageManipProperties::PerformanceMode::PERFORMANCE;
        if(fastCvEnabled && !fastCvInitialized) {
            fastCvInitialized = true;
            fcvOperationMode operMode = FASTCV_OP_PERFORMANCE;
            switch(props.performanceMode) {
                case ImageManipProperties::PerformanceMode::BALANCED:
                    operMode = FASTCV_OP_PERFORMANCE;
                    break;
                case ImageManipProperties::PerformanceMode::LOW_POWER:
                    operMode = FASTCV_OP_LOW_POWER;
                    break;
                default:
                    break;
            }
            fcvInit(operMode);
        }

        backend = props.backend;
        gpuEnabled = props.backend == ImageManipProperties::Backend::GPU || props.backend == ImageManipProperties::Backend::AUTO && utils::hasGPU();
        hwScalerEnabled = props.backend == ImageManipProperties::Backend::HW;
        if(hwScalerEnabled) dsImg.registerNode();
        if(gpuEnabled && shouldUseGpuForFrame(props.initialConfig.base.outputWidth, props.initialConfig.base.outputHeight)) {
            if(!dai::gate::gpu::ready() || !imgproc::gpu::warmupPlanes()) {
                gpuEnabled = false;
                logger->warn("ImageManip | OpenCL GPU warmup failed, falling back to CPU");
            }
        }
        logger->info("GPU enabled: {}, hardware accelerator enabled: {}", gpuEnabled, hwScalerEnabled);
    }
    void build(const FrameSpecs srcFrameSpecs,
               const FrameSpecs dstFrameSpecs,
               const ImgFrame::Type type,
               const std::array<std::array<float, 3>, 3> matrix,
               std::vector<std::array<std::array<float, 2>, 4>> srcCorners) override;
    void buildUndistort(bool enable,
                        const std::array<float, 9>& cameraMatrix,
                        const std::array<float, 9>& newCameraMatrix,
                        const std::vector<float>& distCoeffs,
                        const std::optional<float> alpha,
                        const ImgFrame::Type type,
                        const uint32_t srcWidth,
                        const uint32_t srcHeight,
                        const uint32_t dstWidth,
                        const uint32_t dstHeight) override;

    void apply(const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst) override;
};

class ColorChangeQ : public ColorChange {
    std::shared_ptr<AcceleratorMemory> ccAuxFrame;

   public:
    void build(const FrameSpecs srcFrameSpecs, const FrameSpecs dstFrameSpecs, const ImgFrame::Type typeFrom, const ImgFrame::Type typeTo);

    void apply(const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst);
};

void setDstMetadata(const impl::ImageManipOperations<DmaHeapMemory, ColorChangeQ, WarpQ>& manip, const ImgFrame& srcFrame, ImgFrame& dstFrame) {
    auto outType = manip.getOutputFrameType();
    auto dstSpecs = manip.getOutputFrameSpecs(outType);
    dstFrame.setBufferMetadataFrom(&srcFrame);
    dstFrame.sourceFb = srcFrame.sourceFb;
    dstFrame.cam = srcFrame.cam;
    dstFrame.instanceNum = srcFrame.instanceNum;
    dstFrame.category = srcFrame.category;
    dstFrame.event = srcFrame.event;
    dstFrame.fb.height = dstSpecs.height;
    dstFrame.fb.width = dstSpecs.width;
    dstFrame.fb.stride = dstSpecs.p1Stride;
    dstFrame.fb.p1Offset = dstSpecs.p1Offset;
    dstFrame.fb.p2Offset = dstSpecs.p2Offset;
    dstFrame.fb.p3Offset = dstSpecs.p3Offset;
    dstFrame.setType(outType);

    if(manip.undistortEnabled()) {
        const auto sourceSize = srcFrame.transformation.getSourceSize();
        const auto undistortBaseIntrinsics =
            getUndistortBaseIntrinsics(srcFrame.transformation, srcFrame.getWidth(), srcFrame.getHeight(), manip.getUndistortAlpha());
        constexpr std::array<std::array<float, 3>, 3> toEdges{{{1, 0, 0.5f}, {0, 1, 0.5f}, {0, 0, 1}}};
        constexpr std::array<std::array<float, 3>, 3> toCenters{{{1, 0, -0.5f}, {0, 1, -0.5f}, {0, 0, 1}}};
        const auto undistortMatrix =
            impl::matmul(impl::matmul(toEdges, impl::matmul(undistortBaseIntrinsics, srcFrame.transformation.getSourceIntrinsicMatrixInv())), toCenters);

        dstFrame.transformation = ImgTransformation(sourceSize.first,  // From source metadata, so the full source-to-output transform applies directly
                                                    sourceSize.second,
                                                    srcFrame.transformation.getSourceIntrinsicMatrix(),
                                                    srcFrame.transformation.getDistortionModel(),
                                                    {},
                                                    srcFrame.transformation.getExtrinsics());
        dstFrame.transformation.addSrcCrops(srcFrame.transformation.getSrcCrops());
        dstFrame.transformation.addTransformation(undistortMatrix);
    } else {
        dstFrame.transformation = srcFrame.transformation;
    }
    dstFrame.transformation.addSrcCrops(manip.getSrcCrops(dstFrame.transformation));
    dstFrame.transformation.addTransformation(manip.getMatrix());
    dstFrame.transformation.setSize(dstSpecs.width, dstSpecs.height);
}

void ImageManip::run() {
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");
    impl::ImageManipOperations<DmaHeapMemory, ColorChangeQ, WarpQ> manip(properties, logger);
    std::shared_ptr<DmaFramePool> pool = nullptr;
    const bool refine = getParentPipeline().isDistortionRefinementEnabled();
    dai::utility::ImageRefinementLookup refinements([this] { return getParentPipeline().getEepromData(); });

    impl::loop<ImageManip>(
        *this,
        properties.initialConfig,
        logger,
        [this](auto tAbsoluteBeginning, auto tGotInput, auto tProcessed, auto tAbsoluteEnd) {
            dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
        },
        [&](const ImageManipConfig& config, const ImgFrame& frame) {
            auto start = std::chrono::steady_clock::now();
            auto srcFrameSpecs = impl::getSrcFrameSpecs(frame.fb);
            manip.build(config.base, config.outputFrameType, srcFrameSpecs, frame.getType());
            if(config.base.undistort) {
                auto undistortBaseIntrinsics = getUndistortBaseIntrinsics(frame.transformation, frame.getWidth(), frame.getHeight(), std::nullopt);
                auto newCameraMatrix = impl::matmul(impl::atPixelCenters(manip.getMatrix()), undistortBaseIntrinsics);
                if(refine) {
                    manip.setDistortionRefinement(
                        refinements.find(static_cast<CameraBoardSocket>(frame.getInstanceNum()), frame.transformation.getDistortionCoefficients()));
                }
                manip.buildUndistort(true,
                                     flatten(frame.transformation.getIntrinsicMatrix()),
                                     flatten(newCameraMatrix),
                                     frame.transformation.getDistortionCoefficients(),
                                     std::nullopt,
                                     frame.getType(),
                                     frame.getWidth(),
                                     frame.getHeight(),
                                     manip.getOutputWidth(),
                                     manip.getOutputHeight());
            } else {
                manip.buildUndistort(
                    false, {}, {}, {}, std::nullopt, frame.getType(), frame.getWidth(), frame.getHeight(), manip.getOutputWidth(), manip.getOutputHeight());
            }
            logger->trace("ImageManip took '{}' ms", std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start).count());
            return manip.getOutputSize();
        },
        [&](size_t outputSize) {
            if(pool == nullptr || pool->getFrameDataSize() < outputSize) {
                pool = DmaFramePool::create(properties.numFramesPool, outputSize);
            }
            auto frame = pool->tryGet();
            if(!frame) {
                auto newPoolSize = std::min(properties.maxPoolSize / (unsigned int)outputSize, 30u);  // 30: more frames is overkill even for HFR
                if(newPoolSize > pool->getCapacity()) {
                    pool = DmaFramePool::create(newPoolSize, outputSize);
                    logger->info(
                        "ImageManip | pool ran out of frames, resizing pool to {} frames with a total size of {}B", newPoolSize, newPoolSize * outputSize);
                }
                frame = pool->get();  // Memory use can exceed maxPoolSize here: the frames of the old pool are still live
            }
            return frame;
        },
        [&](const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst) {
            auto start = std::chrono::steady_clock::now();
            auto out = manip.apply(src, std::move(dst));
            logger->trace("ImageManip | benchmark | apply | {}us",
                          std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start).count());
            return out;
        },
        [&](const ImgFrame& srcFrame, ImgFrame& dstFrame) { setDstMetadata(manip, srcFrame, dstFrame); });
}

void ManipResizer::runThreadedResizer(int numFramesPool,
                                      std::function<std::shared_ptr<ImgFrame>(std::shared_ptr<ImgFrame>)> prepareSend,
                                      bool useCpu,
                                      std::shared_ptr<spdlog::async_logger> pLogger) {
    isRunning = true;
    fcvInit(FASTCV_OP_PERFORMANCE);
    auto logger = std::make_shared<spdlog::async_logger>(*pLogger);
    this->resizerThread = std::make_unique<std::thread>([this, numFramesPool, logger, prepareSend, useCpu]() {
        ImageManipProperties properties;
        properties.initialConfig = cfg;
        if(useCpu) {  // Undistort on the GPU: AUTO undistorts small frames on the CPU, about 3x slower than the GPU mesh
            properties.backend = ImageManipProperties::Backend::CPU;
        } else if(cfg.base.undistort && utils::hasGPU()) {
            properties.backend = ImageManipProperties::Backend::GPU;
        } else {
            properties.backend = ImageManipProperties::Backend::AUTO;
        }
        properties.performanceMode = ImageManipProperties::PerformanceMode::PERFORMANCE;
        impl::ImageManipOperations<DmaHeapMemory, ColorChangeQ, WarpQ> manip(properties, logger);

        std::shared_ptr<DmaFramePool> pool = nullptr;

        bool first = true;
        try {
            while(isRunning) {
                auto msg = inQ.get<dai::ImgFrame>();
                if(!msg) continue;
                if(first) {
                    first = false;
                    auto srcFrameSpecs = impl::getSrcFrameSpecs(msg->fb);
                    manip.build(cfg.base, cfg.outputFrameType, srcFrameSpecs, msg->getType());
                    auto undistortBaseIntrinsics = getUndistortBaseIntrinsics(msg->transformation, msg->getWidth(), msg->getHeight(), alphaScaling);
                    auto newCameraMatrix = impl::matmul(impl::atPixelCenters(manip.getMatrix()), undistortBaseIntrinsics);
                    if(refinements) {
                        manip.setDistortionRefinement(
                            refinements->find(static_cast<CameraBoardSocket>(msg->getInstanceNum()), msg->transformation.getDistortionCoefficients()));
                    }
                    manip.buildUndistort(cfg.base.undistort,
                                         flatten(msg->transformation.getIntrinsicMatrix()),
                                         flatten(newCameraMatrix),
                                         msg->transformation.getDistortionCoefficients(),
                                         alphaScaling,
                                         msg->getType(),
                                         msg->getWidth(),
                                         msg->getHeight(),
                                         manip.getOutputWidth(),
                                         manip.getOutputHeight());
                    pool = DmaFramePool::create(numFramesPool, manip.getOutputSize());
                }
                auto dst = pool->get();
                dst->data->setSize(dst->data->getMaxSize());

                std::shared_ptr<OffsetMemory> srcMem = ConvertedOffsetMemory::convert(msg->data);
                manip.apply(srcMem, ConvertedOffsetMemory::convert(dst->data));
                setDstMetadata(manip, *msg, *dst);

                outQ.send(prepareSend(dst));
            }
        } catch(const std::exception& e) {
            logger->error("Resizer encountered an error: {}", e.what());
        }
    });
}

void ManipResizer::stop() {
    isRunning = false;
    inQ.close();
}
void ManipResizer::join() {
    if(resizerThread != nullptr && resizerThread->joinable()) resizerThread->join();
}

static void printImgFrame(const ImgFrame& img) {
    printf(
        "fb: p1: %p, size: %ld, w: %d, h: %d, stride: %d, "
        "planeStride: %d, Bpp: %lf, type: %d, p1_ofs: %d, p2_ofs: %d\n",
        img.getData().data(),
        img.getData().size(),
        img.getWidth(),
        img.getHeight(),
        img.getStride(),
        img.getPlaneStride(),
        img.getBytesPerPixel(),
        (int)img.getType(),
        img.fb.p1Offset,
        img.fb.p2Offset);
}

inline bool float_eq(float a, float b) {
    return fabs(a - b) <= 1e-6f;
}
inline bool pxl_eq(float a, float b) {
    return fabs(a - b) <= 1e-1f;
}

std::size_t ceilDiv(std::size_t value, std::size_t divisor) {
    return (value + divisor - 1) / divisor;
}

bool matrixIsAfine(const std::array<std::array<float, 3>, 3>& matrix) {
    return float_eq(matrix[2][0], 0.f) && float_eq(matrix[2][1], 0.f) && float_eq(matrix[2][2], 1.f);
}
bool matrixIsCroppedScale(const std::array<std::array<float, 3>, 3>& matrix) {
    return float_eq(matrix[0][1], 0.f) && float_eq(matrix[1][0], 0.f) && matrixIsAfine(matrix) && matrix[0][0] > 0.f && matrix[1][1] > 0.f;
}
bool matrixIsScale(const std::array<std::array<float, 3>, 3>& matrix) {
    return float_eq(matrix[0][2], 0.f) && float_eq(matrix[1][2], 0.f) && matrixIsCroppedScale(matrix);
}
bool matrixIsCrop(const std::array<std::array<float, 3>, 3>& matrix) {
    return float_eq(matrix[0][0], 1.f) && float_eq(matrix[1][1], 1.f) && matrixIsCroppedScale(matrix);
}

void WarpQ::build(const FrameSpecs srcFrameSpecs,
                  const FrameSpecs dstFrameSpecs,
                  const ImgFrame::Type type,
                  const std::array<std::array<float, 3>, 3> matrix,
                  std::vector<std::array<std::array<float, 2>, 4>> srcCorners) {
    this->matrix = matrix;
    this->type = type;
    this->srcSpecs = srcFrameSpecs;
    this->dstSpecs = dstFrameSpecs;

    const uint32_t inWidth = srcFrameSpecs.width;
    const uint32_t inHeight = srcFrameSpecs.height;
    this->sourceMinX = 0;
    this->sourceMaxX = inWidth;
    this->sourceMinY = 0;
    this->sourceMaxY = inHeight;
    for(const auto& corners : srcCorners) {
        auto [minx, maxx, miny, maxy] = getOuterRect(std::vector<std::array<float, 2>>(corners.begin(), corners.end()));
        this->sourceMinX = std::max(this->sourceMinX, (size_t)std::floor(std::max(minx, 0.f)));
        this->sourceMinY = std::max(this->sourceMinY, (size_t)std::floor(std::max(miny, 0.f)));
        this->sourceMaxX = std::min(this->sourceMaxX, (size_t)std::ceil(maxx));
        this->sourceMaxY = std::min(this->sourceMaxY, (size_t)std::ceil(maxy));
    }
    if(this->sourceMinX >= this->sourceMaxX || this->sourceMinY >= this->sourceMaxY) throw std::runtime_error("Initial crop is outside the source image");

    if(matrixIsCrop(this->matrix))
        optOp = OptOp::CROP;
    else if(matrixIsCroppedScale(this->matrix)) {
        if(this->matrix[0][0] >= 1.f && this->matrix[1][1] >= 1.f)
            optOp = OptOp::SCALE_UP;
        else if(this->matrix[0][0] <= 1.f && this->matrix[1][1] <= 1.f)
            optOp = OptOp::SCALE_DOWN;
        else
            optOp = OptOp::SCALE;
    } else if(matrixIsAfine(this->matrix))
        optOp = OptOp::AFFINE;
    else
        optOp = OptOp::PERSPECTIVE;

    if(optOp == OptOp::AFFINE || optOp == OptOp::PERSPECTIVE) {
        const std::size_t padding = (type == ImgFrame::Type::NV12 || type == ImgFrame::Type::YUV420p) ? 2 : 1;
        this->sourceMaxX = std::min(this->sourceMaxX + padding, static_cast<std::size_t>(inWidth));
        this->sourceMaxY = std::min(this->sourceMaxY + padding, static_cast<std::size_t>(inHeight));
    }

    if(gpuEnabled && shouldUseGpuForFrame(this->dstSpecs.width, this->dstSpecs.height)) {
        gpuEnabled = gpu::ready();
        if(!gpuEnabled) {
            logger->warn("GPU backend is selected but the GPU is not available. Using the CPU backend instead.");
        }
    }
    if(optOp == OptOp::SCALE_DOWN && canUseAccelerator() && (this->sourceMinX > 0u || this->sourceMinY > 0u)) {
        uint32_t srcContentWidth = this->sourceMaxX - this->sourceMinX;
        uint32_t srcContentHeight = this->sourceMaxY - this->sourceMinY;
        auto imgSpecs = impl::getDstFrameSpecs(srcContentWidth, srcContentHeight, this->type);
        dsImgAuxSpecs = imgSpecs;
        dsImgAux = AcceleratorMemory::create(impl::getAlignedOutputFrameSize(this->type, imgSpecs.width, imgSpecs.height));
    }
}

void WarpQ::buildUndistort(bool enable,
                           const std::array<float, 9>& cameraMatrix,
                           const std::array<float, 9>& newCameraMatrix,
                           const std::vector<float>& distCoeffs,
                           const std::optional<float> alpha,
                           const ImgFrame::Type type,
                           const uint32_t srcWidth,
                           const uint32_t srcHeight,
                           const uint32_t dstWidth,
                           const uint32_t dstHeight) {
    if(enable) {
        this->alphaScaling = alpha;

        auto buildWithOpenCv = [&]() {
            if(dynamic_cast<UndistortOpenCvImpl*>(undistortImpl.get()) == nullptr || undistortImpl->refinement != refinement) {
                undistortImpl = std::make_unique<UndistortOpenCvImpl>(this->logger, refinement);
            }
            return undistortImpl->build(cameraMatrix, newCameraMatrix, distCoeffs, type, srcWidth, srcHeight, dstWidth, dstHeight);
        };

        Undistort::BuildStatus undistortStatus = Undistort::BuildStatus::NOT_USED;
        if(gpuEnabled && shouldUseGpuForFrame(dstWidth, dstHeight)) {
            if(dynamic_cast<UndistortGpuImpl*>(undistortImpl.get()) == nullptr || undistortImpl->refinement != refinement) {
                undistortImpl = std::make_unique<UndistortGpuImpl>(this->logger, refinement);
            }
            undistortStatus = undistortImpl->build(cameraMatrix, newCameraMatrix, distCoeffs, type, srcWidth, srcHeight, dstWidth, dstHeight);
            if(undistortStatus == Undistort::BuildStatus::ERROR) {
                this->logger->warn("ImageManip | Undistort on the GPU unavailable, falling back to the CPU");
                undistortStatus = buildWithOpenCv();
            }
        } else {
            undistortStatus = buildWithOpenCv();
        }
        if(undistortStatus == Undistort::BuildStatus::ONE_SHOT || undistortStatus == Undistort::BuildStatus::TWO_SHOT) {
            const bool onGpu = dynamic_cast<UndistortGpuImpl*>(undistortImpl.get()) != nullptr;
            this->logger->debug("ImageManip | Undistortion backend: {}", onGpu ? "GPU" : "CPU");
        }

        switch(undistortStatus) {
            case Undistort::BuildStatus::ONE_SHOT:
            case Undistort::BuildStatus::ONE_SHOT_REUSED:
                this->enableUndistort = true;
                this->undistortOneShot = true;
                break;
            case Undistort::BuildStatus::TWO_SHOT:
            case Undistort::BuildStatus::TWO_SHOT_REUSED:
                this->enableUndistort = true;
                this->undistortOneShot = false;
                this->alphaScaling = std::nullopt;  // Alpha scaling is not supported for two-shot undistortion
                break;
            case Undistort::BuildStatus::NOT_USED:
            case Undistort::BuildStatus::ERROR:
                this->enableUndistort = false;
                this->undistortOneShot = false;
                break;
        }

        if(this->enableUndistort && !this->undistortOneShot) {
            auto frameSize = getAlignedOutputFrameSize(type, srcWidth, srcHeight);
            if(!auxFrame || auxFrame->getOffsetSize() < frameSize) {
                auxFrame = std::make_shared<DmaHeapMemory>(frameSize);
            }
        }
    } else {
        undistortImpl = nullptr;
        this->enableUndistort = false;
        this->undistortOneShot = false;
    }
}

void simpleSetBackground(uint8_t* dst,
                         const size_t dstWidth,
                         const size_t dstHeight,
                         const size_t dstStride,
                         const size_t bpp,
                         const size_t numChannels,
                         const size_t offsetLeft,
                         const size_t offsetRight,
                         const size_t offsetTop,
                         const size_t offsetBottom,
                         const std::array<uint32_t, 3>& background,
                         spdlog::logger& logger) {
    const size_t elWidth = numChannels * bpp;
    if(offsetLeft > dstWidth || offsetRight > dstWidth - offsetLeft || offsetTop > dstHeight || offsetBottom > dstHeight - offsetTop || elWidth == 0
       || dstWidth > dstStride / elWidth) {
        logger.error("Invalid background geometry: output {}x{} (stride {}), offsets l{} r{} t{} b{}",
                     dstWidth,
                     dstHeight,
                     dstStride,
                     offsetLeft,
                     offsetRight,
                     offsetTop,
                     offsetBottom);
        throw std::runtime_error("Background geometry lies outside the destination image");
    }
    const size_t dstSize = dstHeight * dstStride;
    const size_t contentHeight = dstHeight - offsetTop - offsetBottom;
    const size_t contentWidth = dstWidth - offsetLeft - offsetRight;
    uint8_t* dstStart = dst + offsetTop * dstStride + offsetLeft;
    const bool uniformBackground = numChannels == 1 || numChannels == 2 && background[0] == background[1]
                                   || numChannels == 3 && background[0] == background[1] && background[1] == background[2];
    if(contentWidth == 0 || contentHeight == 0) {
        if(uniformBackground) {
            memset(dst, background[0], dstSize);
        } else {
            for(auto i = 0U; i < dstHeight; ++i) {
                uint8_t* rowStart = dst + i * dstStride;
                for(auto j = 0U; j < dstWidth; ++j) {
                    for(auto k = 0U; k < elWidth; ++k) {
                        *(rowStart + j * elWidth + k) = background[k];
                    }
                }
            }
        }
        return;
    }
    if(uniformBackground) {
        if(offsetTop + offsetLeft > 0) memset(dst, background[0], offsetTop * dstStride + offsetLeft * elWidth);
        if(offsetRight + offsetBottom > 0)
            memset(dst + dstSize - (offsetBottom + 1) * dstStride + (dstWidth - offsetRight) * elWidth,
                   background[0],
                   (offsetBottom + 1) * dstStride - (dstWidth - offsetRight) * elWidth);
        if(offsetLeft > 0 || offsetRight > 0) {
            for(auto i = 0U; i < contentHeight; ++i) {
                uint8_t* rowStart = dst + (offsetTop + i) * dstStride;
                if(i == 0U && offsetRight > 0) {
                    memset(rowStart + (dstWidth - offsetRight) * elWidth, background[0], offsetRight * elWidth);
                } else if(i == contentHeight - 1 && offsetLeft > 0) {
                    memset(rowStart, background[0], offsetLeft * elWidth);
                } else {
                    if(offsetLeft > 0) memset(rowStart, background[0], offsetLeft * elWidth);
                    if(offsetRight > 0) memset(rowStart + (dstWidth - offsetRight) * elWidth, background[0], offsetRight * elWidth);
                }
            }
        }
    } else {
        if(offsetTop > 0) {
            for(auto i = 0U; i < offsetTop; ++i) {
                uint8_t* rowStart = dst + i * dstStride;
                for(auto j = 0U; j < dstWidth; ++j) {
                    for(auto k = 0U; k < elWidth; ++k) {
                        *(rowStart + j * elWidth + k) = background[k];
                    }
                }
            }
        }
        if(offsetBottom > 0) {
            for(auto i = dstHeight - offsetBottom; i < dstHeight; ++i) {
                uint8_t* rowStart = dst + i * dstStride;
                for(auto j = 0U; j < dstWidth; ++j) {
                    for(auto k = 0U; k < elWidth; ++k) {
                        *(rowStart + j * elWidth + k) = background[k];
                    }
                }
            }
        }
        if(offsetLeft > 0 || offsetRight > 0) {
            for(auto i = 0U; i < contentHeight; ++i) {
                uint8_t* rowStart = dst + (offsetTop + i) * dstStride;
                if(offsetLeft > 0)
                    for(auto j = 0U; j < offsetLeft; ++j) {
                        for(auto k = 0U; k < elWidth; ++k) {
                            *(rowStart + j * elWidth + k) = background[k];
                        }
                    }
                if(offsetRight > 0)
                    for(auto j = dstWidth - offsetRight; j < dstWidth; ++j) {
                        for(auto k = 0U; k < elWidth; ++k) {
                            *(rowStart + j * elWidth + k) = background[k];
                        }
                    }
            }
        }
    }
}

bool WarpQ::fastCvDownscaleu8(const std::shared_ptr<OffsetMemory> src,
                              std::shared_ptr<OffsetMemory> dst,
                              size_t srcWidth,
                              size_t srcHeight,
                              size_t srcStride,
                              size_t dstWidth,
                              size_t dstHeight,
                              size_t dstStride,
                              uint16_t numChannels) {
    if(!fastCvEnabled) return false;
    if((float)srcWidth / (float)dstWidth > 20.f || (float)srcHeight / (float)dstHeight > 20.f) {  // Limitation of downscaler
        return false;
    }
    if(numChannels == 1)
        fcvRun([&]() { fcvScaleDownMNu8(src->getData().data(), srcWidth, srcHeight, srcStride, dst->getData().data(), dstWidth, dstHeight, dstStride); });
    else if(numChannels == 2)
        fcvRun([&]() {
            fcvScaleDownMNInterleaveu8(src->getData().data(), srcWidth, srcHeight, srcStride, dst->getData().data(), dstWidth, dstHeight, dstStride);
        });
    else
        return false;
    return true;
}

void copyData(const uint8_t* __restrict__ src,
              uint8_t* __restrict__ dst,
              const size_t width,
              const size_t height,
              const size_t srcStride,
              const size_t dstStride,
              const size_t bpp,
              const size_t numChannels) {
    for(auto i = 0U; i < height; ++i) {
        const uint8_t* srcStart = src + i * srcStride;
        std::copy(srcStart, srcStart + width * bpp * numChannels, dst + i * dstStride);
    }
}
void crop(const uint8_t* __restrict__ src,
          uint8_t* __restrict__ dst,
          const size_t srcStride,
          const size_t dstStride,
          const size_t offsetX,
          const size_t offsetY,
          const size_t width,
          const size_t height,
          const size_t bpp,
          const size_t numChannels) {
    size_t srcOffset = offsetY * srcStride + offsetX * bpp * numChannels;
    copyData(src + srcOffset, dst, width, height, srcStride, dstStride, bpp, numChannels);
}

bool WarpQ::hwDownscale(const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst, const ImgFrame::Type type) {
    float offsetX = this->matrix[0][0] * (float)this->sourceMinX + this->matrix[0][1] * (float)this->sourceMinY + this->matrix[0][2];
    float offsetY = this->matrix[1][0] * (float)this->sourceMinX + this->matrix[1][1] * (float)this->sourceMinY + this->matrix[1][2];
    float scaleX = this->matrix[0][0];
    float scaleY = this->matrix[1][1];
    size_t appliedSrcWidth = this->sourceMaxX - this->sourceMinX;
    size_t appliedSrcHeight = this->sourceMaxY - this->sourceMinY;
    float scaleWidth = scaleX * (float)appliedSrcWidth;
    float scaleHeight = scaleY * (float)appliedSrcHeight;
    size_t dstContentWidth = fabs(scaleWidth - (float)this->dstSpecs.width) <= std::max(scaleWidth * SIZE_EQUALITY_THRESHOLD_MULTIPLIER, 0.5f)
                                 ? this->dstSpecs.width
                                 : roundf(scaleWidth);
    size_t dstContentHeight = fabs(scaleHeight - (float)this->dstSpecs.height) <= std::max(scaleHeight * SIZE_EQUALITY_THRESHOLD_MULTIPLIER, 0.5f)
                                  ? this->dstSpecs.height
                                  : roundf(scaleHeight);

    if(!pxl_eq(offsetX, 0.f) || !pxl_eq(offsetY, 0.f)) return false;  // Apparently the accelerator does not do offsets very well

    if((double)dstContentHeight / (double)appliedSrcHeight < 1. / 8 || (double)dstContentWidth / (double)appliedSrcWidth < 1. / 8)
        return false;  // The accelerator can't handle a ratio lower than 1/8

    switch(type) {
        case ImgFrame::Type::NV12: {
            if(this->srcSpecs.p1Stride % 32 != 0 || this->srcSpecs.p2Stride % 16 != 0) return false;
            auto inputFrame = std::make_shared<ImgFrame>();
            auto outputFrame = std::make_shared<ImgFrame>();
            {
                size_t srcOffsetP1 = this->sourceMinY * this->srcSpecs.p1Stride + this->sourceMinX;
                size_t srcOffsetP2 = (this->sourceMinY / 2) * this->srcSpecs.p2Stride + this->sourceMinX;
                inputFrame->data = src->offset(srcOffsetP1);
                inputFrame->fb.p2Offset = this->srcSpecs.p2Offset - srcOffsetP1 + srcOffsetP2;
                inputFrame->setSize(appliedSrcWidth, appliedSrcHeight);
                inputFrame->setType(this->type);
                inputFrame->setStride(this->srcSpecs.p1Stride);
            }
            {
                size_t dstOffsetP1 = (size_t)offsetY * this->dstSpecs.p1Stride + (size_t)offsetX;
                size_t dstOffsetP2 = (size_t)(offsetY / 2.f) * this->dstSpecs.p2Stride + (size_t)offsetX;
                outputFrame->data = dst->offset(dstOffsetP1);
                outputFrame->fb.p2Offset = this->dstSpecs.p2Offset - dstOffsetP1 + dstOffsetP2;
                outputFrame->setSize(dstContentWidth, dstContentHeight);
                outputFrame->setType(this->type);
                outputFrame->setStride(this->dstSpecs.p1Stride);
            }
            if(this->sourceMinX > 0u || this->sourceMinY > 0u) {
                inputFrame->data = dsImgAux;
                inputFrame->fb.p2Offset = dsImgAuxSpecs.p2Offset;
                inputFrame->setStride(dsImgAuxSpecs.p1Stride);
                crop(src->offset(this->srcSpecs.p1Offset)->getOffsetData().data(),
                     dsImgAux->offset(dsImgAuxSpecs.p1Offset)->getOffsetData().data(),
                     this->srcSpecs.p1Stride,
                     dsImgAuxSpecs.p1Stride,
                     this->sourceMinX,
                     this->sourceMinY,
                     appliedSrcWidth,
                     appliedSrcHeight,
                     1,
                     1);
                crop(src->offset(this->srcSpecs.p2Offset)->getOffsetData().data(),
                     dsImgAux->offset(dsImgAuxSpecs.p2Offset)->getOffsetData().data(),
                     this->srcSpecs.p2Stride,
                     dsImgAuxSpecs.p2Stride,
                     this->sourceMinX / 2,
                     this->sourceMinY / 2,
                     appliedSrcWidth / 2,
                     appliedSrcHeight / 2,
                     1,
                     2);
            }
            dsImg.Run(inputFrame, outputFrame, true);
        } break;
        case ImgFrame::Type::YUV420p: {
            if(this->srcSpecs.p1Stride % 32 != 0 || this->srcSpecs.p2Stride % 16 != 0 || this->srcSpecs.p3Stride % 16 != 0) return false;
            auto inputFrame = std::make_shared<ImgFrame>();
            auto outputFrame = std::make_shared<ImgFrame>();
            {
                size_t srcOffsetP1 = this->sourceMinY * this->srcSpecs.p1Stride + this->sourceMinX;
                size_t srcOffsetP2 = (this->sourceMinY / 2) * this->srcSpecs.p2Stride + this->sourceMinX / 2;
                size_t srcOffsetP3 = (this->sourceMinY / 2) * this->srcSpecs.p3Stride + this->sourceMinX / 2;
                inputFrame->data = src->offset(srcOffsetP1);
                inputFrame->fb.p2Offset = this->srcSpecs.p2Offset - srcOffsetP1 + srcOffsetP2;
                inputFrame->fb.p3Offset = this->srcSpecs.p3Offset - srcOffsetP1 + srcOffsetP3;
                inputFrame->setSize(appliedSrcWidth, appliedSrcHeight);
                inputFrame->setType(this->type);
                inputFrame->setStride(this->srcSpecs.p1Stride);
            }
            {
                size_t dstOffsetP1 = (size_t)offsetY * this->dstSpecs.p1Stride + (size_t)offsetX;
                size_t dstOffsetP2 = (size_t)(offsetY / 2.f) * this->dstSpecs.p2Stride + (size_t)offsetX / 2;
                size_t dstOffsetP3 = (size_t)(offsetY / 2.f) * this->dstSpecs.p3Stride + (size_t)offsetX / 2;
                outputFrame->data = dst->offset(dstOffsetP1);
                outputFrame->fb.p2Offset = this->dstSpecs.p2Offset - dstOffsetP1 + dstOffsetP2;
                outputFrame->fb.p3Offset = this->dstSpecs.p3Offset - dstOffsetP1 + dstOffsetP3;
                outputFrame->setSize(dstContentWidth, dstContentHeight);
                outputFrame->setType(this->type);
                outputFrame->setStride(this->dstSpecs.p1Stride);
            }
            if(this->sourceMinX > 0u || this->sourceMinY > 0u) {
                inputFrame->data = dsImgAux;
                inputFrame->fb.p2Offset = dsImgAuxSpecs.p2Offset;
                inputFrame->setStride(dsImgAuxSpecs.p1Stride);
                crop(src->offset(this->srcSpecs.p1Offset)->getOffsetData().data(),
                     dsImgAux->offset(dsImgAuxSpecs.p1Offset)->getOffsetData().data(),
                     this->srcSpecs.p1Stride,
                     dsImgAuxSpecs.p1Stride,
                     this->sourceMinX,
                     this->sourceMinY,
                     appliedSrcWidth,
                     appliedSrcHeight,
                     1,
                     1);
                crop(src->offset(this->srcSpecs.p2Offset)->getOffsetData().data(),
                     dsImgAux->offset(dsImgAuxSpecs.p2Offset)->getOffsetData().data(),
                     this->srcSpecs.p2Stride,
                     dsImgAuxSpecs.p2Stride,
                     this->sourceMinX / 2,
                     this->sourceMinY / 2,
                     appliedSrcWidth / 2,
                     appliedSrcHeight / 2,
                     1,
                     1);
                crop(src->offset(this->srcSpecs.p3Offset)->getOffsetData().data(),
                     dsImgAux->offset(dsImgAuxSpecs.p3Offset)->getOffsetData().data(),
                     this->srcSpecs.p3Stride,
                     dsImgAuxSpecs.p3Stride,
                     this->sourceMinX / 2,
                     this->sourceMinY / 2,
                     appliedSrcWidth / 2,
                     appliedSrcHeight / 2,
                     1,
                     1);
            }
            dsImg.Run(inputFrame, outputFrame, true);
        } break;
        case ImgFrame::Type::RAW8:
        case ImgFrame::Type::GRAY8: {
            if(this->srcSpecs.p1Stride % 32 != 0) return false;
            auto inputFrame = std::make_shared<ImgFrame>();
            auto outputFrame = std::make_shared<ImgFrame>();
            {
                size_t srcOffsetP1 = this->sourceMinY * this->srcSpecs.p1Stride + this->sourceMinX;
                inputFrame->data = src->offset(srcOffsetP1);
                inputFrame->setSize(appliedSrcWidth, appliedSrcHeight);
                inputFrame->setType(this->type);
                inputFrame->setStride(this->srcSpecs.p1Stride);
            }
            {
                size_t dstOffsetP1 = (size_t)offsetY * this->dstSpecs.p1Stride + (size_t)offsetX;
                outputFrame->data = dst->offset(dstOffsetP1);
                outputFrame->setSize(dstContentWidth, dstContentHeight);
                outputFrame->setType(this->type);
                outputFrame->setStride(this->dstSpecs.p1Stride);
            }
            if(this->sourceMinX > 0u || this->sourceMinY > 0u) {
                inputFrame->data = dsImgAux;
                inputFrame->fb.p2Offset = dsImgAuxSpecs.p2Offset;
                inputFrame->setStride(dsImgAuxSpecs.p1Stride);
                crop(src->offset(this->srcSpecs.p1Offset)->getOffsetData().data(),
                     dsImgAux->offset(dsImgAuxSpecs.p1Offset)->getOffsetData().data(),
                     this->srcSpecs.p1Stride,
                     dsImgAuxSpecs.p1Stride,
                     this->sourceMinX,
                     this->sourceMinY,
                     appliedSrcWidth,
                     appliedSrcHeight,
                     1,
                     1);
            }
            dsImg.Run(inputFrame, outputFrame, true);
        } break;
        default:
            break;
    }
    return true;
}

bool WarpQ::canUseAccelerator() {
    bool supportedType = this->type == ImgFrame::Type::YUV420p || this->type == ImgFrame::Type::NV12 || this->type == ImgFrame::Type::RAW8
                         || this->type == ImgFrame::Type::GRAY8;  // The accelerator type cannot change after initialization
    return hwScalerEnabled && supportedType && (!dsImgInitialized && !firstFrameOver || dsImgInitialized && dsImgType == this->type);
}

void WarpQ::apply(const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst) {
    auto undistortDst = this->isIdentityWarp() || this->undistortOneShot ? dst : auxFrame;
    auto undistortSpecs =
        this->isIdentityWarp() || this->undistortOneShot ? this->dstSpecs : getDstFrameSpecs(this->srcSpecs.width, this->srcSpecs.height, this->type);
    auto warpSrc = this->enableUndistort ? auxFrame : src;
    auto warpSrcSpecs = this->enableUndistort ? undistortSpecs : this->srcSpecs;
    gpuJobs.clear();
    gpuHeld.clear();
    gpuSrcCopies.clear();
    gpuDstTargets.clear();
    const bool useGpuWarp = shouldUseGpuWarp();
    GpuPlane frameGpuPlane;
    bool frameGpuImported = false;
    auto transformPlane = [&](const std::shared_ptr<OffsetMemory>& srcPlane,
                              std::shared_ptr<OffsetMemory> dstPlane,
                              const size_t planeSrcWidth,
                              const size_t planeSrcHeight,
                              const size_t planeSrcStride,
                              const size_t planeDstWidth,
                              const size_t planeDstHeight,
                              const size_t planeDstStride,
                              const uint16_t planeNumChannels,
                              const uint16_t planeBpp,
                              const std::array<std::array<float, 3>, 3>& planeMatrix,
                              const std::array<uint32_t, 3>& planeBackground) {
        if(useGpuWarp && (planeBpp == 1 || (planeBpp == 2 && planeNumChannels == 1))) {
            if(!frameGpuImported) {
                frameGpuImported = true;
                if(auto b = gpu::importOf(gpuImports, warpSrc)) frameGpuPlane.src = gpuHeld.emplace_back(std::move(b)).get();
                if(auto b = gpu::importOf(gpuImports, dst)) frameGpuPlane.dst = gpuHeld.emplace_back(std::move(b)).get();
            }
            transform(srcPlane,
                      dstPlane,
                      planeSrcWidth,
                      planeSrcHeight,
                      planeSrcStride,
                      planeDstWidth,
                      planeDstHeight,
                      planeDstStride,
                      planeNumChannels,
                      planeBpp,
                      planeMatrix,
                      planeBackground,
                      &frameGpuPlane);
        } else {
            auto srcOffset = srcPlane->getOffset();  // ConvertedOffsetMemory drops the offset: set it again on the accelerator buffer
            auto accelSrcPlane = AcceleratorMemory::convert(ConvertedOffsetMemory::cast<Memory>(srcPlane));
            if(accelSrcPlane == nullptr) {
                throw std::runtime_error("Warp: Invalid source buffer");
            }
            if(accelSrcPlane->getOffset() == 0) accelSrcPlane->setOffset(srcOffset);
            auto dstOffset = dstPlane->getOffset();
            auto accelDstPlane = AcceleratorMemory::convertZeroCopy(ConvertedOffsetMemory::cast<Memory>(dstPlane));
            if(accelDstPlane == nullptr) {
                throw std::runtime_error("Warp: Invalid destination buffer");
            }
            if(accelDstPlane->getOffset() == 0) accelDstPlane->setOffset(dstOffset);
            transform(accelSrcPlane,
                      accelDstPlane,
                      planeSrcWidth,
                      planeSrcHeight,
                      planeSrcStride,
                      planeDstWidth,
                      planeDstHeight,
                      planeDstStride,
                      planeNumChannels,
                      planeBpp,
                      planeMatrix,
                      planeBackground);
        }
    };
    try {
        switch(this->type) {
            case ImgFrame::Type::RGB888i:
            case ImgFrame::Type::BGR888i:
                if(this->enableUndistort) {
                    this->undistortImpl->undistort(
                        {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p1Stride, 1, 3, src->offset(this->srcSpecs.p1Offset)},
                        {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p1Stride, 1, 3, undistortDst->offset(undistortSpecs.p1Offset)},
                        0);
                    this->undistortImpl->finish();
                }
                if(!this->undistortOneShot && !this->isIdentityWarp()) {
                    transformPlane(warpSrc->offset(warpSrcSpecs.p1Offset),
                                   dst->offset(this->dstSpecs.p1Offset),
                                   warpSrcSpecs.width,
                                   warpSrcSpecs.height,
                                   warpSrcSpecs.p1Stride,
                                   this->dstSpecs.width,
                                   this->dstSpecs.height,
                                   this->dstSpecs.p1Stride,
                                   3,
                                   1,
                                   this->matrix,
                                   {this->backgroundColor[0], this->backgroundColor[1], this->backgroundColor[2]});
                }
                break;
            case ImgFrame::Type::BGR888p:
            case ImgFrame::Type::RGB888p:
                if(this->enableUndistort) {
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p1Stride, 1, 1, src->offset(this->srcSpecs.p1Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p1Stride, 1, 1, undistortDst->offset(undistortSpecs.p1Offset)},
                            0);
                    }
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p2Stride, 1, 1, src->offset(this->srcSpecs.p2Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p2Stride, 1, 1, undistortDst->offset(undistortSpecs.p2Offset)},
                            1);
                    }
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p3Stride, 1, 1, src->offset(this->srcSpecs.p3Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p3Stride, 1, 1, undistortDst->offset(undistortSpecs.p3Offset)},
                            2);
                    }
                    this->undistortImpl->finish();
                }
                if(!this->undistortOneShot && !this->isIdentityWarp()) {
                    transformPlane(warpSrc->offset(warpSrcSpecs.p1Offset),
                                   dst->offset(this->dstSpecs.p1Offset),
                                   warpSrcSpecs.width,
                                   warpSrcSpecs.height,
                                   warpSrcSpecs.p1Stride,
                                   this->dstSpecs.width,
                                   this->dstSpecs.height,
                                   this->dstSpecs.p1Stride,
                                   1,
                                   1,
                                   this->matrix,
                                   {this->backgroundColor[0]});
                    transformPlane(warpSrc->offset(warpSrcSpecs.p2Offset),
                                   dst->offset(this->dstSpecs.p2Offset),
                                   warpSrcSpecs.width,
                                   warpSrcSpecs.height,
                                   warpSrcSpecs.p2Stride,
                                   this->dstSpecs.width,
                                   this->dstSpecs.height,
                                   this->dstSpecs.p2Stride,
                                   1,
                                   1,
                                   this->matrix,
                                   {this->backgroundColor[1]});
                    transformPlane(warpSrc->offset(warpSrcSpecs.p3Offset),
                                   dst->offset(this->dstSpecs.p3Offset),
                                   warpSrcSpecs.width,
                                   warpSrcSpecs.height,
                                   warpSrcSpecs.p3Stride,
                                   this->dstSpecs.width,
                                   this->dstSpecs.height,
                                   this->dstSpecs.p3Stride,
                                   1,
                                   1,
                                   this->matrix,
                                   {this->backgroundColor[2]});
                }
                break;
            case ImgFrame::Type::YUV420p: {
                if(this->enableUndistort) {
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p1Stride, 1, 1, src->offset(this->srcSpecs.p1Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p1Stride, 1, 1, undistortDst->offset(undistortSpecs.p1Offset)},
                            0);
                    }
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width / 2, this->srcSpecs.height / 2, this->srcSpecs.p2Stride, 1, 1, src->offset(this->srcSpecs.p2Offset)},
                            {undistortSpecs.width / 2, undistortSpecs.height / 2, undistortSpecs.p2Stride, 1, 1, undistortDst->offset(undistortSpecs.p2Offset)},
                            1);
                    }
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width / 2, this->srcSpecs.height / 2, this->srcSpecs.p3Stride, 1, 1, src->offset(this->srcSpecs.p3Offset)},
                            {undistortSpecs.width / 2, undistortSpecs.height / 2, undistortSpecs.p3Stride, 1, 1, undistortDst->offset(undistortSpecs.p3Offset)},
                            2);
                    }
                    this->undistortImpl->finish();
                }
                if(!this->undistortOneShot && !this->isIdentityWarp()) {
                    bool doPlanewise = true;
                    if(optOp == OptOp::SCALE_DOWN && canUseAccelerator() && !this->enableUndistort) {
                        if(!dsImgInitialized) {
                            dsImgInitialized = true;
                            dsImgType = this->type;
                            DsImgInit dsInit = {.colorFormat = this->type};
                            int DsImgErr = dsImg.Init(dsInit);
                            if(DsImgErr) {
                                throw std::runtime_error("Failed initializing downscaler image node: " + std::to_string((int)DsImgErr));
                            }

                            DsImgConfig DsImgCfg = {.eDsInterpolation = ScaledownInterpolation::BILINEAR};
                            dsImg.Config(DsImgCfg);
                        }
                        doPlanewise = !hwDownscale(src, dst, this->type);
                    }
                    if(doPlanewise) {
                        transformPlane(warpSrc->offset(warpSrcSpecs.p1Offset),
                                       dst->offset(this->dstSpecs.p1Offset),
                                       warpSrcSpecs.width,
                                       warpSrcSpecs.height,
                                       warpSrcSpecs.p1Stride,
                                       this->dstSpecs.width,
                                       this->dstSpecs.height,
                                       this->dstSpecs.p1Stride,
                                       1,
                                       1,
                                       this->matrix,
                                       {this->backgroundColor[0]});
                        transformPlane(warpSrc->offset(warpSrcSpecs.p2Offset),
                                       dst->offset(this->dstSpecs.p2Offset),
                                       warpSrcSpecs.width / 2,
                                       warpSrcSpecs.height / 2,
                                       warpSrcSpecs.p2Stride,
                                       this->dstSpecs.width / 2,
                                       this->dstSpecs.height / 2,
                                       this->dstSpecs.p2Stride,
                                       1,
                                       1,
                                       this->matrix,
                                       {this->backgroundColor[1]});
                        transformPlane(warpSrc->offset(warpSrcSpecs.p3Offset),
                                       dst->offset(this->dstSpecs.p3Offset),
                                       warpSrcSpecs.width / 2,
                                       warpSrcSpecs.height / 2,
                                       warpSrcSpecs.p3Stride,
                                       this->dstSpecs.width / 2,
                                       this->dstSpecs.height / 2,
                                       this->dstSpecs.p3Stride,
                                       1,
                                       1,
                                       this->matrix,
                                       {this->backgroundColor[2]});
                    }
                }
                break;
            }
            case ImgFrame::Type::NV12: {
                if(this->enableUndistort) {
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p1Stride, 1, 1, src->offset(this->srcSpecs.p1Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p1Stride, 1, 1, undistortDst->offset(undistortSpecs.p1Offset)},
                            0);
                    }
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width / 2, this->srcSpecs.height / 2, this->srcSpecs.p2Stride, 1, 2, src->offset(this->srcSpecs.p2Offset)},
                            {undistortSpecs.width / 2, undistortSpecs.height / 2, undistortSpecs.p2Stride, 1, 2, undistortDst->offset(undistortSpecs.p2Offset)},
                            1);
                    }
                    this->undistortImpl->finish();
                }
                if(!this->undistortOneShot && !this->isIdentityWarp()) {
                    bool doPlanewise = true;
                    if(optOp == OptOp::SCALE_DOWN && canUseAccelerator() && !this->enableUndistort) {
                        if(!dsImgInitialized) {
                            dsImgInitialized = true;
                            dsImgType = this->type;
                            DsImgInit dsInit = {.colorFormat = this->type};
                            int DsImgErr = dsImg.Init(dsInit);
                            if(DsImgErr) {
                                throw std::runtime_error("Failed initializing downscaler image node: " + std::to_string((int)DsImgErr));
                            }

                            DsImgConfig DsImgCfg = {.eDsInterpolation = ScaledownInterpolation::BILINEAR};
                            dsImg.Config(DsImgCfg);
                        }
                        doPlanewise = !hwDownscale(src, dst, this->type);
                    }
                    if(doPlanewise) {
                        transformPlane(warpSrc->offset(warpSrcSpecs.p1Offset),
                                       dst->offset(this->dstSpecs.p1Offset),
                                       warpSrcSpecs.width,
                                       warpSrcSpecs.height,
                                       warpSrcSpecs.p1Stride,
                                       this->dstSpecs.width,
                                       this->dstSpecs.height,
                                       this->dstSpecs.p1Stride,
                                       1,
                                       1,
                                       this->matrix,
                                       {this->backgroundColor[0]});
                        transformPlane(warpSrc->offset(warpSrcSpecs.p2Offset),
                                       dst->offset(this->dstSpecs.p2Offset),
                                       warpSrcSpecs.width / 2,
                                       warpSrcSpecs.height / 2,
                                       warpSrcSpecs.p2Stride,
                                       this->dstSpecs.width / 2,
                                       this->dstSpecs.height / 2,
                                       this->dstSpecs.p2Stride,
                                       2,
                                       1,
                                       this->matrix,
                                       {this->backgroundColor[1], this->backgroundColor[2]});
                    }
                }
                break;
            }
            case ImgFrame::Type::RAW8:
            case ImgFrame::Type::GRAY8: {
                if(this->enableUndistort) {
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p1Stride, 1, 1, src->offset(this->srcSpecs.p1Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p1Stride, 1, 1, undistortDst->offset(undistortSpecs.p1Offset)},
                            0);
                    }
                    this->undistortImpl->finish();
                }
                if(!this->undistortOneShot && !this->isIdentityWarp()) {
                    bool doPlanewise = true;
                    if(optOp == OptOp::SCALE_DOWN && canUseAccelerator() && !this->enableUndistort) {
                        if(!dsImgInitialized) {
                            dsImgInitialized = true;
                            dsImgType = this->type;
                            DsImgInit dsInit = {.colorFormat = this->type};
                            int DsImgErr = dsImg.Init(dsInit);
                            if(DsImgErr) {
                                throw std::runtime_error("Failed initializing downscaler image node: " + std::to_string((int)DsImgErr));
                            }

                            DsImgConfig DsImgCfg = {.eDsInterpolation = ScaledownInterpolation::BILINEAR};
                            dsImg.Config(DsImgCfg);
                        }
                        doPlanewise = !hwDownscale(src, dst, this->type);
                    }
                    if(doPlanewise) {
                        transformPlane(warpSrc->offset(warpSrcSpecs.p1Offset),
                                       dst->offset(this->dstSpecs.p1Offset),
                                       warpSrcSpecs.width,
                                       warpSrcSpecs.height,
                                       warpSrcSpecs.p1Stride,
                                       this->dstSpecs.width,
                                       this->dstSpecs.height,
                                       this->dstSpecs.p1Stride,
                                       1,
                                       1,
                                       this->matrix,
                                       {this->backgroundColor[0]});
                    }
                }
                break;
            }
            case ImgFrame::Type::RAW16:
                if(this->enableUndistort) {
                    {
                        this->undistortImpl->undistort(
                            {this->srcSpecs.width, this->srcSpecs.height, this->srcSpecs.p1Stride, 2, 1, src->offset(this->srcSpecs.p1Offset)},
                            {undistortSpecs.width, undistortSpecs.height, undistortSpecs.p1Stride, 2, 1, undistortDst->offset(undistortSpecs.p1Offset)},
                            0);
                    }
                    this->undistortImpl->finish();
                }
                if(!this->undistortOneShot && !this->isIdentityWarp()) {
                    transformPlane(warpSrc->offset(warpSrcSpecs.p1Offset),
                                   dst->offset(this->dstSpecs.p1Offset),
                                   warpSrcSpecs.width,
                                   warpSrcSpecs.height,
                                   warpSrcSpecs.p1Stride,
                                   this->dstSpecs.width,
                                   this->dstSpecs.height,
                                   this->dstSpecs.p1Stride,
                                   1,
                                   2,
                                   this->matrix,
                                   {this->backgroundColor[0]});
                }
                break;
            case ImgFrame::Type::YUV422i:
            case ImgFrame::Type::YUV444p:
            case ImgFrame::Type::YUV422p:
            case ImgFrame::Type::YUV400p:
            case ImgFrame::Type::RGBA8888:
            case ImgFrame::Type::RGB161616:
            case ImgFrame::Type::LUT2:
            case ImgFrame::Type::LUT4:
            case ImgFrame::Type::LUT16:
            case ImgFrame::Type::RAW14:
            case ImgFrame::Type::RAW12:
            case ImgFrame::Type::RAW10:
            case ImgFrame::Type::PACK10:
            case ImgFrame::Type::PACK12:
            case ImgFrame::Type::YUV444i:
            case ImgFrame::Type::NV21:
            case ImgFrame::Type::BITSTREAM:
            case ImgFrame::Type::HDR:
            case ImgFrame::Type::RGBF16F16F16p:
            case ImgFrame::Type::BGRF16F16F16p:
            case ImgFrame::Type::RGBF16F16F16i:
            case ImgFrame::Type::BGRF16F16F16i:
            case ImgFrame::Type::GRAYF16:
            case ImgFrame::Type::RAW32:
            case ImgFrame::Type::NONE:
                throw std::runtime_error("Unsupported image format. Only YUV420p, RGB888p, BGR888p, RGB888i, BGR888i, RAW8, NV12, GRAY8 are supported");
                break;
        }
        if(!gpuJobs.empty() && !imgproc::gpu::planes(gpuJobs.data(), gpuJobs.size())) {
            gpuEnabled = false;
            this->logger->warn("ImageManip | Error in GPU warp, falling back to CPU");
        }
        for(const auto& target : gpuDstTargets) target.commit();
        gpuJobs.clear();
        gpuHeld.clear();
        gpuSrcCopies.clear();
        gpuDstTargets.clear();
    } catch(...) {
        if(this->enableUndistort) {  // Drain queued mesh work while src, dst and undistortDst still own the imported allocations
            try {
                this->undistortImpl->finish();
            } catch(const std::exception& ex) {
                this->logger->error("ImageManip undistort cleanup after error failed: {}", ex.what());
            } catch(...) {
                this->logger->error("ImageManip undistort cleanup after error failed");
            }
        }
        gpuJobs.clear();
        gpuHeld.clear();
        gpuSrcCopies.clear();
        gpuDstTargets.clear();
        throw;
    }
    if(hwScalerEnabled && !dsImgInitialized && !firstFrameOver) {
        hwScalerEnabled = false;
        try {
            dsImg.firstFrameOver();
        } catch(std::runtime_error& err) {
            this->logger->error(err.what());  // A timeout is fine: another node starts the session
        }
    }
    firstFrameOver = true;
}

bool WarpQ::shouldUseGpuWarp() const {
    if(!shouldUseGpuForFrame(this->dstSpecs.width, this->dstSpecs.height)) {
        return false;
    }

    return gpuEnabled
           && (optOp == OptOp::AFFINE || optOp == OptOp::PERSPECTIVE || optOp == OptOp::SCALE || optOp == OptOp::SCALE_UP || optOp == OptOp::SCALE_DOWN);
}

bool WarpQ::shouldUseGpuForFrame(std::size_t dstFrameWidth, std::size_t dstFrameHeight) const {
    if(backend == Backend::GPU) {
        return true;
    }

    if(backend != Backend::AUTO) {
        return false;
    }

    return dstFrameWidth > AUTO_GPU_MIN_FRAME_WIDTH && dstFrameHeight > AUTO_GPU_MIN_FRAME_HEIGHT;
}

void WarpQ::transform(const std::shared_ptr<OffsetMemory> srcData,
                      std::shared_ptr<OffsetMemory> dstData,
                      const size_t srcWidth,
                      const size_t srcHeight,
                      const size_t srcStride,
                      const size_t dstWidth,
                      const size_t dstHeight,
                      const size_t dstStride,
                      const uint16_t numChannels,
                      const uint16_t bpp,
                      const std::array<std::array<float, 3>, 3> matrix,
                      const std::array<uint32_t, 3>& background,
                      const GpuPlane* gpu) {
    const uint8_t* src = srcData->getOffsetData().data();
    uint8_t* dst = dstData->getOffsetData().data();
    int ssF = this->srcSpecs.width / srcWidth;
    assert(ssF == (int)(this->srcSpecs.height / srcHeight) && (ssF == 1 || ssF == 2));
    const std::size_t planeSourceMinX = this->sourceMinX / ssF;
    const std::size_t planeSourceMinY = this->sourceMinY / ssF;
    const std::size_t planeSourceMaxX = std::min(ceilDiv(this->sourceMaxX, static_cast<std::size_t>(ssF)), srcWidth);
    const std::size_t planeSourceMaxY = std::min(ceilDiv(this->sourceMaxY, static_cast<std::size_t>(ssF)), srcHeight);
    float appliedMatrix[9] = {
        matrix[0][0], matrix[0][1], matrix[0][2] / ssF, matrix[1][0], matrix[1][1], matrix[1][2] / ssF, matrix[2][0] * ssF, matrix[2][1] * ssF, matrix[2][2]};
    if(this->sourceMinX != 0 || this->sourceMinY != 0) {
        appliedMatrix[2] += appliedMatrix[0] * static_cast<float>(planeSourceMinX) + appliedMatrix[1] * static_cast<float>(planeSourceMinY);
        appliedMatrix[5] += appliedMatrix[3] * static_cast<float>(planeSourceMinX) + appliedMatrix[4] * static_cast<float>(planeSourceMinY);
        appliedMatrix[8] += appliedMatrix[6] * static_cast<float>(planeSourceMinX) + appliedMatrix[7] * static_cast<float>(planeSourceMinY);
    }
    const auto centers = atPixelCenters({{{appliedMatrix[0], appliedMatrix[1], appliedMatrix[2]},
                                          {appliedMatrix[3], appliedMatrix[4], appliedMatrix[5]},
                                          {appliedMatrix[6], appliedMatrix[7], appliedMatrix[8]}}});
    const float warpMatrix[9] = {
        centers[0][0], centers[0][1], centers[0][2], centers[1][0], centers[1][1], centers[1][2], centers[2][0], centers[2][1], centers[2][2]};
    const float contentX = appliedMatrix[2] / appliedMatrix[8], contentY = appliedMatrix[5] / appliedMatrix[8];
    float offsetX = std::round(std::clamp(contentX, 0.f, static_cast<float>(dstWidth)));  // Clamp: an out-of-frame shift would underflow size_t
    float offsetY = std::round(std::clamp(contentY, 0.f, static_cast<float>(dstHeight)));
    float scaleX = appliedMatrix[0];
    float scaleY = appliedMatrix[4];

    size_t srcOffset = planeSourceMinY * srcStride + planeSourceMinX * bpp * numChannels;
    size_t appliedSrcWidth = std::max(planeSourceMaxX - planeSourceMinX, 1ul);
    size_t appliedSrcHeight = std::max(planeSourceMaxY - planeSourceMinY, 1ul);

    size_t dstOffset = (size_t)offsetY * dstStride + (size_t)offsetX * bpp * numChannels;
    const float sourceWidth = static_cast<float>(this->sourceMaxX) / ssF - planeSourceMinX;
    const float sourceHeight = static_cast<float>(this->sourceMaxY) / ssF - planeSourceMinY;
    size_t dstContentWidth = std::min(std::max(roundf(contentX + scaleX * sourceWidth) - offsetX, 1.f), (float)dstWidth - offsetX);
    size_t dstContentHeight = std::min(std::max(roundf(contentY + scaleY * sourceHeight) - offsetY, 1.f), (float)dstHeight - offsetY);

    assert((numChannels == 1 && (bpp == 1 || bpp == 2)) || ((numChannels == 2 || numChannels == 3) && bpp == 1));
    const auto elem = bpp == 2 ? imgproc::Elem::U16 : imgproc::Elem::U8;
    imgproc::BorderValue bg{};
    for(size_t c = 0; c < numChannels; ++c) bg[c] = background[c];
    const size_t srcBytes = srcData->getOffsetSize();
    const size_t dstBytes = dstData->getOffsetSize();
    auto& copies = gpuCopies[ssF > 1];
    const auto gpuJob = [&](const imgproc::ConstImageView& from, const imgproc::ImageView& to, bool srcImported, bool dstImported) -> imgproc::gpu::PlaneJob& {
        auto& job = gpuJobs.emplace_back();
        job.src = from;
        job.srcBuffer = srcImported ? gpu->src : nullptr;
        job.dst = to;
        job.dstBuffer = dstImported ? gpu->dst : nullptr;
        job.value = bg;
        return job;
    };
    imgproc::Image alignedSrc;
    const auto rawSrcView = [&]() {
        if(srcOffset > srcBytes) throw std::runtime_error("Warp: the source plane is smaller than its crop");
        return imgproc::ConstImageView::wrap(src + srcOffset,
                                             srcBytes - srcOffset,
                                             static_cast<int>(appliedSrcWidth),
                                             static_cast<int>(appliedSrcHeight),
                                             static_cast<std::int64_t>(srcStride),
                                             elem,
                                             numChannels);
    };
    const auto srcView = [&]() { return imgproc::alignedView(rawSrcView(), gpu != nullptr ? gpuSrcCopies.emplace_back() : alignedSrc); };
    const auto dstView = [&](size_t offset, size_t width, size_t height) {
        if(offset > dstBytes) throw std::runtime_error("Warp: the destination plane is smaller than its content");
        return imgproc::ImageView::wrap(
            dst + offset, dstBytes - offset, static_cast<int>(width), static_cast<int>(height), static_cast<std::int64_t>(dstStride), elem, numChannels);
    };
    const auto warp = [&](bool perspective) {  // TODO(asahtik): Add support for different border types
        const auto rawSrc = rawSrcView();
        const auto aligned = imgproc::alignedView(rawSrc, gpu != nullptr ? gpuSrcCopies.emplace_back() : alignedSrc);
        const auto rawDst = dstView(0, dstWidth, dstHeight);
        std::optional<imgproc::AlignedTarget> localTarget;
        const imgproc::AlignedTarget& target = gpu != nullptr ? gpuDstTargets.emplace_back(rawDst) : localTarget.emplace(rawDst);
        const bool srcImported = aligned.data() == rawSrc.data();
        const bool dstImported = target.view().data() == rawDst.data();
        const imgproc::GatherPlane plane{aligned, target.view(), bg};
        const auto& m = warpMatrix;
        const bool largeOutput = dstSpecs.width > AUTO_GPU_MIN_FRAME_WIDTH && dstSpecs.height > AUTO_GPU_MIN_FRAME_HEIGHT;
        if(!perspective && (gpu != nullptr || largeOutput || (m[1] == 0.f && m[3] == 0.f && !std::isnan(m[0] * m[4])))) {
            const imgproc::Affine affine{m[0], m[1], m[2], m[3], m[4], m[5]};
            if(gpu != nullptr) {
                const imgproc::Size size{static_cast<int>(dstWidth), static_cast<int>(dstHeight)};
                if(!copies.tables.fits(affine, size)) copies.tables = imgproc::gpu::AffineTables(affine, size);
                gpuJob(plane.src, plane.dst, srcImported, dstImported).warp = &copies.tables;
                return;
            }
            imgproc::warpAffine(&plane, 1, affine);
            target.commit();
            return;
        }
        auto& cached = warpMaps[ssF > 1];
        std::array<float, 9> key{m[0], m[1], m[2], m[3], m[4], m[5], perspective ? m[6] : 0.f, perspective ? m[7] : 0.f, perspective ? m[8] : 1.f};
        if(cached.map.empty() || cached.matrix != key || cached.perspective != perspective || cached.width != dstWidth || cached.height != dstHeight) {
            const imgproc::Size size{static_cast<int>(dstWidth), static_cast<int>(dstHeight)};
            cached.map = {};
            copies.map = {};
            cached.map = perspective ? imgproc::warpPerspectiveMap(size, imgproc::Mat3({m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8]}))
                                     : imgproc::warpAffineMap(size, {m[0], m[1], m[2], m[3], m[4], m[5]});
            cached.matrix = key;
            cached.perspective = perspective;
            cached.width = dstWidth;
            cached.height = dstHeight;
        }
        if(gpu != nullptr) {
            if(copies.map.view().xy.empty()) copies.map = imgproc::gpu::MapCopy(cached.map.view());
            gpuJob(plane.src, plane.dst, srcImported, dstImported).remap = &copies.map;
            return;
        }
        imgproc::remapLinear(plane.src, plane.dst, cached.map.view(), imgproc::Border::Constant, bg);
        target.commit();
    };

    auto planeOp = optOp;
    if(gpu != nullptr && (planeOp == OptOp::CROP || planeOp == OptOp::AFFINE)) planeOp = OptOp::AFFINE;
    if(planeOp == OptOp::CROP
       && (appliedMatrix[2] / appliedMatrix[8] != offsetX || appliedMatrix[5] / appliedMatrix[8] != offsetY || offsetX != std::floor(offsetX)
           || offsetY != std::floor(offsetY) || appliedSrcWidth > dstWidth - static_cast<size_t>(offsetX)
           || appliedSrcHeight > dstHeight - static_cast<size_t>(offsetY))) {
        planeOp = OptOp::AFFINE;
    }

    switch(planeOp) {
        case OptOp::CROP: {
            if(appliedSrcWidth == dstWidth && appliedSrcHeight == dstHeight) {
                copyData(src + srcOffset, dst + dstOffset, appliedSrcWidth, appliedSrcHeight, srcStride, dstStride, bpp, numChannels);
            } else {
                simpleSetBackground(dst,
                                    dstWidth,
                                    dstHeight,
                                    dstStride,
                                    bpp,
                                    numChannels,
                                    (size_t)std::max(offsetX, 0.f),
                                    (size_t)std::max((long)dstWidth - (long)appliedSrcWidth - (long)std::max(offsetX, 0.f), 0l),
                                    (size_t)std::max(offsetY, 0.f),
                                    (size_t)std::max((long)dstHeight - (long)appliedSrcHeight - (long)std::max(offsetY, 0.f), 0l),
                                    background,
                                    *this->logger);

                copyData(src + srcOffset, dst + dstOffset, appliedSrcWidth, appliedSrcHeight, srcStride, dstStride, bpp, numChannels);
            }
        } break;
        case OptOp::SCALE_DOWN:
        case OptOp::SCALE_UP:
        case OptOp::SCALE: {
            const bool hasBorder = dstContentWidth != dstWidth || dstContentHeight != dstHeight;
            if(gpu == nullptr && hasBorder) {
                simpleSetBackground(dst,
                                    dstWidth,
                                    dstHeight,
                                    dstStride,
                                    bpp,
                                    numChannels,
                                    (size_t)std::max(offsetX, 0.f),
                                    (size_t)std::max((long)dstWidth - (long)dstContentWidth - (long)std::max(offsetX, 0.f), 0l),
                                    (size_t)std::max(offsetY, 0.f),
                                    (size_t)std::max((long)dstHeight - (long)dstContentHeight - (long)std::max(offsetY, 0.f), 0l),
                                    background,
                                    *this->logger);
            }

            const double startX = (offsetX - appliedMatrix[2]) / scaleX;
            const double startY = (offsetY - appliedMatrix[5]) / scaleY;
            const bool wholeArea =
                std::abs(startX) + std::abs(static_cast<double>(dstContentWidth) / scaleX - static_cast<double>(appliedSrcWidth)) < 1e-3
                && std::abs(startY) + std::abs(static_cast<double>(dstContentHeight) / scaleY - static_cast<double>(appliedSrcHeight)) < 1e-3;
            bool useOpenCV = false;
            if(gpu == nullptr && wholeArea && optOp == OptOp::SCALE_DOWN && bpp == 1 && numChannels <= 2
               && fastCvDownscaleu8(srcData->offset(srcOffset),
                                    dstData->offset(dstOffset),
                                    appliedSrcWidth,
                                    appliedSrcHeight,
                                    srcStride,
                                    dstContentWidth,
                                    dstContentHeight,
                                    dstStride,
                                    numChannels)) {
            } else if(gpu == nullptr && wholeArea && fastCvEnabled && bpp == 1 && numChannels == 1) {
                int res = fcvRun([&]() {
                    return fcvScaleu8(src + srcOffset,
                                      appliedSrcWidth,
                                      appliedSrcHeight,
                                      srcStride,
                                      dst + dstOffset,
                                      dstContentWidth,
                                      dstContentHeight,
                                      dstStride,
                                      FASTCV_INTERPOLATION_TYPE_AREA);
                });
                if(res != 0) useOpenCV = true;
            } else {
                useOpenCV = true;
            }
            if(useOpenCV) {
                if(appliedSrcHeight == 0 || appliedSrcWidth == 0 || srcStride == 0)
                    throw std::runtime_error(fmt::format("Source dimension is zero ({}x{}, {})", appliedSrcWidth, appliedSrcHeight, srcStride));
                if(dstContentHeight == 0 || dstContentWidth == 0 || dstStride == 0)
                    throw std::runtime_error(fmt::format("Destination dimension is zero ({}x{}, {})", dstContentWidth, dstContentHeight, dstStride));

                bool fallbackToWarp = false;
                try {
                    auto& plan = resizePlans[ssF > 1];
                    const imgproc::Size from{static_cast<int>(appliedSrcWidth), static_cast<int>(appliedSrcHeight)};
                    const imgproc::Size to{static_cast<int>(dstContentWidth), static_cast<int>(dstContentHeight)};
                    if(wholeArea)
                        plan.prepare(from, to, elem, numChannels, imgproc::Interp::Linear);
                    else
                        plan.prepare(from, to, scaleX, scaleY, startX, startY, elem, numChannels);
                    const auto ox = static_cast<std::size_t>(std::max(offsetX, 0.f));
                    const auto oy = static_cast<std::size_t>(std::max(offsetY, 0.f));
                    if(gpu != nullptr && (appliedSrcWidth != dstContentWidth || appliedSrcHeight != dstContentHeight) && ox + dstContentWidth <= dstWidth
                       && oy + dstContentHeight <= dstHeight) {
                        const auto rawSrc = rawSrcView();
                        const auto aligned = bpp == 1 ? rawSrc : imgproc::alignedView(rawSrc, gpuSrcCopies.emplace_back());
                        const auto rawDst = dstView(0, dstWidth, dstHeight);
                        const auto dstImg = bpp == 1 ? rawDst : gpuDstTargets.emplace_back(rawDst).view();
                        if(!copies.resize.fits(plan)) copies.resize = imgproc::gpu::ResizeTables(plan);
                        auto& job = gpuJob(aligned, dstImg, aligned.data() == rawSrc.data(), dstImg.data() == rawDst.data());
                        job.resize = &copies.resize;
                        job.dstOffsetX = static_cast<int>(ox);
                        job.dstOffsetY = static_cast<int>(oy);
                        if(bpp == 2 && hasBorder) {
                            job.value[0] = static_cast<double>((background[0] & 0xFFu) * 0x0101u);
                        }
                    } else {
                        if(gpu != nullptr && hasBorder) {
                            const auto right = ox < dstWidth && dstContentWidth < dstWidth - ox ? dstWidth - ox - dstContentWidth : 0;
                            const auto bottom = oy < dstHeight && dstContentHeight < dstHeight - oy ? dstHeight - oy - dstContentHeight : 0;
                            simpleSetBackground(dst, dstWidth, dstHeight, dstStride, bpp, numChannels, ox, right, oy, bottom, background, *this->logger);
                        }
                        imgproc::resize(plan, srcView(), dstView(dstOffset, dstContentWidth, dstContentHeight));
                    }
                } catch(const std::runtime_error& e) {
                    fallbackToWarp = true;
                }
                if(fallbackToWarp) {
                    try {
                        warp(false);
                    } catch(const std::runtime_error& e) {
                        throw std::runtime_error(fmt::format("cv::warpAffine failed: {}", e.what()));
                    }
                }
            }
        } break;
        case OptOp::AFFINE: {
            if(appliedSrcHeight == 0 || appliedSrcWidth == 0 || srcStride == 0)
                throw std::runtime_error(fmt::format("Source dimension is zero ({}x{}, {})", appliedSrcWidth, appliedSrcHeight, srcStride));
            try {
                warp(false);
            } catch(const std::runtime_error& e) {
                throw std::runtime_error(fmt::format("cv::warpAffine failed: {}", e.what()));
            }
        } break;
        case OptOp::PERSPECTIVE: {
            if(appliedSrcHeight == 0 || appliedSrcWidth == 0 || srcStride == 0)
                throw std::runtime_error(fmt::format("Source dimension is zero ({}x{}, {})", appliedSrcWidth, appliedSrcHeight, srcStride));
            try {
                warp(true);
            } catch(const std::runtime_error& e) {
                throw std::runtime_error(fmt::format("cv::warpPerspective failed: {}", e.what()));
            }
        } break;
    }
}

void ColorChangeQ::build(const FrameSpecs srcFrameSpecs, const FrameSpecs dstFrameSpecs, const ImgFrame::Type typeFrom, const ImgFrame::Type typeTo) {
    from = typeFrom;
    to = typeTo;
    srcSpecs = srcFrameSpecs;
    dstSpecs = dstFrameSpecs;
    size_t newAuxFrameSize = ALIGN_UP(srcSpecs.height, DEPTHAI_HEIGHT_ALIGNMENT) * ALIGN_UP(3 * srcSpecs.width, DEPTHAI_STRIDE_ALIGNMENT);
    if(!ccAuxFrame || ccAuxFrame->getOffsetSize() < newAuxFrameSize) ccAuxFrame = AcceleratorMemory::create(newAuxFrameSize);
}

void ColorChangeQ::apply(const std::shared_ptr<OffsetMemory>& src, std::shared_ptr<OffsetMemory> dst) {
    float bpp;
    int numPlanes;
    getFrameTypeInfo(to, numPlanes, bpp);

    bool done = false;
    auto start = std::chrono::steady_clock::now();

    auto srcOffset = src->getOffset();
    auto accelSrc = AcceleratorMemory::convert(ConvertedOffsetMemory::cast<Memory>(src));
    if(accelSrc == nullptr) {
        throw std::runtime_error("ColorChange: Invalid source pointer");
    }
    if(accelSrc->getOffset() == 0) accelSrc->setOffset(srcOffset);
    auto dstOffset = dst->getOffset();
    auto accelDst = AcceleratorMemory::convertZeroCopy(ConvertedOffsetMemory::cast<Memory>(dst));
    if(accelDst == nullptr) {
        throw std::runtime_error("ColorChange: Invalid destination pointer");
    }
    if(accelDst->getOffset() == 0) accelDst->setOffset(dstOffset);

    switch(to) {
        case dai::ImgFrame::Type::RGB888p:
            done = colorConvertToRGB888p({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case dai::ImgFrame::Type::BGR888p:
            done = colorConvertToBGR888p({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case dai::ImgFrame::Type::RGB888i:
            done = colorConvertToRGB888i({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case dai::ImgFrame::Type::BGR888i:
            done = colorConvertToBGR888i({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case dai::ImgFrame::Type::NV12:
            done = colorConvertToNV12({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case dai::ImgFrame::Type::YUV420p:
            done = colorConvertToYUV420p({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case dai::ImgFrame::Type::GRAY8:
        case dai::ImgFrame::Type::RAW8:
            done = colorConvertToGRAY8({accelSrc, accelDst, srcSpecs, dstSpecs, from, ccAuxFrame});
            break;
        case ImgFrame::Type::YUV422i:
        case ImgFrame::Type::YUV444p:
        case ImgFrame::Type::YUV422p:
        case ImgFrame::Type::YUV400p:
        case ImgFrame::Type::RGBA8888:
        case ImgFrame::Type::RGB161616:
        case ImgFrame::Type::LUT2:
        case ImgFrame::Type::LUT4:
        case ImgFrame::Type::LUT16:
        case ImgFrame::Type::RAW16:
        case ImgFrame::Type::RAW14:
        case ImgFrame::Type::RAW12:
        case ImgFrame::Type::RAW10:
        case ImgFrame::Type::PACK10:
        case ImgFrame::Type::PACK12:
        case ImgFrame::Type::YUV444i:
        case ImgFrame::Type::NV21:
        case ImgFrame::Type::BITSTREAM:
        case ImgFrame::Type::HDR:
        case ImgFrame::Type::RGBF16F16F16p:
        case ImgFrame::Type::BGRF16F16F16p:
        case ImgFrame::Type::RGBF16F16F16i:
        case ImgFrame::Type::BGRF16F16F16i:
        case ImgFrame::Type::GRAYF16:
        case ImgFrame::Type::RAW32:
        case ImgFrame::Type::NONE:
            break;
    }
    auto diff = std::chrono::steady_clock::now() - start;
    if(logger) logger->trace("ImageManip | colorConvert took {}ns", std::chrono::duration_cast<std::chrono::nanoseconds>(diff).count());

    if(!done) {
        if(logger) logger->error("Convert color from {} to {} not supported or failed.", (int)from, (int)to);
        std::copy(src->getOffsetData().data(),
                  src->getOffsetData().data() + (src->getOffsetSize() <= dst->getOffsetSize() ? src->getOffsetSize() : dst->getOffsetSize()),
                  dst->getOffsetData().data());
    }
}

}  // namespace dai::gate
