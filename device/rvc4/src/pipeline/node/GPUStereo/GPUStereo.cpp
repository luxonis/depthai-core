#include "GPUStereo.hpp"

#include <CL/cl.h>
#if defined(__aarch64__)
    #include <arm_neon.h>
#endif
#include <spdlog/async_logger.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "camera/HalBufferMemory.hpp"
#include "classical/ClassicalStereo.hpp"
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/GPUStereoConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/NodeTiming.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/DmaHeapMemory.hpp"
#include "utilities/GpuAvailability.hpp"

namespace {

// Lightweight scope guard — ensures cleanup on both normal exit and exception unwind.
class ScopeGuard {
   public:
    explicit ScopeGuard(std::function<void()> fn) : cleanup_(std::move(fn)) {}
    ~ScopeGuard() {
        if(cleanup_) cleanup_();
    }
    ScopeGuard(const ScopeGuard&) = delete;
    ScopeGuard& operator=(const ScopeGuard&) = delete;

   private:
    std::function<void()> cleanup_;
};

void checkOpenClStatus(cl_int status, const char* step) {
    if(status != CL_SUCCESS) {
        throw std::runtime_error(std::string(step) + " failed, OpenCL status: " + std::to_string(status));
    }
}

bool isGray8(const dai::ImgFrame& frame) {
    return frame.getType() == dai::ImgFrame::Type::RAW8 || frame.getType() == dai::ImgFrame::Type::GRAY8;
}

constexpr double kGeometryEpsilon = 1e-6;

struct StereoGeometry {
    double baseline_m = 0.0;
    double focal_length_px = 0.0;
};

StereoGeometry computeStereoGeometry(const dai::ImgFrame& leftFrame,
                                     const dai::ImgFrame& rightFrame,
                                     const dai::CalibrationHandler& calib,
                                     int width,
                                     int height,
                                     const std::shared_ptr<spdlog::async_logger>& logger) {
    const auto M1 = leftFrame.transformation.getIntrinsicMatrix();
    StereoGeometry geom;
    geom.focal_length_px = static_cast<double>(M1[0][0]);

    try {
        const auto translationM = leftFrame.transformation.getTranslationVectorTo(rightFrame.transformation, false, dai::LengthUnit::METER);
        geom.baseline_m = std::abs(translationM[0]);
    } catch(const std::exception&) {
        geom.baseline_m = 0.0;
    }

    const bool needsBaseline = geom.baseline_m <= kGeometryEpsilon;
    const bool needsFocal = geom.focal_length_px <= kGeometryEpsilon;
    if(!needsBaseline && !needsFocal) {
        return geom;
    }

    try {
        const auto leftSocket = static_cast<dai::CameraBoardSocket>(leftFrame.getInstanceNum());
        const auto rightSocket = static_cast<dai::CameraBoardSocket>(rightFrame.getInstanceNum());

        if(needsBaseline) {
            const auto T = calib.getCameraTranslationVector(leftSocket, rightSocket, false, dai::LengthUnit::METER);
            geom.baseline_m = std::abs(T[0]);
        }

        if(needsFocal) {
            const auto K = calib.getCameraIntrinsics(leftSocket, width, height);
            geom.focal_length_px = static_cast<double>(K[0][0]);
        }

        if(logger) {
            logger->warn(
                "GPUStereo depth: frame extrinsics missing or zero baseline; using pipeline calibration "
                "(baseline={:.4f} m, focal={:.2f} px)",
                geom.baseline_m,
                geom.focal_length_px);
        }
    } catch(const std::exception& ex) {
        if(logger) {
            logger->warn("GPUStereo depth: calibration fallback failed: {}", ex.what());
        }
    }

    return geom;
}

// First OpenCL GPU device and a context on it (the classical engine creates its own command queues).
void createGpuContext(cl_context& context, cl_device_id& deviceId) {
    cl_uint numPlatforms = 0;
    checkOpenClStatus(clGetPlatformIDs(0, nullptr, &numPlatforms), "clGetPlatformIDs(count)");
    if(numPlatforms == 0) throw std::runtime_error("No OpenCL platform found");
    std::vector<cl_platform_id> platforms(numPlatforms);
    checkOpenClStatus(clGetPlatformIDs(numPlatforms, platforms.data(), nullptr), "clGetPlatformIDs(list)");
    deviceId = nullptr;
    for(auto platform : platforms) {
        cl_uint numDevices = 0;
        if(clGetDeviceIDs(platform, CL_DEVICE_TYPE_GPU, 1, &deviceId, &numDevices) == CL_SUCCESS && numDevices > 0 && deviceId != nullptr) break;
    }
    if(deviceId == nullptr) throw std::runtime_error("No OpenCL GPU device found");
    cl_int status = CL_SUCCESS;
    context = clCreateContext(nullptr, 1, &deviceId, nullptr, nullptr, &status);
    checkOpenClStatus(status, "clCreateContext");
}

// Program-binary cache for the classical engine: env DEPTHAI_GPUSTEREO_CACHE_DIR, default
// /data/.cache/depthai/gpustereo (persistent on RVC4). "" (= compile every start) if it cannot be created.
std::string classicalCacheDir(const std::shared_ptr<spdlog::async_logger>& logger) {
    const char* env = std::getenv("DEPTHAI_GPUSTEREO_CACHE_DIR");
    std::string dir = env ? env : "/data/.cache/depthai/gpustereo";
    if(dir.empty()) return dir;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if(ec) {
        if(logger) logger->warn("GPUStereo: kernel cache dir '{}' unavailable ({}), compiling kernels at every start", dir, ec.message());
        return "";
    }
    return dir;
}

std::mutex gWarmupMutex;
std::thread gWarmupThread;
bool gWarmupStarted = false;
bool gWarmupStopped = false;
std::atomic<bool> gWarmupStopRequested{false};

std::mutex gLastSizeMutex;
int gLastWidth = 0;
int gLastHeight = 0;

std::pair<int, int> loadLastResolution(const std::string& cacheDir) {
    {
        std::lock_guard<std::mutex> lock(gLastSizeMutex);
        if(gLastWidth > 0 && gLastHeight > 0) return {gLastWidth, gLastHeight};
    }
    if(cacheDir.empty()) return {0, 0};
    std::ifstream f(std::filesystem::path(cacheDir) / "last_size.txt");
    int w = 0;
    int h = 0;
    if((f >> w >> h) && w > 0 && h > 0 && w <= 16384 && h <= 16384) {
        std::lock_guard<std::mutex> lock(gLastSizeMutex);
        if(gLastWidth <= 0 || gLastHeight <= 0) {
            gLastWidth = w;
            gLastHeight = h;
        }
        return {gLastWidth, gLastHeight};
    }
    return {0, 0};
}

void saveLastResolution(const std::string& cacheDir, int width, int height) {
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(gLastSizeMutex);
        if(gLastWidth != width || gLastHeight != height) {
            gLastWidth = width;
            gLastHeight = height;
            changed = true;
        }
    }
    if(!changed || cacheDir.empty()) return;
    const std::filesystem::path dst = std::filesystem::path(cacheDir) / "last_size.txt";
    const std::string tmp = dst.string() + ".tmp" + std::to_string(static_cast<unsigned long long>(std::hash<std::thread::id>()(std::this_thread::get_id())));
    std::ofstream o(tmp);
    o << width << ' ' << height << '\n';
    o.close();
    if(o)
        std::rename(tmp.c_str(), dst.c_str());
    else
        std::remove(tmp.c_str());
}

// Encode one classical-engine result into the node's outputs in a single pass (any output pointer may be null):
//   conf8 = round(255 * sqrt(clamp(c, 0, 255) / 255))
//   disp16 = min(65535, round(d * 16)) where d > 0 and conf8 >= threshold, else 0
//   depth = trunc(clamp(depthNum / disp16, 0, 65535)) where disp16 > 0, else 0
// Rounding is round-half-even (as lrint / nearbyint); the NEON path is bit-exact with the scalar one.
void encodeClassicalOutputs(const float* d, const float* c, size_t n, int threshold, float depthNum, uint16_t* dispOut, uint16_t* depthOut, uint8_t* confOut) {
    const uint32_t thr = static_cast<uint32_t>(std::max(threshold, 0));
    size_t i = 0;
#if defined(__aarch64__)
    const float32x4_t zero = vdupq_n_f32(0.f), c255 = vdupq_n_f32(255.f), inv255 = vdupq_n_f32(1.f / 255.f), sixteen = vdupq_n_f32(16.f);
    const float32x4_t num = vdupq_n_f32(depthNum), maxDepth = vdupq_n_f32(65535.f);
    const uint32x4_t maxDisp = vdupq_n_u32(65535), thrv = vdupq_n_u32(thr);
    for(; i + 8 <= n; i += 8) {
        uint16x8_t q16, v16;
        uint32x4_t vv[2];
        uint32x4_t qq[2];
        for(int h = 0; h < 2; ++h) {
            const float32x4_t cf = vminq_f32(vmaxnmq_f32(vld1q_f32(c + i + 4 * h), zero), c255);
            const uint32x4_t q = vcvtnq_u32_f32(vmulq_f32(c255, vsqrtq_f32(vmulq_f32(cf, inv255))));
            const float32x4_t df = vld1q_f32(d + i + 4 * h);
            const uint32x4_t valid = vandq_u32(vcgtq_f32(df, zero), vcgeq_u32(q, thrv));
            vv[h] = vandq_u32(vminq_u32(vcvtnq_u32_f32(vmulq_f32(df, sixteen)), maxDisp), valid);
            qq[h] = q;
        }
        q16 = vcombine_u16(vmovn_u32(qq[0]), vmovn_u32(qq[1]));
        v16 = vcombine_u16(vmovn_u32(vv[0]), vmovn_u32(vv[1]));
        if(confOut) vst1_u8(confOut + i, vmovn_u16(q16));
        if(dispOut) vst1q_u16(dispOut + i, v16);
        if(depthOut) {
            uint32x4_t zz[2];
            for(int h = 0; h < 2; ++h) {
                const float32x4_t z = vminq_f32(vmaxnmq_f32(vdivq_f32(num, vcvtq_f32_u32(vv[h])), zero), maxDepth);
                zz[h] = vandq_u32(vcvtq_u32_f32(z), vtstq_u32(vv[h], vv[h]));  // 0 where disparity is 0
            }
            vst1q_u16(depthOut + i, vcombine_u16(vmovn_u32(zz[0]), vmovn_u32(zz[1])));
        }
    }
#endif
    for(; i < n; ++i) {
        const float ci = std::min(std::max(c[i], 0.f), 255.f);
        const uint32_t q = static_cast<uint32_t>(std::lrint(255.f * std::sqrt(ci * (1.f / 255.f))));
        const float di = d[i];
        uint16_t v = 0;
        if(di > 0.f && q >= thr) v = static_cast<uint16_t>(std::min(65535.f, std::nearbyint(di * 16.f)));
        if(confOut) confOut[i] = static_cast<uint8_t>(q);
        if(dispOut) dispOut[i] = v;
        if(depthOut) depthOut[i] = v == 0 ? 0 : static_cast<uint16_t>(std::min(std::max(depthNum / static_cast<float>(v), 0.f), 65535.f));
    }
}

}  // namespace

namespace dai {
namespace gate {

// Compiles the GPU_ONLY kernels of the last used input size (1280x800 at first) into the disk cache in the background,
// so the first pipeline after a firmware or driver change does not wait for them. No-op when they are cached.
void GPUStereo::startCacheWarmup() {
    if(!dai::utils::hasGPU()) return;
    std::lock_guard<std::mutex> lock(gWarmupMutex);
    if(gWarmupStarted || gWarmupStopped) return;
    gWarmupStarted = true;
    gWarmupStopRequested.store(false, std::memory_order_release);
    gWarmupThread = std::thread([] {
        try {
            if(gWarmupStopRequested.load(std::memory_order_acquire)) return;
            const std::string cacheDir = classicalCacheDir(nullptr);
            if(cacheDir.empty()) return;
            cl_context context = nullptr;
            cl_device_id deviceId = nullptr;
            createGpuContext(context, deviceId);
            ScopeGuard contextGuard([&] {
                if(context) clReleaseContext(context);
            });
            classical::Config cfg;
            const auto [lastW, lastH] = loadLastResolution(cacheDir);
            cfg.width = lastW > 0 ? lastW : 1280;
            cfg.height = lastH > 0 ? lastH : 800;
            cfg.mode = classical::Mode::GPU_ONLY;
            cfg.kernelCacheDir = cacheDir;
            const auto t0 = std::chrono::steady_clock::now();
            const bool compiled = classical::ClassicalStereo::warmupCache(context, deviceId, cfg, &gWarmupStopRequested);
            if(compiled && !gWarmupStopRequested.load(std::memory_order_acquire)) {
                const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                spdlog::info("GPUStereo: warmed GPU_ONLY OpenCL cache ({}x{}) in '{}' ({:.0f} ms)", cfg.width, cfg.height, cacheDir, ms);
            }
        } catch(const std::exception& ex) {
            if(!gWarmupStopRequested.load(std::memory_order_acquire)) {
                spdlog::debug("GPUStereo: background OpenCL cache warmup skipped: {}", ex.what());
            }
        } catch(...) {
        }
    });
}

void GPUStereo::stopCacheWarmup() {
    gWarmupStopRequested.store(true, std::memory_order_release);
    std::thread th;
    {
        std::lock_guard<std::mutex> lock(gWarmupMutex);
        gWarmupStopped = true;
        th = std::move(gWarmupThread);
    }
    if(th.joinable()) th.join();
}

// Classical stereo engine (see classical/ClassicalStereo.hpp). Outputs keep the node's contract:
// disparity RAW16 in 1/16 px, depth RAW16 in mm, confidence RAW8 (higher = better) = round(255 * sqrt(c / 255))
// of the method's confidence c; confidenceThreshold (0 = off) invalidates disparity / depth where the RAW8
// confidence is below it. Mode: initialConfig.computeMode (GPU_ONLY default | GPU_CPU), env
// DEPTHAI_GPUSTEREO_MODE = gpu_cpu | gpu_only overrides it. Rectification runs upstream via Subnode<Rectification>
// (EVA HW / GPU OpenCL / CPU). Input size: GPU_ONLY any (validated up to 3840x2160), GPU_CPU 1280x800 / 640x400.
// Disparity is in 1/16 px of the input resolution at any size (above 1080p the engine matches on a capped cell=2
// grid and guide-upsamples back to native input resolution), so depth = baseline * fx / disparity uses the input
// frame's own focal length.
void GPUStereo::run() {
    using classical::ClassicalStereo;
    const int confidenceThreshold = properties.initialConfig.confidenceThreshold;
    constexpr int kSubpixelBits = 4;                  // RAW16 disparity units: 1/16 px
    constexpr double kDepthUnitMultiplier = 1000.0;   // depth in mm

    auto resolveMode = [&]() {
        auto m = properties.initialConfig.computeMode == GPUStereoConfig::ComputeMode::GPU_ONLY ? classical::Mode::GPU_ONLY : classical::Mode::GPU_CPU;
        if(const char* modeEnv = std::getenv("DEPTHAI_GPUSTEREO_MODE")) {
            const std::string ms(modeEnv);
            if(ms == "gpu_only")
                m = classical::Mode::GPU_ONLY;
            else if(ms == "gpu_cpu")
                m = classical::Mode::GPU_CPU;
        }
        return m;
    };
    const classical::Mode configuredMode = resolveMode();
    int configuredMaxDisparity = properties.initialConfig.maxDisparity;
    if(const char* md = std::getenv("DEPTHAI_GPUSTEREO_MAX_DISPARITY")) configuredMaxDisparity = std::max(0, std::atoi(md));
    const std::string cacheDir = classicalCacheDir(logger);

    const auto [hintWidth, hintHeight] = loadLastResolution(cacheDir);

    cl_context context = nullptr;
    cl_device_id deviceId = nullptr;
    classical::PrewarmedPrograms prewarmed;
    std::exception_ptr prewarmErr;
    double prewarmMs = 0.0;
    std::thread prewarmThread([&] {
        const auto t0 = std::chrono::steady_clock::now();
        try {
            createGpuContext(context, deviceId);
            const bool hintValid =
                hintWidth > 0 && hintHeight > 0
                && (configuredMode == classical::Mode::GPU_ONLY || (hintWidth == 1280 && hintHeight == 800) || (hintWidth == 640 && hintHeight == 400));
            if(hintValid) {
                classical::Config pcfg;
                pcfg.width = hintWidth;
                pcfg.height = hintHeight;
                pcfg.mode = configuredMode;
                pcfg.maxDisparity = configuredMaxDisparity;
                pcfg.kernelCacheDir = cacheDir;
                if(ClassicalStereo::isCacheWarm(deviceId, pcfg)) {
                    prewarmed = ClassicalStereo::prewarmPrograms(context, deviceId, pcfg);
                }
            }
        } catch(...) {
            prewarmErr = std::current_exception();
        }
        prewarmMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    });
    ScopeGuard contextGuard([&] {
        if(prewarmThread.joinable()) prewarmThread.join();
        prewarmed = {};
        if(context) clReleaseContext(context);
    });

    std::shared_ptr<ImgFrame> leftFrame;
    std::shared_ptr<ImgFrame> rightFrame;
    {
        auto blockEvent = this->inputBlockEvent();
        leftFrame = leftInternal.get<ImgFrame>();
        rightFrame = rightInternal.get<ImgFrame>();
    }
    const int width = static_cast<int>(leftFrame->getWidth());
    const int height = static_cast<int>(leftFrame->getHeight());
    if(static_cast<int>(rightFrame->getWidth()) != width || static_cast<int>(rightFrame->getHeight()) != height) {
        throw std::runtime_error("GPUStereo expects left/right frames to have the same resolution");
    }
    classical::Config cfg;
    cfg.width = width;
    cfg.height = height;
    cfg.mode = configuredMode;
    const bool validatedSize = (width == 1280 && height == 800) || (width == 640 && height == 400);
    if(cfg.mode == classical::Mode::GPU_CPU && !validatedSize) {
        throw std::runtime_error("GPUStereo GPU_CPU mode supports 1280x800 and 640x400 inputs, got " + std::to_string(width) + "x" + std::to_string(height) +
                                 " (GPU_ONLY supports any input size)");
    }
    saveLastResolution(cacheDir, width, height);
    cfg.temporal = properties.initialConfig.temporalFilter;
    cfg.maxDisparity = configuredMaxDisparity;
    if(const char* fif = std::getenv("DEPTHAI_GPUSTEREO_FRAMES_IN_FLIGHT")) cfg.framesInFlight = std::max(0, std::atoi(fif));
    cfg.kernelCacheDir = cacheDir;

    const bool depthConnected = !depth.getConnections().empty();
    const bool disparityConnected = !disparity.getConnections().empty();
    const bool confidenceConnected = !confidenceMap.getConnections().empty();
    StereoGeometry stereoGeom{};
    dai::CalibrationHandler calib;
    dai::Extrinsics leftExtr;
    dai::Extrinsics rightExtr;
    if(depthConnected) {
        calib = getParentPipeline().getCalibrationData();
        stereoGeom = computeStereoGeometry(*leftFrame, *rightFrame, calib, width, height, logger);
        leftExtr = leftFrame->transformation.getExtrinsics();
        rightExtr = rightFrame->transformation.getExtrinsics();
    }

    if(prewarmThread.joinable()) prewarmThread.join();
    if(prewarmErr) std::rethrow_exception(prewarmErr);
    const bool hadPrewarmedPrograms = static_cast<bool>(prewarmed.state);
    const auto tEngineInit = std::chrono::steady_clock::now();
    auto engine = std::make_unique<ClassicalStereo>(context, deviceId, cfg, &prewarmed);
    const double initMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tEngineInit).count();
    const char* prewarmStatus = engine->prewarmUsed() ? "hit" : (hadPrewarmedPrograms ? "miss" : "ctx-only");
    logger->info(
        "{}: classical stereo, mode {}, {} frames in flight (requested {}; {} MiB device memory per pipeline, budget {} MiB), {}x{}, maxDisparity {}, "
        "threshold {}, temporal filter {}, kernel cache '{}', prewarm {:.0f} ms ({}), init {:.0f} ms",
        this->getName(),
        cfg.mode == classical::Mode::GPU_CPU ? "GPU+CPU" : "GPU-only",
        engine->framesInFlight(),
        engine->requestedFramesInFlight(),
        engine->pipelineBytes() >> 20,
        engine->memoryBudget() >> 20,
        width,
        height,
        cfg.maxDisparity,
        confidenceThreshold,
        cfg.temporal ? "on" : "off",
        cfg.kernelCacheDir,
        prewarmMs,
        prewarmStatus,
        initMs);
    logger->info("{}: {}", this->getName(), engine->geometryInfo());

    const size_t pixels = static_cast<size_t>(width) * static_cast<size_t>(height);
    // Data path: input frames backed by dma-bufs (Rectification EVA/GPU outputs, camera buffers, DMA heap) are
    // imported into OpenCL zero-copy, and the GPU encodes the outputs straight into DMA-heap output frames. Without
    // dma-buf import (other devices / drivers) or when an import fails: inputs are copied and the CPU encodes.
    struct Job {
        std::shared_ptr<ImgFrame> left, right;                   // left = metadata source; kept alive while the engine may read them
        std::shared_ptr<ImgFrame> disparity, depth, confidence;  // output frames (GPU encode targets)
    };
    std::deque<Job> inFlight;  // submission order
    std::deque<std::chrono::steady_clock::time_point> inputTimes;
    classical::Result result;
    std::vector<uint16_t> disp16(pixels);
    double encodeSeconds = 0.0;
    int encodeCount = 0;
    const bool dmabuf = engine->dmabufImport();
    // No frame may be released while the engine can still read or write it (pipeline stop, errors).
    ScopeGuard drainGuard([&] {
        try {
            classical::Result r;
            while(engine->pending() > 0 && engine->wait(r)) {
            }
        } catch(...) {
        }
    });

    auto makeFrame = [&](const ImgFrame& meta, size_t bytes, ImgFrame::Type type) {
        auto frame = std::make_shared<ImgFrame>();
        frame->setData(std::vector<std::uint8_t>(bytes));
        frame->setMetadata(meta);
        frame->setWidth(width);
        frame->setHeight(height);
        frame->setType(type);
        frame->fb.stride = frame->fb.width * frame->getBytesPerPixel();
        return frame;
    };
    auto makeDmaFrame = [&](const ImgFrame& meta, size_t bytes, ImgFrame::Type type) {
        auto frame = std::make_shared<ImgFrame>();
        frame->data = std::make_shared<DmaHeapMemory>(bytes);
        frame->setMetadata(meta);
        frame->setWidth(width);
        frame->setHeight(height);
        frame->setType(type);
        frame->fb.stride = frame->fb.width * frame->getBytesPerPixel();
        return frame;
    };
    // Depth scale of a pair (stereo geometry re-derived when the extrinsics change).
    auto depthNumFor = [&](const ImgFrame& l, const ImgFrame& r) {
        const auto curLeftExtr = l.transformation.getExtrinsics();
        const auto curRightExtr = r.transformation.getExtrinsics();
        if(!curLeftExtr.isEqualExtrinsics(leftExtr) || !curRightExtr.isEqualExtrinsics(rightExtr)) {  // geometry changed
            leftExtr = curLeftExtr;
            rightExtr = curRightExtr;
            stereoGeom = computeStereoGeometry(l, r, calib, width, height, logger);
        }
        return static_cast<float>(stereoGeom.baseline_m * kDepthUnitMultiplier * stereoGeom.focal_length_px * static_cast<double>(1 << kSubpixelBits));
    };
    // dma-buf of a frame's memory for a zero-copy import (fd < 0: none).
    auto dmaImage = [&](const ImgFrame& f) {
        classical::ExternalImage e;
        const auto& m = f.data;
        if(!dmabuf || !m || m->getOffset() != 0) return e;
        if(auto am = std::dynamic_pointer_cast<AcceleratorMemory>(m)) {
            e.fd = am->fd();
            // Rectification HW warp (EVA) aligns row stride to 128 bytes and runs CPU packRows when width % 128 != 0.
            e.cpuWritten = (width % 128 != 0);
        } else if(auto hb = std::dynamic_pointer_cast<HalBufferMemory>(m)) {
            e.fd = hb->privHnd ? hb->privHnd->fd : -1;
        } else if(auto dh = std::dynamic_pointer_cast<DmaHeapMemory>(m)) {
            e.fd = dh->fd();
            e.cpuWritten = true;
        }
        if(e.fd >= 0) {
            e.ptr = const_cast<uint8_t*>(f.getData().data());
            e.bytes = pixels;
        }
        return e;
    };
    bool pathLogged = false;

    // Send one engine result (encoded on the GPU, or encoded here on the CPU) to the connected outputs.
    auto emit = [&]() {
        Job job = std::move(inFlight.front());
        inFlight.pop_front();
        const auto& meta = job.left;
        const auto& metaRight = job.right;
        auto tGotInput = inputTimes.front();
        inputTimes.pop_front();
        if(!pathLogged) {
            pathLogged = true;
            logger->info("{}: input {}, output encode on the {}", this->getName(), result.zeroCopyInput ? "zero-copy (dma-buf import)" : "copied",
                         result.encoded ? "GPU (into DMA buffers)" : "CPU");
        }
        if(result.encoded) {
            auto tProcessed = std::chrono::steady_clock::now();
            {
                auto blockEvent = this->outputBlockEvent();
                if(job.disparity) disparity.send(job.disparity);
                if(job.depth) depth.send(job.depth);
                if(job.confidence) confidenceMap.send(job.confidence);
            }
            dai::gate::logTiming(logger, this->getName(), tGotInput, tGotInput, tProcessed, std::chrono::steady_clock::now());
            return;
        }
        static_assert(kSubpixelBits == 4, "encodeClassicalOutputs writes 1/16 px disparity");
        const auto tEncode = std::chrono::steady_clock::now();
        std::shared_ptr<ImgFrame> disparityFrame = job.disparity, depthFrame = job.depth, confidenceFrame = job.confidence;
        float depthNum = 0.f;
        if(depthConnected) {
            depthNum = depthNumFor(*meta, *metaRight);
            if(!depthFrame) depthFrame = makeFrame(*meta, pixels * sizeof(uint16_t), ImgFrame::Type::RAW16);
        }
        if(disparityConnected && !disparityFrame) disparityFrame = makeFrame(*meta, pixels * sizeof(uint16_t), ImgFrame::Type::RAW16);
        if(confidenceConnected && !confidenceFrame) confidenceFrame = makeFrame(*meta, pixels, ImgFrame::Type::RAW8);
        // Single pass straight into the output frames (disparity is needed for depth even when not sent).
        uint16_t* dispOut = disparityFrame ? reinterpret_cast<uint16_t*>(disparityFrame->getData().data()) : (depthFrame ? disp16.data() : nullptr);
        encodeClassicalOutputs(result.disparity.data(),
                               result.confidence.data(),
                               pixels,
                               confidenceThreshold,
                               depthNum,
                               dispOut,
                               depthFrame ? reinterpret_cast<uint16_t*>(depthFrame->getData().data()) : nullptr,
                               confidenceFrame ? confidenceFrame->getData().data() : nullptr);
        encodeSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - tEncode).count();
        if(++encodeCount == 300) {
            logger->debug("{}: output encode {:.2f} ms / frame (mean of 300, incl. frame allocation)", this->getName(), 1000.0 * encodeSeconds / encodeCount);
            encodeSeconds = 0.0;
            encodeCount = 0;
        }
        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            if(disparityFrame) disparity.send(disparityFrame);
            if(depthFrame) depth.send(depthFrame);
            if(confidenceFrame) confidenceMap.send(confidenceFrame);
        }
        dai::gate::logTiming(logger, this->getName(), tGotInput, tGotInput, tProcessed, std::chrono::steady_clock::now());
    };

    auto submit = [&](std::shared_ptr<ImgFrame> l, std::shared_ptr<ImgFrame> r) {
        if(!isGray8(*l) || !isGray8(*r)) {
            throw std::runtime_error("GPUStereo expects RAW8 or GRAY8 rectified inputs");
        }
        if(static_cast<int>(l->getWidth()) != width || static_cast<int>(l->getHeight()) != height || static_cast<int>(r->getWidth()) != width
           || static_cast<int>(r->getHeight()) != height) {
            throw std::runtime_error("GPUStereo frame dimensions changed mid-stream");
        }
        const size_t strideL = l->fb.stride ? static_cast<size_t>(l->fb.stride) : static_cast<size_t>(width);
        const size_t strideR = r->fb.stride ? static_cast<size_t>(r->fb.stride) : static_cast<size_t>(width);
        if(strideL < static_cast<size_t>(width) || strideR < static_cast<size_t>(width)) {
            throw std::runtime_error("GPUStereo expects RAW8/GRAY8 inputs with stride >= width");
        }
        const size_t minBytesL = height > 0 ? static_cast<size_t>(height - 1) * strideL + static_cast<size_t>(width) : 0;
        const size_t minBytesR = height > 0 ? static_cast<size_t>(height - 1) * strideR + static_cast<size_t>(width) : 0;
        if(l->getData().size() < minBytesL || r->getData().size() < minBytesR) {
            throw std::runtime_error("GPUStereo input frame smaller than required strided RAW8/GRAY8 image");
        }
        classical::FrameInput in;
        in.leftStride = strideL;
        in.rightStride = strideR;
        Job job;
        job.left = l;
        job.right = r;
        in.userTag = l->getSequenceNum();
        const bool packedInputs = (strideL == static_cast<size_t>(width)) && (strideR == static_cast<size_t>(width));
        if(packedInputs) {
            in.extLeft = dmaImage(*l);
            in.extRight = dmaImage(*r);
        }
        if(in.extLeft.fd < 0 || in.extRight.fd < 0) {  // copied at submit: keep only the metadata, the input buffers return at once
            in.extLeft = in.extRight = classical::ExternalImage{};
            in.left = l->getData().data();
            in.right = r->getData().data();
            for(auto* f : {&job.left, &job.right}) {
                auto m = std::make_shared<ImgFrame>();
                m->setMetadata(**f);
                *f = m;
            }
        }
        if(dmabuf) {  // GPU encode into DMA-heap output frames (the CPU encodes into them if the engine cannot)
            in.encode.enabled = true;
            in.encode.threshold = confidenceThreshold;
            if(depthConnected) in.encode.depthNum = depthNumFor(*l, *r);
            auto target = [&](std::shared_ptr<ImgFrame>& frame, size_t bytes, ImgFrame::Type type, classical::ExternalImage& out) {
                frame = makeDmaFrame(*l, bytes, type);
                out.fd = std::static_pointer_cast<DmaHeapMemory>(frame->data)->fd();
                out.ptr = frame->getData().data();
                out.bytes = bytes;
            };
            if(disparityConnected) target(job.disparity, pixels * sizeof(uint16_t), ImgFrame::Type::RAW16, in.outDisparity);
            if(depthConnected) target(job.depth, pixels * sizeof(uint16_t), ImgFrame::Type::RAW16, in.outDepth);
            if(confidenceConnected) target(job.confidence, pixels, ImgFrame::Type::RAW8, in.outConfidence);
        }
        while(!engine->submit(in)) {
            engine->wait(result);  // all pipelines busy: finish the oldest first
            emit();
        }
        inFlight.push_back(std::move(job));
        inputTimes.push_back(std::chrono::steady_clock::now());
    };

    submit(leftFrame, rightFrame);
    while(mainLoop()) {
        // Send every finished result immediately (do not hold them until the next input arrives).
        while(engine->pending() > 0 && engine->poll(result)) emit();
        bool timedOut = false;
        std::shared_ptr<ImgFrame> l;
        {
            auto blockEvent = this->inputBlockEvent();
            l = leftInternal.get<ImgFrame>(std::chrono::milliseconds(2), timedOut);
        }
        if(timedOut || !l) continue;
        std::shared_ptr<ImgFrame> r;
        {
            auto blockEvent = this->inputBlockEvent();
            r = rightInternal.get<ImgFrame>();
        }
        submit(l, r);
    }
    while(engine->pending() > 0 && engine->wait(result)) {
        // drain: results of frames already submitted
        inFlight.pop_front();
        inputTimes.pop_front();
    }
}

}  // namespace gate
}  // namespace dai
