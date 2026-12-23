// Classical GPU (+CPU) stereo engine for RVC4 (Adreno OpenCL 2.0 + Kryo NEON).
//
// C++ port of the stereo-autoresearch method at tag deploy-v2.12 (output bit-identical to deploy-v2.2) with the
// Phase 7 any-resolution GPU-only path (p7v2 9fa4db0):
// census (3x3 blur, sparse 32-bit rays, symmetric edge masks) -> half-res cost volume ->
// quarter-res frame disparity range (D_eff) -> 4-path SGM -> edge-aware domain-transform cost
// aggregation -> band WTA + subpixel -> confidence -> seed plane denoising -> planar
// normalized-convolution hole fill -> 2x upsampling + temporal blend.
//
// Modes (the two deployment configurations of the reference):
//   GPU_CPU  (default, "balanced"): vertical SGM paths on the GPU (wave kernels), horizontal
//            paths + WTA on one CPU core (NEON) on zero-copy buffers; 3 frames in flight.
//   GPU_ONLY: the whole SGM on the GPU (subgroup "wave" kernels, 8- or 16-lane variant chosen
//            on the device from D_eff, no host sync); 2 frames in flight.
//
// Input: rectified uint8 left/right images.
//   GPU_ONLY: any size (validated 640x400 .. 2592x1944; reference p7v2 9fa4db0): matching grid cell 2 x 2 input
//     pixels up to 1920*1080 input pixels, 4 x 4 above (costs = sums of the per-pixel full-res census costs, census
//     taps x2, 13x13 pre-census blur); the input is padded by edge replication to multiples of 16 grid cells (output
//     cropped back); D = 16 * max(2, round(8 * width / 1280 * 2 / cell)) grid disparities (the same minimum depth
//     as 1280 px with D 128 = 256 px), at least 64 (8-lane wave SGM) and at most 256.
//   GPU_CPU: 1280x800 (D = 128 on the 640x400 matching grid = 256 px at full res) or 640x400 (grid 320x200, D 64).
// Output (full input resolution): float disparity in pixels (0 = no prediction) and the
// method's float confidence (higher = better, ~0..255+; not normalized).
//
// Threading: submit()/poll()/wait()/process()/reset() must be called from one client thread
// (or externally serialized). Internally each pipeline instance (own command queue, buffers and
// temporal history) runs on its own worker thread; frames are distributed round-robin, so the
// temporal history of frame k is frame k - framesInFlight (exactly as the reference's stream()).
#pragma once

#include <CL/cl.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace classical {

enum class Mode { GPU_CPU, GPU_ONLY };

struct Config {
    int width = 1280;   // input width (GPU_ONLY: any; GPU_CPU: 1280 or 640)
    int height = 800;   // input height (GPU_ONLY: any; GPU_CPU: 800 or 400)
    Mode mode = Mode::GPU_CPU;
    // pipeline instances; 0 = mode default (GPU_CPU 3, GPU_ONLY 2). Capped to what fits the device memory budget
    // (memoryBudget(): 80 % of CL_DEVICE_GLOBAL_MEM_SIZE), at least 1; the engine throws if one pipeline does not fit.
    int framesInFlight = 0;
    std::string kernelCacheDir;  // program binary cache directory ("" = always compile from source)
    int cpuThreads = 1;          // GPU_CPU: threads of the CPU SGM row pass (reference CPU_THREADS = 1)
    bool contextPerPipeline = true;  // pipelines 1..N-1 in their own cl_context (as the reference's minicl; measurably faster on Adreno)
    // Temporal filter: blend with the previous output of the same pipeline (history = frame k - framesInFlight).
    // Agreeing pixels are smoothed and gain confidence; disagreeing pixels (motion) keep their own confidence.
    // false: every frame is independent.
    bool temporal = true;
    // Maximum disparity search range in full-resolution input pixels (0 = automatic, ~20% of input width).
    // Rounded up to a multiple of 16 grid disparities and clamped to the mode's supported range ([32, 256] grid
    // disparities in GPU_ONLY, [32, 128] in GPU_CPU).
    int maxDisparity = 0;
};

// A dma-buf (fd + its CPU mapping of `bytes` bytes) the engine imports into OpenCL without copying
// (cl_qcom_dmabuf_host_ptr), or (fd < 0) plain host memory.
struct ExternalImage {
    int fd = -1;
    void* ptr = nullptr;
    size_t bytes = 0;
    // persistent: a long-lived buffer of a fixed pool (the import is cached per pipeline until the engine is
    // destroyed); otherwise the import lives for the one frame only.
    bool persistent = false;
    // cpuWritten: the CPU may have written the buffer (its caches are cleaned before the GPU reads it).
    bool cpuWritten = false;
};

// Output encoding on the GPU (the GPUStereo node's output format), bit-exact with its CPU encode:
//   conf8 = round(255 * sqrt(clamp(c, 0, 255) / 255)); disp16 = min(65535, round(d * 16)) where d > 0 and
//   conf8 >= threshold, else 0; depth16 = trunc(clamp(depthNum / disp16, 0, 65535)) where disp16 > 0, else 0.
struct EncodeParams {
    bool enabled = false;
    int threshold = 0;
    float depthNum = 0.f;
};

// One frame for submit(const FrameInput&).
// Input: host images (left / right, copied at submit) or dma-bufs (extLeft / extRight, fd >= 0: imported
// zero-copy, the caller keeps them alive and unchanged until the result is taken; if the import fails the
// engine copies from their mappings). Encode targets (encode.enabled): dma-bufs the GPU writes into
// (fd >= 0, null ptr = output not wanted); they must stay valid until the result is taken. If a target cannot
// be imported the engine returns the float results instead (Result::encoded = false).
struct FrameInput {
    const uint8_t* left = nullptr;
    const uint8_t* right = nullptr;
    size_t leftStride = 0;   // row stride in bytes for host inputs (0 = tightly packed width)
    size_t rightStride = 0;
    ExternalImage extLeft, extRight;
    float fx = 0.f, baselineMm = 0.f;
    uint64_t userTag = 0;
    EncodeParams encode;
    ExternalImage outDisparity, outDepth, outConfidence;  // uint16 / uint16 / uint8, width * height each
};

struct Result {
    int width = 0, height = 0;
    bool encoded = false;           // true: written to the FrameInput's encode targets (disparity / confidence empty)
    bool zeroCopyInput = false;     // the input was read from the imported dma-bufs
    std::vector<float> disparity;   // width*height, px (0 = invalid)
    std::vector<float> confidence;  // width*height
    uint64_t userTag = 0;
    float fx = 0.f, baselineMm = 0.f;  // passed through (the method itself does not use them)
    double latencyMs = 0.0;            // submit() -> result ready
};

struct Stats {
    uint64_t frames = 0;
    double cpuSgmMsAvg = 0.0;  // GPU_CPU: average CPU row-pass time
    int lastDeff = 0;          // last frame's disparity range D_eff (from the coarse level)
    uint64_t zeroCopyFrames = 0, gpuEncodedFrames = 0;  // frames read from imported dma-bufs / encoded on the GPU
    size_t persistentImports = 0;                       // cached imports of persistent input buffers (all pipelines)
    uint64_t importFailures = 0;                        // failed dma-buf imports (fallback to copies / CPU encode)
};

struct PrewarmedPrograms {
    struct State;
    std::unique_ptr<State> state;
    PrewarmedPrograms();
    ~PrewarmedPrograms();
    PrewarmedPrograms(PrewarmedPrograms&&) noexcept;
    PrewarmedPrograms& operator=(PrewarmedPrograms&&) noexcept;
};

class ClassicalStereo {
   public:
    // ctx/dev are borrowed (must outlive the engine). Throws std::runtime_error on errors
    // (unsupported resolution, OpenCL failures, kernel build log on build failure).
    // If prewarmed matches this engine's compiled program parameters, its cl_programs and
    // cached binaries are adopted directly instead of rebuilding/reloading.
    ClassicalStereo(cl_context ctx, cl_device_id dev, const Config& cfg, PrewarmedPrograms* prewarmed = nullptr);
    ~ClassicalStereo();
    ClassicalStereo(const ClassicalStereo&) = delete;
    ClassicalStereo& operator=(const ClassicalStereo&) = delete;

    // Build or load OpenCL programs for cfg ahead of frame #1 (e.g. while cameras/ISP start up).
    static PrewarmedPrograms prewarmPrograms(cl_context ctx, cl_device_id dev, const Config& cfg);
    // Compile any missing binaries for cfg into cfg.kernelCacheDir if not already present in
    // cfg.kernelCacheDir or a read-only system prebuilt cache (/usr/share/depthai/gpustereo,
    // /vendor/share/depthai/gpustereo). Returns immediately when already cached.
    static bool warmupCache(cl_context ctx, cl_device_id dev, const Config& cfg);

    // Queue one frame (images are copied; the caller may reuse its buffers after return).
    // Returns false (nothing queued) when framesInFlight frames are already pending: call
    // wait()/poll() first.
    bool submit(const uint8_t* left, const uint8_t* right, float fx, float baselineMm, uint64_t userTag);
    // Same with zero-copy input and / or GPU output encoding (see FrameInput).
    bool submit(const FrameInput& in);
    // true when the device can import dma-bufs (cl_qcom_dmabuf_host_ptr; otherwise every frame takes the copy paths)
    bool dmabufImport() const;

    // Next result in submission order. poll(): only if it is ready; wait(): blocks (returns
    // false / nullopt when nothing is pending). The Result& overloads reuse out's vectors
    // (no allocation in steady state).
    bool poll(Result& out);
    bool wait(Result& out);
    std::optional<Result> poll();
    std::optional<Result> wait();

    // Blocking single frame on pipeline 0 (the reference's run()); requires no pending frames.
    Result process(const uint8_t* left, const uint8_t* right, float fx = 0.f, float baselineMm = 0.f);

    // Clear the temporal history of every pipeline (waits for pending frames first).
    void reset();

    int pending() const;
    int framesInFlight() const;
    // Device memory: bytes of one pipeline (buffers + images), the budget the frames in flight were chosen for, the
    // frames in flight requested (before the cap), and a one-line description of the geometry (grid, cell, D, padding).
    size_t pipelineBytes() const;
    size_t memoryBudget() const;
    int requestedFramesInFlight() const;
    std::string geometryInfo() const;
    const Config& config() const { return cfg_; }
    bool adrenoWavePath() const;  // qcom subgroup kernels compiled (WAVE_SGM)
    Stats stats() const;
    // Formatted OpenCL source and build options (for diagnostics / tests).
    static std::string kernelSource(const Config& cfg);
    static std::string buildOptions(cl_device_id dev);

    struct Impl;

   private:
    Config cfg_;
    std::unique_ptr<Impl> impl_;
};

}  // namespace classical
