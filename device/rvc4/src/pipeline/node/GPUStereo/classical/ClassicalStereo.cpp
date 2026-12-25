// Classical stereo engine: host orchestration, a port of _pipeline() / build() / stream() of the
// reference method.py (stereo-autoresearch tag deploy-v2.9 = deploy-v2.2 outputs, Phase S speed-ups) for
// its two deployment configurations (module defaults with USE_CPU = True -> SGM_MODE "cpu", and
// USE_CPU = False -> "wave"). Only the code paths active there are ported. GPU-only: any input size as the
// reference's Phase 7 (p7v2 9fa4db0: _cell / _geom, padded grid, D from the width, 4x4 cells above 1920*1080).
// Phase S (all bit-identical to deploy-v2.2): fused quarter-res coarse level in disparity slices
// (Q_SPLIT), wave SGM work-groups of half waves (WLS 64), 16-bit WTA keys on the CPU, contiguous per-pixel
// records in the wave SGM, census / blur / cost / SGM / row DT / seed plane reading through image objects
// and zero-copy image views of buffers (texture path), compact even cost volume (GPU-only, D_eff <= 64),
// fused band WTA, 16-row vector loads in the fill column pass, clFlush before the CPU row pass, the
// GPU+CPU odd cost volume enqueued with the CPU-concurrent work (ODD_DEFER) and the CPU row pass in two
// halves with the backward row DT of the first half meanwhile (SPLIT_POST, worker pinned; its band windows in
// the Ld scratch, so no kernel ever writes a buffer the CPU has mapped).
#include "ClassicalStereo.hpp"

#if defined(__linux__)
    #include <dlfcn.h>
#endif

#include <CL/cl_ext.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <list>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <variant>

#include "classical_kernels.h"
#include "classical_native.h"
#if __has_include(<CL/cl_ext_qcom.h>)
    #include <CL/cl_ext_qcom.h>  // cl_qcom_dmabuf_host_ptr (Adreno SDK header, not part of this repository)
#endif
#if defined(CL_MEM_EXT_HOST_PTR_QCOM) && defined(CL_MEM_HOST_WRITEBACK_QCOM) && !defined(CL_MEM_DMABUF_HOST_PTR_QCOM)
    #define CL_MEM_DMABUF_HOST_PTR_QCOM 0x411D
typedef struct _cl_mem_dmabuf_host_ptr {
    cl_mem_ext_host_ptr ext_host_ptr;
    int dmabuf_filedesc;
    void* dmabuf_hostptr;
} cl_mem_dmabuf_host_ptr;
#endif
#if defined(CL_MEM_EXT_HOST_PTR_QCOM) && defined(CL_MEM_DMABUF_HOST_PTR_QCOM) && defined(CL_MEM_HOST_WRITEBACK_QCOM)
    #define CLASSICAL_HAVE_DMABUF 1
#else
    #define CLASSICAL_HAVE_DMABUF 0
#endif

namespace classical {

namespace {

// ---- method constants (reference module defaults; see method.py) ----
constexpr int kP1 = 44, kP2 = 192;
constexpr int kInvalidCost = 9;
constexpr int kCX = 4, kCY = 4;
constexpr double kFillSS = 100.0, kFillSR = 16.0;
constexpr double kRobustFillSS = 100.0, kRobustFillSR = 20.0;
constexpr float kRobustFillTau = 1.0f;
constexpr double kAggSS = 22.0, kAggSR = 22.0;
constexpr int kDS = 32;
constexpr int kCensusT = 15;
constexpr double kTempK = 2.0, kTempT = 0.5, kTempA = 0.6, kTempB = 0.3;
constexpr int kTempPen = 0;   // reference TEMP_PEN: disagreement with the history does not lower the confidence
constexpr int kRG = 4, kVG = 4;
constexpr int kFR = 5;
constexpr int kSymmT = 16;
constexpr int kFrangeMargin = 12, kFrangeQmin = 32;
constexpr int kWLS = 64;     // WLS_: wave SGM work-group (half waves); sgmA_w8: WLSA8_
constexpr int kWLSA8 = 128;
constexpr int kQS = 4;       // QS_: coarse level disparity slices

// ---- OpenCL helpers ----
void check(cl_int err, const char* what) {
    if(err != CL_SUCCESS) throw std::runtime_error(std::string("ClassicalStereo: ") + what + " failed with OpenCL error " + std::to_string(err));
}

// Resolve OpenCL 1.2 entry points omitted from the public RVC4 SDK stub libOpenCL.so at runtime from the loaded
// OpenCL library (real Qualcomm libOpenCL.so on RVC4, or system libOpenCL.so on host).
template <typename Fn>
Fn resolveCl(const char* name) {
#if defined(__linux__)
    return reinterpret_cast<Fn>(dlsym(RTLD_DEFAULT, name));
#else
    (void)name;
    return nullptr;
#endif
}

cl_int dynClFlush(cl_command_queue q) {
    using Fn = cl_int (*)(cl_command_queue);
    static const Fn fn = resolveCl<Fn>("clFlush");
    return fn ? fn(q) : clFinish(q);
}

cl_int dynClEnqueueCopyBuffer(cl_command_queue q,
                              cl_mem src,
                              cl_mem dst,
                              size_t srcOffset,
                              size_t dstOffset,
                              size_t size,
                              cl_uint numWait,
                              const cl_event* waitList,
                              cl_event* ev) {
    using Fn = cl_int (*)(cl_command_queue, cl_mem, cl_mem, size_t, size_t, size_t, cl_uint, const cl_event*, cl_event*);
    static const Fn fn = resolveCl<Fn>("clEnqueueCopyBuffer");
    return fn ? fn(q, src, dst, srcOffset, dstOffset, size, numWait, waitList, ev) : CL_INVALID_OPERATION;
}

cl_int dynClEnqueueCopyBufferToImage(cl_command_queue q,
                                     cl_mem src,
                                     cl_mem dst,
                                     size_t srcOffset,
                                     const size_t dstOrigin[3],
                                     const size_t region[3],
                                     cl_uint numWait,
                                     const cl_event* waitList,
                                     cl_event* ev) {
    using Fn = cl_int (*)(cl_command_queue, cl_mem, cl_mem, size_t, const size_t[3], const size_t[3], cl_uint, const cl_event*, cl_event*);
    static const Fn fn = resolveCl<Fn>("clEnqueueCopyBufferToImage");
    return fn ? fn(q, src, dst, srcOffset, dstOrigin, region, numWait, waitList, ev) : CL_INVALID_OPERATION;
}

cl_int dynClEnqueueReadBufferRect(cl_command_queue q,
                                  cl_mem buf,
                                  cl_bool blocking,
                                  const size_t bufOrigin[3],
                                  const size_t hostOrigin[3],
                                  const size_t region[3],
                                  size_t bufRowPitch,
                                  size_t bufSlicePitch,
                                  size_t hostRowPitch,
                                  size_t hostSlicePitch,
                                  void* ptr,
                                  cl_uint numWait,
                                  const cl_event* waitList,
                                  cl_event* ev) {
    using Fn = cl_int (*)(cl_command_queue, cl_mem, cl_bool, const size_t[3], const size_t[3], const size_t[3], size_t, size_t, size_t, size_t, void*, cl_uint,
                          const cl_event*, cl_event*);
    static const Fn fn = resolveCl<Fn>("clEnqueueReadBufferRect");
    return fn ? fn(q, buf, blocking, bufOrigin, hostOrigin, region, bufRowPitch, bufSlicePitch, hostRowPitch, hostSlicePitch, ptr, numWait, waitList, ev)
              : CL_INVALID_OPERATION;
}

cl_int dynClGetProgramInfo(cl_program prog, cl_program_info param, size_t paramSize, void* paramVal, size_t* paramSizeRet) {
    using Fn = cl_int (*)(cl_program, cl_program_info, size_t, void*, size_t*);
    static const Fn fn = resolveCl<Fn>("clGetProgramInfo");
    return fn ? fn(prog, param, paramSize, paramVal, paramSizeRet) : CL_INVALID_OPERATION;
}

std::string deviceString(cl_device_id dev, cl_device_info what) {
    size_t sz = 0;
    if(clGetDeviceInfo(dev, what, 0, nullptr, &sz) != CL_SUCCESS || sz == 0) return {};
    std::string s(sz, '\0');
    clGetDeviceInfo(dev, what, sz, &s[0], nullptr);
    while(!s.empty() && s.back() == '\0') s.pop_back();
    return s;
}

struct LocalArg {
    size_t bytes;
};

template <typename T>
void setArg(cl_kernel k, cl_uint idx, const T& v, const char* name) {
    if constexpr(std::is_same<T, LocalArg>::value) {
        cl_int e = clSetKernelArg(k, idx, v.bytes, nullptr);
        if(e != CL_SUCCESS)
            throw std::runtime_error(std::string("ClassicalStereo: clSetKernelArg(") + name + ", " + std::to_string(idx) + ") error " + std::to_string(e));
    } else {
        static_assert(std::is_same<T, cl_mem>::value || std::is_same<T, int32_t>::value || std::is_same<T, float>::value,
                      "kernel args: cl_mem, int32_t, float or LocalArg only");
        cl_int e = clSetKernelArg(k, idx, sizeof(T), &v);
        if(e != CL_SUCCESS)
            throw std::runtime_error(std::string("ClassicalStereo: clSetKernelArg(") + name + ", " + std::to_string(idx) + ") error " + std::to_string(e));
    }
}

// ---- Python %-format (the subset used by the template: %(name)d, %(name)f, %(name)s, %%) ----
using FmtVal = std::variant<long long, double, std::string>;

std::string pyFormat(const char* tmpl, const std::map<std::string, FmtVal>& vals) {
    std::string out;
    out.reserve(std::strlen(tmpl) + 4096);
    for(const char* p = tmpl; *p; ++p) {
        if(*p != '%') {
            out += *p;
            continue;
        }
        ++p;
        if(*p == '%') {
            out += '%';
            continue;
        }
        if(*p != '(') throw std::runtime_error("kernel template: unsupported format at offset " + std::to_string(p - tmpl));
        const char* e = std::strchr(p, ')');
        if(!e) throw std::runtime_error("kernel template: unterminated %(");
        std::string name(p + 1, e);
        char conv = e[1];
        p = e + 1;
        auto it = vals.find(name);
        if(it == vals.end()) throw std::runtime_error("kernel template: no value for " + name);
        char buf[64];
        if(conv == 'd') {
            long long v = std::holds_alternative<long long>(it->second) ? std::get<long long>(it->second) : (long long)std::get<double>(it->second);
            std::snprintf(buf, sizeof buf, "%lld", v);
            out += buf;
        } else if(conv == 'f') {
            double v = std::holds_alternative<double>(it->second) ? std::get<double>(it->second) : (double)std::get<long long>(it->second);
            std::snprintf(buf, sizeof buf, "%f", v);
            out += buf;
        } else if(conv == 's') {
            out += std::get<std::string>(it->second);
        } else {
            throw std::runtime_error(std::string("kernel template: unsupported conversion ") + conv);
        }
    }
    return out;
}

std::string lut16(int n, double denom) {  // ", ".join(str(int(round(16 * np.exp(-r / denom)))) for r in range(n))
    std::string s;
    for(int r = 0; r < n; r++) {
        if(r) s += ", ";
        s += std::to_string((long long)std::nearbyint(16.0 * std::exp(-r / denom)));
    }
    return s;
}

std::string dtLut256(double ss, double sr) {
    const double k1 = std::pow(2.0, 0.5) / ss, k2 = ss / sr;
    std::string s;
    s.reserve(256 * 14);
    char buf[32];
    for(int d = 0; d < 256; d++) {
        if(d) s += ", ";
        std::snprintf(buf, sizeof buf, "%.7ff", (float)std::exp(-k1 * (1.0 + k2 * d)));
        s += buf;
    }
    return s;
}

struct Geometry {
    int FW, FH;      // native input / output size
    int cell;        // matching grid cell: cell x cell stereo-input pixels (2 in GPU_ONLY; high-res inputs downscale on GPU)
    int PW, PH;      // stereo matching input (= padded input when !scaled, or capped downscaled stereo size when scaled)
    bool pad;        // !scaled && (PW != FW || PH != FH): input is copied and edge-replicated; outputs cropped
    bool scaled;     // FW * FH > 1920 * 1080 (GPU_ONLY): downscale FWxFH -> PWxPH on GPU for cell=2 SGM, guide-upsample to FWxFH
    int outW, outH;  // fill_up / hd / hc dimensions (FW x FH when scaled, else PW x PH)
    int W, H;        // matching grid (PW / cell x PH / cell)
    int D;           // allocated disparities on the matching grid (multiple of 16, >= 64)
    int dMaxEff;     // upper cap on runtime D_eff (multiple of 16, [32, D])
    int NT;          // D / 8
    int QW, QH, QD;  // coarse level (half of the grid), QD = D / 2
    int QTY;         // q_fused2 thread rows per work-group (tile 32 x 5 QTY)
    int BLR;         // pre-census blur radius (1: 3x3)
    size_t n, nf, nOut;  // W * H, PW * PH, outW * outH
};

int bitLength(int v) {
    int b = 0;
    while(v > 0) {
        b++;
        v >>= 1;
    }
    return b;
}

// Grid, stereo matching resolution, and D from input size (+ device memory budget when known).
// GPU_ONLY: cell=2 up to 1920x1080 (exact match to p7v2); above 1920x1080, cap the internal cell=2
// stereo resolution to fit the memory budget (preserving aspect ratio, multiples of 32) instead of
// dropping to coarse cell=4, then guide-upsample back to native FW x FH against the full-res image.
Geometry geometryFor(const Config& cfg, size_t budget = 0) {
    Geometry g{};
    g.FW = cfg.width;
    g.FH = cfg.height;
    if(cfg.mode == Mode::GPU_CPU) {
        if(cfg.width == 1280 && cfg.height == 800) {
            g.D = 128;
        } else if(cfg.width == 640 && cfg.height == 400) {
            g.D = 64;
        } else {
            throw std::invalid_argument("ClassicalStereo: GPU_CPU mode supports 1280x800 and 640x400 inputs only, got " + std::to_string(cfg.width) + "x" +
                                        std::to_string(cfg.height) + " (use GPU_ONLY for other sizes)");
        }
        g.dMaxEff = g.D;
        if(cfg.maxDisparity > 0) {
            const int reqDisp = std::min(cfg.maxDisparity, cfg.width);
            const int dGrid = std::min(128, 16 * std::max(2, (int)std::ceil((double)reqDisp / 32.0)));
            g.dMaxEff = dGrid;
            g.D = std::max(64, dGrid);
        }
        g.cell = 2;
        g.PW = cfg.width;
        g.PH = cfg.height;
        g.outW = g.PW;
        g.outH = g.PH;
        g.W = cfg.width / 2;
        g.H = cfg.height / 2;
        g.QW = g.W / 2;
        g.QH = g.H / 2;
        g.QTY = 8;  // unified tile height (launches rounded up, kernels guard)
        g.pad = false;
        g.scaled = false;
    } else {
        if(cfg.width < 16 || cfg.height < 16)
            throw std::invalid_argument("ClassicalStereo: input " + std::to_string(cfg.width) + "x" + std::to_string(cfg.height) + " too small");
        const double px = (double)cfg.width * cfg.height;
        constexpr double kMaxStereoPx = 1920.0 * 1080.0;
        g.cell = 2;
        if(px <= kMaxStereoPx) {
            g.scaled = false;
            constexpr int pw = 32, ph = 32;  // grid multiples of 16
            g.PW = (cfg.width + pw - 1) / pw * pw;
            g.PH = (cfg.height + ph - 1) / ph * ph;
            g.pad = g.PW != g.FW || g.PH != g.FH;
            g.outW = g.PW;
            g.outH = g.PH;
            if(cfg.maxDisparity > 0) {
                const int reqDisp = std::min(cfg.maxDisparity, cfg.width);
                const int dGrid = std::min(256, 16 * std::max(2, (int)std::ceil((double)reqDisp / 32.0)));
                g.dMaxEff = dGrid;
                g.D = std::max(64, dGrid);
            } else {
                const double r = std::nearbyint(128.0 / 16.0 * (double)cfg.width / 1280.0);
                g.D = 16 * std::max(4, (int)r);
                if(g.D > 256)
                    throw std::invalid_argument("ClassicalStereo: input width " + std::to_string(cfg.width) + " needs D " + std::to_string(g.D) +
                                                " grid disparities (at most 256 supported)");
                g.dMaxEff = g.D;
            }
        } else {
            g.scaled = true;
            g.pad = false;
            g.outW = g.FW;
            g.outH = g.FH;
            const size_t nOut = (size_t)g.FW * g.FH;
            double targetPx = kMaxStereoPx;
            for(int iter = 0; iter < 16; iter++) {
                const double sc = std::sqrt(targetPx / px);
                int sw = std::max(64, 32 * (int)std::nearbyint(cfg.width * sc / 32.0));
                int sh = std::max(64, 32 * (int)std::nearbyint(cfg.height * sc / 32.0));
                int dGrid, d;
                if(cfg.maxDisparity > 0) {
                    const int reqDisp = std::min(cfg.maxDisparity, cfg.width);
                    const double gridReq = (double)reqDisp * ((double)sw / (double)cfg.width) / 2.0;
                    dGrid = std::min(256, 16 * std::max(2, (int)std::ceil(gridReq / 16.0)));
                    d = std::max(64, dGrid);
                } else {
                    // Preserve at least the 1280x800 minimum-depth ratio (0.20 * width -> 0.10 * sw grid disparities)
                    d = std::min(256, 16 * std::max(4, (int)std::ceil(128.0 / 16.0 * (double)sw / 1280.0)));
                    dGrid = d;
                }
                const size_t w = (size_t)(sw / 2), h = (size_t)(sh / 2), n = w * h, nf = (size_t)sw * sh;
                // Conservative GPU_ONLY pipeline estimate: 5*n*D (C, V, wLd, wSv) + ~220*n + ~15*nf + 18*nOut (hd/hc/raw) + headroom
                const size_t est = 5 * n * (size_t)d + 220 * n + 15 * nf + 18 * nOut + (24ull << 20);
                g.PW = sw;
                g.PH = sh;
                g.D = d;
                g.dMaxEff = dGrid;
                if(budget == 0 || est <= budget || targetPx <= 640.0 * 400.0) break;
                targetPx *= 0.88;
            }
        }
        g.W = g.PW / g.cell;
        g.H = g.PH / g.cell;
        g.QW = g.W / 2;
        g.QH = g.H / 2;
        g.QTY = 8;  // QTY_ (launches rounded up, kernels guard)
    }
    g.NT = g.D / 8;
    g.QD = g.D / 2;
    g.BLR = g.cell >= 4 ? 6 : 1;  // _blr()
    g.n = (size_t)g.W * g.H;
    g.nf = (size_t)g.PW * g.PH;
    g.nOut = (size_t)g.outW * g.outH;
    return g;
}

uint64_t fnv1a(const std::string& s, uint64_t h = 1469598103934665603ull) {
    for(unsigned char c : s) {
        h ^= c;
        h *= 1099511628211ull;
    }
    return h;
}

size_t ceilDiv(size_t a, size_t b) { return (a + b - 1) / b; }

// Output encode (the GPUStereo node's format), bit-exact with the node's CPU encode without relying on the GPU's
// sqrt or division rounding: conf8 = the number of host-computed thresholds the clamped confidence reaches
// (binary search over 256 floats), depth16 = a host-computed table over the integer disparity; d * 16 is exact,
// so its round-half-even matches.
const char* const kEncodeSource = R"CLC(
__kernel void encode_out(__global const float* d, __global const float* c, int thr, __global const float* cth,
                         __global const ushort* zlut, int flags, __global ushort* disp, __global ushort* depth, __global uchar* conf, int pitch) {
    /* output pixel (x, y) of the input-size frame <- (x, y) of the padded grid output (row pitch pitch) */
    int x = get_global_id(0), y = get_global_id(1), i = y * get_global_size(0) + x, si = y * pitch + x;
    float ci = fmin(fmax(c[si], 0.0f), 255.0f);
    uint q = 0;
    for (uint step = 128; step > 0; step >>= 1)
        if (q + step <= 255 && ci >= cth[q + step]) q += step;
    float di = d[si];
    uint v = 0;
    if (di > 0.0f && q >= (uint)thr) v = min(convert_uint_sat_rte(di * 16.0f), 65535u);
    if (flags & 1) disp[i] = (ushort)v;
    if (flags & 4) conf[i] = (uchar)q;
    if (flags & 2) depth[i] = zlut[v];
}
)CLC";

// conf8 of a clamped confidence, exactly as the node's CPU encode (scalar formula = its NEON path).
uint32_t conf8Of(float ci) { return static_cast<uint32_t>(std::lrint(255.f * std::sqrt(ci * (1.f / 255.f)))); }

// th[k] = the smallest float c in [0, 255] with conf8Of(c) >= k (th[0] = 0); conf8Of is monotonic in c.
const std::vector<float>& confThresholds() {
    static const std::vector<float> th = [] {
        std::vector<float> t(256, 0.f);
        for(uint32_t k = 1; k < 256; k++) {
            uint32_t lo = 0, hi;  // float bit patterns (positive floats order like their bits): lo fails, hi passes
            const float f255 = 255.f;
            std::memcpy(&hi, &f255, 4);
            while(hi - lo > 1) {
                const uint32_t mid = lo + (hi - lo) / 2;
                float m;
                std::memcpy(&m, &mid, 4);
                if(conf8Of(m) >= k)
                    hi = mid;
                else
                    lo = mid;
            }
            std::memcpy(&t[k], &hi, 4);
        }
        return t;
    }();
    return th;
}

}  // namespace

// ------------------------------------------------------------------------------------------------
namespace {

// method.py _pipeline(): the kparams dict with the module defaults (+ the parametrized resolution keys)
std::map<std::string, FmtVal> formatValues(const Config& cfg, const Geometry& g) {
    std::map<std::string, FmtVal> v;
    auto I = [&](const char* k, long long x) { v[k] = x; };
    auto F = [&](const char* k, double x) { v[k] = x; };
    I("FR_FILL", 0);
    I("GEDGE", 0);
    I("SGMF_ON", 0);
    I("BT_PEN", 4);
    I("OH_MIN", 8);
    I("TG_MIN", 0);
    I("TG_D", 2);
    I("GSGM", 0);
    I("OUTER_HALF", 1);
    I("ADAPT_K", 0);
    F("EDGE_HI", 3.0);
    F("EDGE_LO", 0.25);
    F("STD_HI", 1.0);
    F("STD_LO", 1.0);
    I("FR_MARGIN", kFrangeMargin);
    I("QTY", g.QTY);
    I("QS", kQS);
    I("WLS", kWLS);
    v["WSG"] = std::string(kWLS == 64 ? "\"half\"" : "\"full\"");
    I("WLSA8", kWLSA8);
    v["WSGA8"] = std::string(kWLSA8 == 64 ? "\"half\"" : "\"full\"");
    I("QMIN", kFrangeQmin);
    I("CENSUS_DZ", 1);
    I("SYMM_SCALE", 1);
    I("D", g.D);
    I("INVALID", kInvalidCost);
    I("CX", kCX);
    I("CY", kCY);
    I("FR", kFR);
    I("DS", kDS);
    F("TEMP_K", kTempK);
    F("TEMP_T", kTempT);
    F("TEMP_A", kTempA);
    F("TEMP_B", kTempB);
    I("TEMP_PEN", kTempPen);
    I("RG", kRG);
    I("RR", 2);
    I("RW", 4);
    F("RSR", 10.0);
    I("RLAM", 6);
    I("RST", 2);
    I("CELL", g.cell);
    I("BLR", g.BLR);
    {
        std::string binw;  // ", ".join(str(math.comb(2 * BLR, k)) for k in range(2 * BLR + 1))
        long long c = 1;
        for(int k = 0; k <= 2 * g.BLR; k++) {
            if(k) binw += ", ";
            binw += std::to_string(c);
            c = c * (2 * g.BLR - k) / (k + 1);
        }
        v["BINW"] = binw;
    }
    I("CRS", std::max(1, g.cell / 2));                  // CENSUS_RS or max(1, CELL // 2)
    I("CSH", bitLength(g.cell * g.cell / 2) - 1);       // log2(CELL^2 / 2)
    I("QSH", bitLength(4 * g.cell * g.cell) - 1);       // log2(4 CELL^2)
    v["ALUT"] = dtLut256(kAggSS, kAggSR);
    v["FLUT"] = dtLut256(kFillSS, kFillSR);
    v["QLUT"] = dtLut256(0.5 * kRobustFillSS, kRobustFillSR);
    // 8-lane wave SGM layout (node, see gen_kernels.py): Sv pixel stride 16 in the GPU-only mode (Lr in its upper half),
    // NT in the GPU+CPU mode (the CPU reads Sv); the Ld scratch in V's unused upper half when NT >= 16, else in Ld
    I("SV8S", cfg.mode == Mode::GPU_ONLY ? 16 : g.NT);
    v["LD8"] = std::string(g.NT >= 16 ? "V[(size_t)(i) * NT + 8 + sub]" : "Ld[(size_t)(i) * NT + sub]");
    return v;
}

const KernelProgram& programInfo(const char* name) {
    for(int i = 0; i < kKernelProgramCount; i++)
        if(!std::strcmp(kKernelPrograms[i].name, name)) return kKernelPrograms[i];
    throw std::logic_error(std::string("ClassicalStereo: no program ") + name);
}

std::string programSource(const Config& cfg, const Geometry& g, const char* name) {
    const auto v = formatValues(cfg, g);
    if(!std::strcmp(name, "main")) return pyFormat(kKernelTemplate, v);
    const KernelProgram& p = programInfo(name);
    if(!std::strcmp(name, "wi")) {
        const std::string tmpl = std::string(kKernelPrefix_wi) + p.own;
        return pyFormat(tmpl.c_str(), v);
    }
    const std::string tmpl = std::string(kKernelTemplate, p.prefixLen) + p.own;
    return pyFormat(tmpl.c_str(), v);
}

cl_mem image2d(cl_context ctx, cl_channel_order order, cl_channel_type type, size_t w, size_t h, cl_mem buffer, size_t pitch) {
    cl_image_format f{order, type};
    cl_image_desc d;
    std::memset(&d, 0, sizeof d);
    d.image_type = CL_MEM_OBJECT_IMAGE2D;
    d.image_width = w;
    d.image_height = h;
    d.image_row_pitch = buffer ? pitch : 0;
    d.buffer = buffer;
    cl_int err = 0;
    cl_mem m = clCreateImage(ctx, buffer ? 0 : CL_MEM_READ_WRITE, &f, &d, nullptr, &err);
    if(err != CL_SUCCESS) {
        if(m) clReleaseMemObject(m);
        return nullptr;
    }
    return m;
}

}  // namespace

std::string ClassicalStereo::kernelSource(const Config& cfg) { return programSource(cfg, geometryFor(cfg), "main"); }

std::string ClassicalStereo::buildOptions(cl_device_id dev) {
    // CL2.0 on Adreno: subgroup extensions (wave SGM), as the reference
    return deviceString(dev, CL_DEVICE_NAME).find("Adreno") != std::string::npos ? "-cl-std=CL2.0" : "";
}

static void padInput(const Geometry& g, const uint8_t* src, uint8_t* dst, size_t srcStride = 0) {
    const size_t stride = srcStride ? srcStride : (size_t)g.FW;
    if(!g.pad && stride == (size_t)g.FW) {
        std::memcpy(dst, src, g.nOut);
        return;
    }
    for(int y = 0; y < g.FH; y++) {
        uint8_t* d = dst + (size_t)y * g.outW;
        std::memcpy(d, src + (size_t)y * stride, g.FW);
        if(g.outW > g.FW) std::memset(d + g.FW, d[g.FW - 1], g.outW - g.FW);
    }
    for(int y = g.FH; y < g.outH; y++) std::memcpy(dst + (size_t)y * g.outW, dst + (size_t)(g.FH - 1) * g.outW, g.outW);
}

// ------------------------------------------------------------------------------------------------
struct Pipeline;

// The reference's programs of one context (method.py _pipeline(): prg, prg_bw, prg_q, prg_rf, and on the
// Adreno prg_wi + prg_img). Kernels of the same name exist in several programs (prg_wi contains KERNELS).
struct Programs {
    cl_program main = nullptr, bw = nullptr, q = nullptr, rf = nullptr, wi = nullptr, img = nullptr;
    cl_program enc = nullptr;  // output encode (GPUStereo node format), not part of the reference
    void release() {
        for(cl_program p : {main, bw, q, rf, wi, img, enc})
            if(p) clReleaseProgram(p);
        main = bw = q = rf = wi = img = enc = nullptr;
    }
};

struct ClassicalStereo::Impl {
    Config cfg;
    Geometry g;
    cl_context ctx;
    cl_device_id dev;
    Programs progs;
    bool adrenoName = false;  // device name "Adreno": image programs (prg_wi / prg_img)
    bool qcomExt = false;     // cl_qcom_subgroup_shuffle: buffer layouts of the qcom wave kernels
    bool adreno = false;      // WAVE_SGM (qcom shuffle kernels compiled)
    bool splitPost = false;   // GPU+CPU: CPU row pass in two halves (SPLIT_POST)
    bool dmabuf = false;      // cl_qcom_dmabuf_host_ptr: zero-copy input / encode targets
    bool prewarmUsed = false;  // true when ctor adopted PrewarmedPrograms directly
    std::unique_ptr<CpuSgm> cpu;
    std::mutex cpuMutex;  // _CPU_LOCK: one CPU SGM at a time
    std::vector<std::unique_ptr<Pipeline>> pipes;
    std::deque<int> order;  // pending frames: pipeline index, submission order
    uint64_t submitted = 0;
    // stats
    mutable std::mutex statMu;
    uint64_t frames = 0, cpuFrames = 0;
    double cpuMsSum = 0;
    int lastDeff = 0;
    uint64_t zcFrames = 0, encFrames = 0, importFailures = 0;
    size_t persistentImports = 0;
    // device memory (frames in flight within the budget)
    size_t maxAlloc = 0, globalMem = 0, budget = 0, pipeBytes = 0;
    int requestedFif = 0;

    std::string kernelCacheKey(const std::string& src, std::string& drvDirName, std::string& fileName) const;
    bool hasCachedBinary(const std::string& drvDirName, const std::string& fileName) const;
    cl_program buildProgram(cl_context c, const std::string& src);
    Programs buildPrograms(cl_context c);
};

struct Pipeline {
    ClassicalStereo::Impl* E;
    int index;
    cl_context ctx = nullptr;  // E->ctx, or an own context (Config::contextPerPipeline)
    Programs P;                // built for ctx
    bool ownCtx = false;
    cl_command_queue q = nullptr;
    std::map<std::pair<cl_program, std::string>, cl_kernel> kern;
    std::vector<cl_mem> owned;
    // buffers (names as in method.py)
    cl_mem btmp{}, raw_l{}, raw_r{}, full_l{}, full_r{}, bl{}, br{}, img{}, imgh{}, cl_{}, ml{}, mr{}, lp{}, V{}, C{}, Vo{}, deff{}, hist{}, seed{}, conf{}, href{}, href2{}, nd{}, ex{},
        qb{}, sp{}, Vb{}, X{}, XT{}, cdisp{}, cdisp2{}, cdr{}, sqb{}, Je{}, Jo{}, wLd{}, wSv{}, wLr{}, pp{}, lut{}, qc{};
    cl_mem hd[2]{}, hc[2]{};
    // image objects (Phase S): blurred inputs, views of buffers
    cl_mem imL{}, imR{}, imMr{}, imFl{}, imFr{}, imC{}, imSv{}, imV{}, imSp{}, imQc{}, imC16{}, imVo{};
    bool cenImg = false;  // census + blur through images (prg_img)
    bool dbgCopyMr = false;
    bool wiImg = false;   // wave SGM / dthb / seed plane through image views (prg_wi): any of them
    // per image view (a view the driver refuses, e.g. a row pitch it cannot align, only switches its kernels to the buffer path)
    bool wiC = false, wiSv = false, wiV = false, wiSp = false, wiQc = false, wiC16 = false;
    bool dfa = false;     // ODD_DEFER (GPU+CPU): odd cost enqueued with the CPU-concurrent work
    int oXT = 0;
    int hk = 0;
    bool hvalid = false;
    int32_t deffOut = 0;  // D_eff of the last frame (read with the outputs)
    // zero-copy input / GPU encode of the queued job (submit(const FrameInput&))
    bool extIn = false;
    ExternalImage extL, extR;
    EncodeParams enc;
    ExternalImage outD, outZ, outC;
    struct Import {
        cl_mem buf = nullptr, view = nullptr;  // imported dma-buf, its R8 image view (census path) if the driver allows it
    };
    std::map<std::tuple<int, void*, size_t>, Import> persistentImports;  // per pipeline, until the engine is destroyed
    std::vector<cl_mem> frameImports;  // this frame's imports, released when its GPU work is done
    int importFailStreak = 0, encodeFailStreak = 0;
    bool importOff = false, encodeOff = false;  // repeated failures: copy / CPU-encode paths from then on
    cl_mem encTh = nullptr, encZ = nullptr;     // conf8 thresholds, depth16 table
    float encZNum = -1.f;
    cl_mem importDmabuf(const ExternalImage& e, cl_mem_flags flags);
    Import importInput(const ExternalImage& e);
    void releaseFrameImports();
    bool encodeOutputs(cl_mem dsrc, cl_mem csrc);
    // job slot
    enum State { IDLE, QUEUED, DONE };
    std::mutex mu;
    std::condition_variable cv;
    State state = IDLE;
    bool quit = false;
    std::vector<uint8_t> inL, inR;
    float fx = 0, bmm = 0;
    uint64_t tag = 0;
    std::chrono::steady_clock::time_point t0;
    Result res;
    std::exception_ptr err;
    std::thread th;

    Pipeline(ClassicalStereo::Impl* e, int idx);
    ~Pipeline();

    size_t bytes = 0;  // device memory of this pipeline (buffers + images with own storage)
    cl_mem buf(size_t nbytes, bool host) {
        if(E->maxAlloc && nbytes > E->maxAlloc)
            throw std::runtime_error("ClassicalStereo: a " + std::to_string(nbytes >> 20) + " MiB buffer exceeds CL_DEVICE_MAX_MEM_ALLOC_SIZE (" +
                                     std::to_string(E->maxAlloc >> 20) + " MiB) at " + std::to_string(E->g.FW) + "x" + std::to_string(E->g.FH));
        cl_int err = 0;
        cl_mem m = clCreateBuffer(ctx, CL_MEM_READ_WRITE | (host ? CL_MEM_ALLOC_HOST_PTR : 0), nbytes, nullptr, &err);
        check(err, ("clCreateBuffer(" + std::to_string(nbytes) + ")").c_str());
        owned.push_back(m);
        bytes += nbytes;
        return m;
    }
    cl_mem image(cl_channel_order order, cl_channel_type type, size_t w, size_t h, cl_mem buffer = nullptr, size_t pitch = 0) {
        cl_mem m = image2d(ctx, order, type, w, h, buffer, pitch);
        if(m) owned.push_back(m);
        if(m && !buffer) bytes += w * h * (order == CL_RG ? 2 : 1) * (type == CL_UNSIGNED_INT32 || type == CL_FLOAT ? 4 : 1);
        return m;
    }
    cl_kernel K(cl_program prog, const char* name) {
        auto key = std::make_pair(prog, std::string(name));
        auto it = kern.find(key);
        if(it != kern.end()) return it->second;
        cl_int err = 0;
        cl_kernel k = clCreateKernel(prog, name, &err);
        check(err, (std::string("clCreateKernel(") + name + ")").c_str());
        kern[key] = k;
        return k;
    }
    template <typename... A>
    void launch(cl_program prog, const char* name, std::initializer_list<size_t> gs, std::initializer_list<size_t> ls, A... args) {
        cl_kernel k = K(prog, name);
        cl_uint idx = 0;
        (setArg(k, idx++, args, name), ...);
        size_t G[3], L[3];
        int dims = 0;
        for(size_t x : gs) G[dims++] = x;
        int ld = 0;
        for(size_t x : ls) L[ld++] = x;
        if(ld && ld != dims) throw std::logic_error(std::string("launch dims mismatch: ") + name);
        check(clEnqueueNDRangeKernel(q, k, dims, nullptr, G, ld ? L : nullptr, 0, nullptr, nullptr), name);
    }
    template <typename... A>
    void launch(const char* name, std::initializer_list<size_t> gs, std::initializer_list<size_t> ls, A... args) {
        launch(P.main, name, gs, ls, args...);
    }
    void* map(cl_mem b, size_t nbytes, cl_map_flags f) {
        cl_int err = 0;
        void* p = clEnqueueMapBuffer(q, b, CL_TRUE, f, 0, nbytes, 0, nullptr, nullptr, &err);
        check(err, "clEnqueueMapBuffer");
        return p;
    }
    void unmap(cl_mem b, void* p) { check(clEnqueueUnmapMemObject(q, b, p, 0, nullptr, nullptr), "clEnqueueUnmapMemObject"); }

    void run(const uint8_t* left, const uint8_t* right, Result& out);
    void workerLoop();
};

Pipeline::Pipeline(ClassicalStereo::Impl* e, int idx) : E(e), index(idx) {
    const Geometry& g = E->g;
    const size_t n = g.n;
    const bool cpuMode = E->cfg.mode == Mode::GPU_CPU;
    const int W = g.W, H = g.H, D = g.D, NT = g.NT;
    cl_int err = 0;
    if(E->cfg.contextPerPipeline && idx > 0) {  // as the reference (minicl: one context per pipeline)
        ctx = clCreateContext(nullptr, 1, &E->dev, nullptr, nullptr, &err);
        check(err, "clCreateContext");
        ownCtx = true;
        P = E->buildPrograms(ctx);
    } else {
        ctx = E->ctx;
        P = E->progs;
    }
    cl_queue_properties props[] = {CL_QUEUE_PROPERTIES, 0, 0};
    q = clCreateCommandQueueWithProperties(ctx, E->dev, props, &err);
    check(err, "clCreateCommandQueueWithProperties");

    // allocation order as method.py (kernel speeds on the Adreno depend on buffer placement)
    const bool hostC = cpuMode;  // CPU SGM: cost volume, guide copy and the SGM outputs are zero-copy host buffers
    const size_t nf = g.nf;      // stereo-input pixels (PW * PH)
    const size_t nOut = g.nOut;  // native output pixels (FW * FH when scaled, else PW * PH)
    if(g.BLR >= 2) btmp = buf(4 * nf, false);  // separable blur row-pass scratch (cell 4)
    if(g.scaled) {
        raw_l = buf(nOut, false);
        raw_r = buf(nOut, false);
    }
    full_l = buf(nf, false);
    full_r = buf(nf, false);
    bl = buf(nf, false);
    br = buf(nf, false);
    // V: aggregated volume; also scratch for the right census pairs + the coarse level (before the cost),
    // and in the CPU mode the fill moments X / XT (after the backward row pass)
    const size_t nw = nf;
    const size_t bq = 8 * nw, qn = (size_t)g.QW * g.QH;
    const size_t coarseEnd = bq + 2 * qn + 8 * qn + 4 * (size_t)g.QD * qn + 256;  // q images, census, (q_fused2 parts <=) boxes, winners (nV)
    size_t vBytes = std::max(n * g.D, coarseEnd);
    vBytes = std::max(vBytes, 4 * 20 * n);  // X (10 n floats) + XT (10 n floats) alias V (dead after dthb/dth_fb)
    V = buf(vBytes, false);
    C = buf(n * g.D, hostC);
    img = buf(n, false);
    // ODD_DEFER: the odd cost runs after the vertical pass, so both census pair sets live outside its buffers
    dfa = cpuMode && E->qcomExt;
    if(dfa) {
        cl_ = buf(8 * nw, false);  // left census pairs (bits, mask)
        ml = buf(4 * nw, false);
    } else {
        cl_ = buf(4 * nw, false);
        ml = buf(4 * nw, false);
    }
    deff = buf(4, true);
    hist = buf(4 * (size_t)g.QD, false);
    {
        cl_uint zero = 0;
        check(clEnqueueFillBuffer(q, hist, &zero, 4, 0, 4 * (size_t)g.QD, 0, nullptr, nullptr), "clEnqueueFillBuffer");
    }
    mr = dfa ? buf(8 * nw, false) : V;  // SYMM: right census + mask as uint2 pairs (in V when free during census + cost)
    Vo = buf(n * kDS, false);  // b_Co = b_Vo (split modes: odd costs aggregated in place)
    seed = buf(nf, false);
    if(hostC) imgh = buf(n, true);
    cdisp = buf(4 * n, hostC);
    cdr = buf(4 * n, hostC);
    sqb = buf(24 * n, hostC);
    Je = buf(4 * 8 * (size_t)g.H * g.NT, false);
    Jo = buf(4 * 8 * (size_t)g.H * (kDS / 8), false);
    if(cpuMode) {  // SPLIT_V: device Ld scratch, host Sv (read by the CPU horizontal pass); Lr = Ld (SPLIT_H 0)
        wLd = buf(n * g.D, false);
        wSv = buf(n * g.D, true);
        wLr = wLd;
        // band windows (Vb at 0, Vob at 24 n bytes): with SPLIT_POST in the Ld scratch (dead after the vertical pass,
        // never mapped: the first half's row DT runs while the CPU still maps C), else in C (dead after the SGM)
        Vb = E->splitPost ? wLd : C;
    } else {  // Sv + Lr interleaved per pixel (qcom wave kernels), portable kernels: separate Lr
        wLd = buf(std::max(n * g.D, 8 * nf), false);  // also the left census pairs (lp, 8 B / input px: more than n D at cell 4, D < 128)
        wSv = buf(2 * n * g.D, false);
        wLr = E->qcomExt ? wSv : buf(n * g.D, false);
        Vb = C;  // b_Vb = b_Vob = b_C (C is dead after the SGM)
    }
    pp = buf(64, false);
    lut = buf(64, false);
    conf = buf(4 * n, false);
    hc[0] = buf(4 * nOut, false);  // b_cfull
    hd[0] = buf(4 * nOut, false);  // b_dref
    href = buf(4 * n, false);
    href2 = buf(4 * n, false);
    nd = buf(8 * n, false);
    hd[1] = buf(4 * nOut, false);
    hc[1] = buf(4 * nOut, false);
    X = V;  // fill moments: V is dead after the backward row pass (Vb is C or wLd, never V)
    XT = V;
    oXT = (int)(10 * n);
    ex = buf(4 * n, false);
    qb = buf(4 * n, false);
    sp = buf(8 * n, false);  // packed seed_plane taps (halfconf)

    // image objects (allocated after every buffer, as the reference)
    const size_t W2 = g.PW, H2 = g.PH;  // padded input
    // CLASSICAL_DEBUG_NOIMG (diagnostics): bit 0 = census / blur without images, bit 1 = no image views of the wave / DT buffers
    const char* noImgEnv = std::getenv("CLASSICAL_DEBUG_NOIMG");
    const int noImg = noImgEnv ? std::atoi(noImgEnv) : 0;
    if(P.img && !(noImg & 1)) {
        imL = image(CL_R, CL_UNSIGNED_INT8, W2, H2);
        imR = image(CL_R, CL_UNSIGNED_INT8, W2, H2);
        imMr = image(CL_RG, CL_UNSIGNED_INT32, W2, H2, mr, W2 * 8);  // right census pairs view
        imFl = image(CL_R, CL_UNSIGNED_INT8, W2, H2, full_l, W2);    // raw input views
        imFr = image(CL_R, CL_UNSIGNED_INT8, W2, H2, full_r, W2);
        if(std::getenv("CLASSICAL_DEBUG_FORCEIMG") && !imMr) {  // diagnostics (no image views of buffers, e.g. NVIDIA): own image + copy
            imMr = image(CL_RG, CL_UNSIGNED_INT32, W2, H2);
            dbgCopyMr = true;
        }
        cenImg = imL && imR && imMr && (g.BLR >= 2 || (imFl && imFr));
    }
    if(E->splitPost && E->qcomExt) cdisp2 = buf(4 * n, true);  // second-half disparities
    lp = dfa ? cl_ : wLd;  // left census pairs: own buffer (ODD_DEFER) or the Ld scratch (free until the vertical pass)
    if(P.wi && !(noImg & 2)) {
        const size_t cst = cpuMode ? NT : 8;  // texels (8 bytes) per pixel: compact (GPU-only) or the CPU-read layout
        imC = image(CL_RG, CL_UNSIGNED_INT32, W * cst, H, C, W * 8 * cst);
        if(!cpuMode) imSv = image(CL_RG, CL_UNSIGNED_INT32, (size_t)W * 16, H, wSv, (size_t)W * 128);
        imV = image(CL_RG, CL_UNSIGNED_INT32, (size_t)W * NT, H, V, (size_t)W * 8 * NT);
        imSp = image(CL_RG, CL_FLOAT, W, H, sp, (size_t)W * 8);
        const size_t qwp = ((size_t)g.QW + 63) / 64 * 64;  // image row pitch aligned (Adreno: 328-px rows fail)
        qc = buf(4 * 2 * qwp * g.QH, false);
        imQc = image(CL_R, CL_UNSIGNED_INT32, g.QW, 2 * (size_t)g.QH, qc, qwp * 4);
        if(!cpuMode && D > 64) imC16 = image(CL_RG, CL_UNSIGNED_INT32, (size_t)W * NT, H, C, (size_t)W * 8 * NT);
        imVo = image(CL_RG, CL_UNSIGNED_INT32, (size_t)W * (kDS / 8), H, Vo, (size_t)W * kDS);
        wiC = imC != nullptr;
        wiSv = cpuMode || imSv != nullptr;
        wiV = imV && imVo;
        wiSp = imSp != nullptr;
        wiQc = imQc != nullptr;
        wiC16 = imC16 != nullptr;
        wiImg = wiC || wiV || wiSp || wiQc || wiC16;
    }
    check(clFinish(q), "clFinish");
    inL.resize(nOut);  // native input when scaled, else padded input (host copies)
    inR.resize(nOut);
    th = std::thread(&Pipeline::workerLoop, this);
}

Pipeline::~Pipeline() {
    {
        std::lock_guard<std::mutex> lk(mu);
        quit = true;
    }
    cv.notify_all();
    if(th.joinable()) th.join();
    if(q) clFinish(q);
    for(auto& kv : kern) clReleaseKernel(kv.second);
    releaseFrameImports();
    for(auto& kv : persistentImports) {
        if(kv.second.view) clReleaseMemObject(kv.second.view);
        clReleaseMemObject(kv.second.buf);
    }
    persistentImports.clear();
    for(auto it = owned.rbegin(); it != owned.rend(); ++it) clReleaseMemObject(*it);
    if(q) clReleaseCommandQueue(q);
    if(ownCtx) {
        P.release();
        clReleaseContext(ctx);
    }
}

void Pipeline::workerLoop() {
    for(;;) {
        {
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [&] { return quit || state == QUEUED; });
            if(quit) return;
        }
        std::exception_ptr ep;
        try {
            run(extIn ? nullptr : inL.data(), extIn ? nullptr : inR.data(), res);
        } catch(...) {
            ep = std::current_exception();
        }
        {
            std::lock_guard<std::mutex> lk(mu);
            err = ep;
            res.userTag = tag;
            res.fx = fx;
            res.baselineMm = bmm;
            res.latencyMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            state = DONE;
        }
        cv.notify_all();
    }
}

// One frame (method.py _pipeline().run): blocking on this pipeline's queue.
void Pipeline::run(const uint8_t* left, const uint8_t* right, Result& out) {
    const Geometry& g = E->g;
    const int W = g.W, H = g.H, NT = g.NT, D = g.D;
    const size_t n = g.n, nf = g.nf;
    const size_t W2 = g.PW, H2 = g.PH;  // padded full-res input (= input when no padding)
    const bool cpuMode = E->cfg.mode == Mode::GPU_CPU;
    const bool adreno = E->adreno;
    const int32_t iW = W, iH = H;
    auto ru = [](size_t a, size_t b) { return (a + b - 1) / b * b; };  // launches rounded up (kernels guard)

    // this frame's dma-buf imports are released when its GPU work is done (also on errors)
    struct ImportGuard {
        Pipeline* p;
        ~ImportGuard() {
            if(!p->frameImports.empty()) {
                clFinish(p->q);
                p->releaseFrameImports();
            }
        }
    } importGuard{this};
    // input: zero-copy from the caller's dma-bufs (imported), else uploaded from host memory
    // (inputs that need padding arrive here as padded host copies: submit() copies them)
    cl_mem srcL = full_l, srcR = full_r, viewL = imFl, viewR = imFr;
    cl_mem fullLBuf = full_l;
    bool zc = false;
    if(g.scaled) {
        // High-res capped-grid mode: keep native FWxFH left in fullLBuf for guide-snapped upsampling,
        // and area-downscale FWxFH -> PWxPH on GPU for crisp cell=2 stereo matching.
        cl_mem rL = raw_l, rR = raw_r;
        if(left == nullptr) {
            Import a, b;
            if(E->dmabuf && !importOff) {
                a = importInput(extL);
                if(a.buf) b = importInput(extR);
            }
            if(a.buf && b.buf) {
                zc = true;
                importFailStreak = 0;
                rL = a.buf;
                rR = b.buf;
            } else {
                if(E->dmabuf && !importOff && ++importFailStreak >= 4) importOff = true;
                check(clEnqueueWriteBuffer(q, raw_l, CL_TRUE, 0, g.nOut, extL.ptr, 0, nullptr, nullptr), "write raw left");
                check(clEnqueueWriteBuffer(q, raw_r, CL_TRUE, 0, g.nOut, extR.ptr, 0, nullptr, nullptr), "write raw right");
            }
        } else {
            check(clEnqueueWriteBuffer(q, raw_l, CL_TRUE, 0, g.nOut, left, 0, nullptr, nullptr), "write raw left");
            check(clEnqueueWriteBuffer(q, raw_r, CL_TRUE, 0, g.nOut, right, 0, nullptr, nullptr), "write raw right");
        }
        fullLBuf = rL;
        launch("downscale_u8", {W2, H2}, {}, rL, full_l, (int32_t)g.FW, (int32_t)g.FH, (int32_t)W2, (int32_t)H2);
        launch("downscale_u8", {W2, H2}, {}, rR, full_r, (int32_t)g.FW, (int32_t)g.FH, (int32_t)W2, (int32_t)H2);
    } else if(left == nullptr) {
        Import a, b;
        if(E->dmabuf && !importOff) {
            a = importInput(extL);
            if(a.buf) b = importInput(extR);
        }
        if(a.buf && b.buf) {
            zc = true;
            importFailStreak = 0;
            fullLBuf = a.buf;
            if(!cenImg || g.BLR >= 2) {  // buffer reads (blur3 / blur_h)
                srcL = a.buf;
                srcR = b.buf;
            } else if(a.view && b.view) {
                viewL = a.view;
                viewR = b.view;
            } else {  // no image view of the import: one device copy into the upload buffers
                check(dynClEnqueueCopyBuffer(q, a.buf, full_l, 0, 0, nf, 0, nullptr, nullptr), "copy left");
                check(dynClEnqueueCopyBuffer(q, b.buf, full_r, 0, 0, nf, 0, nullptr, nullptr), "copy right");
            }
        } else {
            if(E->dmabuf && !importOff && ++importFailStreak >= 4) importOff = true;
            check(clEnqueueWriteBuffer(q, full_l, CL_TRUE, 0, nf, extL.ptr, 0, nullptr, nullptr), "write left");
            check(clEnqueueWriteBuffer(q, full_r, CL_TRUE, 0, nf, extR.ptr, 0, nullptr, nullptr), "write right");
        }
    } else {
        check(clEnqueueWriteBuffer(q, full_l, CL_TRUE, 0, nf, left, 0, nullptr, nullptr), "write left");
        check(clEnqueueWriteBuffer(q, full_r, CL_TRUE, 0, nf, right, 0, nullptr, nullptr), "write right");
    }
    out.zeroCopyInput = zc;
    const int32_t iW2 = (int32_t)W2, iH2 = (int32_t)H2;
    if(cenImg) {  // blurred images as R8 images, census through the texture path; left census as (bits, mask) pairs too
        if(g.BLR >= 2) {  // separable binomial blur (cell 4): row pass into btmp, column pass into the image
            launch("blur_h", {W2, H2}, {64, 4}, srcL, btmp, iW2, iH2);
            launch(P.img, "blur_vi", {W2, H2}, {64, 4}, btmp, imL, iW2, iH2);
            launch("blur_h", {W2, H2}, {64, 4}, srcR, btmp, iW2, iH2);
            launch(P.img, "blur_vi", {W2, H2}, {64, 4}, btmp, imR, iW2, iH2);
        } else {
            launch(P.img, "blur3n", {W2, H2}, {}, viewL, imL, iW2, iH2);
            launch(P.img, "blur3n", {W2, H2}, {}, viewR, imR, iW2, iH2);
        }
        launch(P.img, "downsample2i", {(size_t)W, (size_t)H}, {}, imL, img, iW, iH);
        launch(P.img, "census_ip", {W2, H2}, {}, imL, lp, ml, iW2, iH2, (int32_t)kCensusT);
        launch(P.img, "census_i", {W2, H2}, {}, imR, mr, ml, iW2, iH2, (int32_t)(-2 - kSymmT));
        if(dbgCopyMr) {
            const size_t o[3] = {0, 0, 0}, r[3] = {W2, H2, 1};
            check(dynClEnqueueCopyBufferToImage(q, mr, imMr, 0, o, r, 0, nullptr, nullptr), "dbg copy");
        }
    } else {
        if(g.BLR >= 2) {
            launch("blur_h", {W2, H2}, {64, 4}, srcL, btmp, iW2, iH2);
            launch("blur_v", {W2, H2}, {64, 4}, btmp, bl, iW2, iH2);
            launch("blur_h", {W2, H2}, {64, 4}, srcR, btmp, iW2, iH2);
            launch("blur_v", {W2, H2}, {64, 4}, btmp, br, iW2, iH2);
        } else {
            launch("blur3", {W2, H2}, {}, srcL, bl, iW2, iH2);
            launch("blur3", {W2, H2}, {}, srcR, br, iW2, iH2);
        }
        launch("downsample2", {(size_t)W, (size_t)H}, {}, bl, img, iW, iH);
        launch("census", {W2, H2}, {}, bl, cl_, ml, iW2, iH2, (int32_t)kCensusT);
        launch("census", {W2, H2}, {}, br, mr, ml, iW2, iH2, (int32_t)(-2 - kSymmT));  // SYMM: right pairs
    }

    // FRANGE: quarter-res coarse level -> D_eff (device buffer, no host sync); Q_SPLIT: disparity slices + merge
    {
        const size_t nw = nf, bq = 8 * nw, qn = (size_t)g.QW * g.QH;
        const int32_t oQ = (int32_t)bq, oQC = (int32_t)((bq + 2 * qn) / 4), oQH = (int32_t)((bq + 2 * qn + 8 * qn) / 2);
        const int32_t oQV = oQH + (int32_t)(g.QD * qn), oWQ = 2 * (oQV + (int32_t)(g.QD * qn));
        const int32_t oPart = 2 * oQH / 16;  // q_fused2 parts (int4 units)
        const size_t QW = g.QW, QH = g.QH, gqx = ru(QW, 32), gqy = ru(QH, 8);  // quarter-res launch grid (rounded up)
        const size_t gfy = ru(QH, 5 * (size_t)g.QTY) / 5;                     // q_fused2: 5 pixel rows per thread row
        const int32_t qwp = (int32_t)ru(QW, 64);                               // qc image row pitch (uints)
        const int32_t iQW = (int32_t)QW, iQH = (int32_t)QH;
        if(cenImg)
            launch(P.img, "q_prepi", {gqx, gqy}, {16, 8}, imL, imR, V, oQ, iQW, iQH);
        else
            launch("q_prep", {gqx, gqy}, {16, 8}, bl, br, V, oQ, iQW, iQH);
        if(wiQc) {  // quarter census into its own buffer, read through an image view
            launch("q_census", {gqx, gqy, 2}, {16, 8, 1}, V, oQ, qc, (int32_t)0, qwp, iQW, iQH);
            launch(P.q, "q_fused2i", {gqx, gfy, (size_t)kQS}, {32, (size_t)g.QTY, 1}, imQc, V, oPart, iQW, iQH);
        } else {
            launch("q_census", {gqx, gqy, 2}, {16, 8, 1}, V, oQ, V, oQC, (int32_t)QW, iQW, iQH);
            launch(P.q, "q_fused2", {gqx, gfy, (size_t)kQS}, {32, (size_t)g.QTY, 1}, V, oQC, V, oPart, iQW, iQH);
        }
        launch(P.q, "q_merge", {gqx, gqy}, {32, 8}, V, oPart, hist, V, oWQ, iQW, iQH);
        launch("q_deff", {1}, {1}, hist, deff, (int32_t)g.dMaxEff);
    }
    // cost work-groups: target a full 64-thread Adreno half-wave at any resolution (even when W/4 is not divisible by 32,
    // e.g. 2592x1944 where W/4=164 -> lx=4). Grow along Y first to keep disparity-chunk divergence minimal (lt=2).
    size_t lx = 1;
    for(size_t b : {32, 16, 8, 4, 2, 1})
        if(((size_t)W / 4) % b == 0) {
            lx = b;
            break;
        }
    auto pickDiv = [](size_t dim, size_t maxV) -> size_t {
        for(size_t b : {16, 8, 4, 2, 1})
            if(b <= maxV && dim % b == 0) return b;
        return 1;
    };
    const size_t lyEven = pickDiv((size_t)H, 64 / (2 * lx));
    const size_t ltEven = 2 * pickDiv((size_t)NT / 2, 64 / (2 * lx * lyEven));
    const size_t lyOdd = (4 * lx < 64) ? pickDiv((size_t)H, 64 / (4 * lx)) : 1;
    const int32_t ccmp = (!cpuMode && adreno) ? 1 : 0;   // C_COMPACT: even volume 64 B / px when D_eff <= 64 (GPU-only)
    auto oddCost = [&] {
        if(cenImg)
            launch(P.img, "cost4mpi", {(size_t)kDS / 8, (size_t)W / 4, (size_t)H}, {4, lx, lyOdd}, lp, imMr, Vo, iW, (int32_t)(kDS / 8), (int32_t)1, deff, (int32_t)0);
        else
            launch("cost4m", {(size_t)kDS / 8, (size_t)W / 4, (size_t)H}, {4, lx, lyOdd}, cl_, mr, ml, Vo, iW, (int32_t)(kDS / 8), (int32_t)1, deff, (int32_t)0);
    };
    if(cenImg)
        launch(P.img, "cost4mpi", {(size_t)NT, (size_t)W / 4, (size_t)H}, {ltEven, lx, lyEven}, lp, imMr, C, iW, (int32_t)NT, (int32_t)0, deff, ccmp);
    else
        launch("cost4m", {(size_t)NT, (size_t)W / 4, (size_t)H}, {ltEven, lx, lyEven}, cl_, mr, ml, C, iW, (int32_t)NT, (int32_t)0, deff, ccmp);
    const bool deferOdd = dfa;  // ODD_DEFER: the CPU row pass does not read the odd volume
    if(!deferOdd) oddCost();
    // aggregation DT parameters (AGG_ITERS = 1)
    const double sig0 = kAggSS * std::pow(3.0, 0.5) * 1.0 / std::pow(4.0 - 1.0, 0.5);
    const float k1 = (float)(std::pow(2.0, 0.5) / sig0), k2 = (float)(kAggSS / kAggSR);
    const size_t nod = ceilDiv((size_t)H * (kDS / 8), (size_t)NT * kRG);

    auto agg = [&](bool even_v) {  // edge-aware aggregation of C (V): column passes + forward row pass
        if(deferOdd) oddCost();
        if(even_v) launch("dtv_even16", {(size_t)NT / 2, (size_t)W}, {(size_t)NT / 2, 2 * (size_t)kVG}, C, V, img, iW, iH, k1, k2, deff);
        launch("dtv", {(size_t)kDS / 8, (size_t)W}, {(size_t)kDS / 8, 16}, Vo, Vo, img, iW, iH, k1, k2, (int32_t)(kDS / 8), (int32_t)1);
        launch("dthf", {(size_t)NT, H + nod * kRG}, {(size_t)NT, (size_t)kRG}, V, Vo, img, iW, iH, k1, k2, Je, Jo, deff);
    };
    // backward row DT pass on rows [y0, y0 + hh) (SPLIT_POST halves; exact per row)
    auto dthbRows = [&](int y0, int hh) {
        const size_t nodh = ceilDiv((size_t)hh * (kDS / 8), (size_t)NT * kRG);
        launch(P.wi, "dthb_ir", {(size_t)NT, hh + nodh * kRG}, {(size_t)NT, (size_t)kRG}, imV, imVo, img, iW, (int32_t)hh, k1, k2, Je, Jo, cdisp, Vb, Vb, (int32_t)0,
               (int32_t)(3 * n), deff, (int32_t)y0);
    };
    bool splitDone = false;
    // NL lanes per pixel in the 16-lane wave kernels (NT rounded up to 8 / 16 / 32, see gen_kernels.py)
    const size_t NL = NT <= 8 ? 8 : NT <= 16 ? 16 : 32;
    const size_t pp8 = kWLS / 8, pp16 = kWLS / NL, pp8a = kWLSA8 / 8;

    if(!cpuMode) {
        // wave_sgm: the frame range picks 8 or 16 lanes per pixel ON THE DEVICE (both variants enqueued, the other returns at once)
        const bool fuse = adreno;  // WAVE_FUSE_DT: the vertical DT pass of the even volume runs inside the wave SGM
        auto wave = [&](bool fz) {
            if(adreno) {
                const int32_t cs = ccmp ? 8 : NT;
                const size_t gA8 = ((size_t)W / pp8a + ceilDiv(H, pp8a)) * kWLSA8, gB8 = ceilDiv(H, pp8) * kWLS;
                if(wiC)
                    launch(P.wi, "sgmA_w8i", {gA8}, {(size_t)kWLSA8}, imC, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)fz, deff, pp, cs);
                else
                    launch("sgmA_w8", {gA8}, {(size_t)kWLSA8}, C, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)fz, deff, pp, cs);
                if(D > 64) {
                    const size_t gA = ((size_t)W + H) / pp16 * kWLS;
                    if(wiC16)
                        launch(P.wi, "sgmA_wi", {gA}, {(size_t)kWLS}, imC16, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)fz, deff, pp,
                               (int32_t)(2 * NT));
                    else
                        launch("sgmA_w", {gA}, {(size_t)kWLS}, C, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)fz, deff, pp, (int32_t)(2 * NT));
                }
                if(wiC && wiSv)
                    launch(P.wi, "sgmB_w8i", {gB8}, {(size_t)kWLS}, imC, img, imSv, wLr, cdisp, cdr, sqb, iW, iH, (int32_t)kP1, (int32_t)kP2, deff, pp, lut, cs);
                else
                    launch("sgmB_w8", {gB8}, {(size_t)kWLS}, C, img, wSv, wLr, cdisp, cdr, sqb, iW, iH, (int32_t)kP1, (int32_t)kP2, deff, pp, lut, cs);
                if(D > 64) {
                    const size_t gB = (size_t)H / pp16 * kWLS;
                    if(wiC16)
                        launch(P.wi, "sgmB_wi", {gB}, {(size_t)kWLS}, imC16, img, wSv, wLr, cdisp, cdr, sqb, iW, iH, (int32_t)kP1, (int32_t)kP2, deff, pp, lut, (int32_t)(2 * NT));
                    else
                        launch("sgmB_w", {gB}, {(size_t)kWLS}, C, img, wSv, wLr, cdisp, cdr, sqb, iW, iH, (int32_t)kP1, (int32_t)kP2, deff, pp, lut, (int32_t)(2 * NT));
                }
            } else {  // portable: same disparity limit as the device's lane choice (64 when D_eff <= 64)
                int32_t dl = D;
                auto* dv = static_cast<int32_t*>(map(deff, 4, CL_MAP_READ));
                dl = dv[0] <= 64 ? 64 : D;
                unmap(deff, dv);
                launch("sgmA_w", {(size_t)W + H}, {1}, C, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)0, dl, deff, pp);
                launch("sgmB_w", {(size_t)H}, {1}, C, img, wSv, wLr, cdisp, cdr, sqb, iW, iH, (int32_t)kP1, (int32_t)kP2, dl, deff, pp, lut);
            }
        };
        wave(fuse);
        if(!fuse) launch("dtv_even16", {(size_t)NT / 2, (size_t)W}, {(size_t)NT / 2, 2 * (size_t)kVG}, C, V, img, iW, iH, k1, k2, deff);
        launch("dtv", {(size_t)kDS / 8, (size_t)W}, {(size_t)kDS / 8, 16}, Vo, Vo, img, iW, iH, k1, k2, (int32_t)(kDS / 8), (int32_t)1);
        launch("dth_fb", {(size_t)NT, H + nod * kRG}, {(size_t)NT, (size_t)kRG}, V, Vo, img, iW, iH, cdisp, Vb, Vb, (int32_t)0, (int32_t)(3 * n), deff);
        splitDone = true;
    } else {
        launch("copy_g", {n / 16}, {}, img, imgh);  // the CPU SGM reads the guide from a host buffer
        int deffv = -1;
        // SPLIT_V: vertical paths on the GPU first (the blocking map of Sv waits for them)
        if(adreno) {  // both lane classes enqueued, chosen on the device (no host sync on D_eff here)
            if(wiC)
                launch(P.wi, "sgmA_w8i", {(size_t)W / pp8a * kWLSA8}, {(size_t)kWLSA8}, imC, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)1,
                       deff, pp, (int32_t)NT);
            else
                launch("sgmA_w8", {(size_t)W / pp8a * kWLSA8}, {(size_t)kWLSA8}, C, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)1, deff,
                       pp, (int32_t)NT);
            if(D > 64)
                launch("sgmA_w", {(size_t)W / pp16 * kWLS}, {(size_t)kWLS}, C, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)1, deff, pp,
                       (int32_t)NT);
        } else {  // cpu_sgm: blocking map of D_eff after the coarse level
            auto* dv = static_cast<int32_t*>(map(deff, 4, CL_MAP_READ));
            deffv = dv[0];
            unmap(deff, dv);
            const int dl = deffv / 16 <= 4 ? 64 : D;
            launch("sgmA_w", {(size_t)W}, {1}, C, img, wLd, wSv, wLr, iW, iH, (int32_t)kP1, (int32_t)kP2, V, k1, k2, (int32_t)0, (int32_t)dl, deff, pp);
        }
        // blocking maps: inputs read-only (C, guide, Sv), outputs write-only (disp, dright, band)
        void* vC = map(C, n * D, CL_MAP_READ);
        void* vI = map(imgh, n, CL_MAP_READ);
        void* vD = map(cdisp, 4 * n, CL_MAP_WRITE);
        void* vR = map(cdr, 4 * n, CL_MAP_WRITE);
        void* vS = map(sqb, 24 * n, CL_MAP_WRITE);
        void* vSv = map(wSv, n * D, CL_MAP_READ);
        const bool sp2 = E->splitPost && cdisp2 && wiV;
        // SPLIT_POST: the second half's disparities go to cdisp2 (mapped now: a later blocking map would wait for the GPU)
        void* vB = sp2 ? map(cdisp2, 4 * n, CL_MAP_WRITE) : nullptr;
        if(deffv < 0) {  // D_eff read after the (blocking) maps: no extra round trip
            auto* dv = static_cast<int32_t*>(map(deff, 4, CL_MAP_READ));
            deffv = dv[0];
            unmap(deff, dv);
        }
        const int nv = deffv / 16;
        agg(!adreno);  // the GPU runs the aggregation concurrently (it only reads the mapped inputs)
        check(dynClFlush(q), "clFlush");  // FLUSH: submit the concurrent GPU work now
        double ms;
        auto* cC = static_cast<const uint8_t*>(vC);
        auto* cI = static_cast<const uint8_t*>(vI);
        auto* cSv = static_cast<const uint8_t*>(vSv);
        if(sp2) {
            const int hs = H / 2 / kRG * kRG;  // row parts: multiples of the DT row group (reference SPLIT_POST = 2)
            {
                std::lock_guard<std::mutex> lk(E->cpuMutex);
                E->cpu->sgm4hRows(cC, cI, static_cast<float*>(vD), static_cast<int32_t*>(vR), static_cast<uint8_t*>(vS), nv, cSv, 0, hs);
                ms = E->cpu->lastMs();
                unmap(cdisp, vD);
                dthbRows(0, hs);  // the GPU starts the per-row stage on rows [0, H / 2)
                check(dynClFlush(q), "clFlush");
                E->cpu->sgm4hRows(cC, cI, static_cast<float*>(vB), static_cast<int32_t*>(vR), static_cast<uint8_t*>(vS), nv, cSv, hs, H);
                ms += E->cpu->lastMs();
            }
            unmap(C, vC);
            unmap(imgh, vI);
            unmap(cdr, vR);
            unmap(sqb, vS);
            unmap(wSv, vSv);
            unmap(cdisp2, vB);
            check(dynClEnqueueCopyBuffer(q, cdisp2, cdisp, 4 * (size_t)hs * W, 4 * (size_t)hs * W, 4 * (size_t)(H - hs) * W, 0, nullptr, nullptr), "clEnqueueCopyBuffer");
            dthbRows(hs, H - hs);
            splitDone = true;
        } else {
            {
                std::lock_guard<std::mutex> lk(E->cpuMutex);
                E->cpu->sgm4h(cC, cI, static_cast<float*>(vD), static_cast<int32_t*>(vR), static_cast<uint8_t*>(vS), nv, cSv);
                ms = E->cpu->lastMs();
            }
            unmap(C, vC);
            unmap(imgh, vI);
            unmap(cdisp, vD);
            unmap(cdr, vR);
            unmap(sqb, vS);
            unmap(wSv, vSv);
        }
        std::lock_guard<std::mutex> lk(E->statMu);
        E->cpuFrames++;
        E->cpuMsSum += ms;
    }
    // backward row DT pass -> compact bands (in C), then the fused band WTA
    if(!splitDone) {
        if(wiV)
            launch(P.wi, "dthb_i", {(size_t)NT, H + nod * kRG}, {(size_t)NT, (size_t)kRG}, imV, imVo, img, iW, iH, k1, k2, Je, Jo, cdisp, Vb, Vb, (int32_t)0, (int32_t)(3 * n),
                   deff);
        else
            launch("dthb", {(size_t)NT, H + nod * kRG}, {(size_t)NT, (size_t)kRG}, V, Vo, img, iW, iH, k1, k2, Je, Jo, cdisp, Vb, Vb, (int32_t)0, (int32_t)(3 * n), deff);
    }
    launch(P.bw, "bandwta_cf", {(size_t)W, (size_t)H}, {}, Vb, sqb, Vb, cdisp, href, conf, qb, iW, iH, (int32_t)0, (int32_t)(24 * n), deff);
    launch("halfconf", {(size_t)W, (size_t)H}, {}, href, conf, cdr, nd, qb, iW, iH, img, sp);
    if(wiSp)
        launch(P.wi, "seed_plane_v", {(size_t)W, (size_t)H}, {16, 8}, href, conf, img, href2, nd, qb, iW, iH, imSp);
    else
        launch("seed_plane", {(size_t)W, (size_t)H}, {16, 8}, href, conf, img, href2, nd, qb, iW, iH, sp);
    // PLANE_FILL with 2-ch zeroth-order robust pre-pass (downweights outlier/halo seeds) + 10-ch planar pass (RF_SEQ = 2)
    {
        const float fk1 = (float)(std::pow(2.0, 0.5) / kFillSS), fk2 = (float)(kFillSS / kFillSR);
        const int32_t iQW = g.QW, iQH = g.QH;
        const size_t rfq = (size_t)std::max(g.QW, g.QH);
        launch("rf_q_row_fused", {(size_t)g.QH * 64}, {64}, nd, img, X, seed, iW, iH, iQW, LocalArg{rfq * 8}, LocalArg{rfq * 4}, LocalArg{rfq});
        launch("rf_q_col_robust_fused",
               {(size_t)g.QW * 64},
               {64},
               X,
               nd,
               seed,
               iW,
               iH,
               iQW,
               iQH,
               kRobustFillTau,
               LocalArg{rfq * 8},
               LocalArg{rfq * 4},
               LocalArg{rfq});
        launch("rfrow_m", {ceilDiv(H, 16) * 16, 10}, {16, 10}, nd, XT, img, iW, iH, fk1, fk2, (int32_t)oXT);
        if(H % 16 == 0)  // RFV: 16-row vector loads (the column length must be a multiple of 16)
            launch(P.rf, "rfcol_tv", {ceilDiv(W, 64) * 64, 10}, {64, 1}, XT, X, img, iW, iH, fk1, fk2, (int32_t)oXT);
        else
            launch("rfcol_t", {ceilDiv(W, 64) * 64, 10}, {64, 1}, XT, X, img, iW, iH, fk1, fk2, (int32_t)oXT);
        launch("plane_solve", {(size_t)W, (size_t)H}, {}, X, nd, ex, iW, iH);
    }
    // fill + upsampling + temporal (history ping-pong on this pipeline's GPU)
    const int cur = hk % 2, old = (hk + 1) % 2;
    const bool hasprev = E->cfg.temporal && kTempK > 0 && hvalid;
    launch("fill_up", {(size_t)g.outW, (size_t)g.outH}, {}, href2, conf, nd, hd[cur], hc[cur], qb, ex, iW, iH, seed, hd[old], hc[old], (int32_t)hasprev, fullLBuf, img,
           (int32_t)g.outW, (int32_t)g.outH);
    hk++;
    hvalid = true;
    out.width = g.FW;  // outputs cropped back to the input size
    out.height = g.FH;
    check(clEnqueueReadBuffer(q, deff, CL_FALSE, 0, 4, &deffOut, 0, nullptr, nullptr), "read D_eff");
    out.encoded = enc.enabled && E->dmabuf && !encodeOff && encodeOutputs(hd[cur], hc[cur]);  // blocking when it succeeds
    if(out.encoded) {
        out.disparity.clear();
        out.confidence.clear();
    } else {
        const size_t no = (size_t)g.FW * g.FH;
        out.disparity.resize(no);
        out.confidence.resize(no);
        // the first reads non-blocking, the last blocking (in-order queue: all done on return)
        if(!g.pad) {
            check(clEnqueueReadBuffer(q, hd[cur], CL_FALSE, 0, 4 * no, out.disparity.data(), 0, nullptr, nullptr), "read disparity");
            check(clEnqueueReadBuffer(q, hc[cur], CL_TRUE, 0, 4 * no, out.confidence.data(), 0, nullptr, nullptr), "read confidence");
        } else {  // crop the padded grid's output (rows of FW floats at a pitch of PW)
            const size_t org[3] = {0, 0, 0}, reg[3] = {4 * (size_t)g.FW, (size_t)g.FH, 1};
            check(dynClEnqueueReadBufferRect(q, hd[cur], CL_FALSE, org, org, reg, 4 * W2, 0, 4 * (size_t)g.FW, 0, out.disparity.data(), 0, nullptr, nullptr),
                  "read disparity");
            check(dynClEnqueueReadBufferRect(q, hc[cur], CL_TRUE, org, org, reg, 4 * W2, 0, 4 * (size_t)g.FW, 0, out.confidence.data(), 0, nullptr, nullptr),
                  "read confidence");
        }
    }
    std::lock_guard<std::mutex> lk(E->statMu);
    E->frames++;
    E->lastDeff = deffOut;
    E->zcFrames += zc;
    E->encFrames += out.encoded;
}

// dma-buf import (cl_qcom_dmabuf_host_ptr), zero-copy; nullptr on failure.
cl_mem Pipeline::importDmabuf(const ExternalImage& e, cl_mem_flags flags) {
#if CLASSICAL_HAVE_DMABUF
    if(e.fd < 0 || !e.ptr || !e.bytes) return nullptr;
    cl_mem_dmabuf_host_ptr h;
    std::memset(&h, 0, sizeof h);
    h.ext_host_ptr.allocation_type = CL_MEM_DMABUF_HOST_PTR_QCOM;
    h.ext_host_ptr.host_cache_policy = CL_MEM_HOST_WRITEBACK_QCOM;
    h.dmabuf_filedesc = e.fd;
    h.dmabuf_hostptr = e.ptr;
    cl_int err = 0;
    cl_mem m = clCreateBuffer(ctx, flags | CL_MEM_USE_HOST_PTR | CL_MEM_EXT_HOST_PTR_QCOM, e.bytes, &h, &err);
    if(err != CL_SUCCESS || !m) {
        if(m) clReleaseMemObject(m);
        std::lock_guard<std::mutex> lk(E->statMu);
        E->importFailures++;
        return nullptr;
    }
    return m;
#else
    (void)e;
    (void)flags;
    return nullptr;
#endif
}

// An input image (FW x FH uint8, imported only when it needs no padding): its import (+ R8 view for the image census path), cached when persistent.
Pipeline::Import Pipeline::importInput(const ExternalImage& e) {
    const auto key = std::make_tuple(e.fd, e.ptr, e.bytes);
    if(e.persistent) {
        auto it = persistentImports.find(key);
        if(it != persistentImports.end()) return it->second;
    }
    Import im;
    im.buf = importDmabuf(e, CL_MEM_READ_ONLY);
    if(!im.buf) return im;
    if(e.cpuWritten) {  // CPU writes must reach memory before the GPU reads it: map / unmap cleans the caches
        cl_int err = 0;
        void* p = clEnqueueMapBuffer(q, im.buf, CL_TRUE, CL_MAP_WRITE, 0, e.bytes, 0, nullptr, nullptr, &err);
        if(err == CL_SUCCESS) check(clEnqueueUnmapMemObject(q, im.buf, p, 0, nullptr, nullptr), "clEnqueueUnmapMemObject(import)");
        if(err != CL_SUCCESS) {
            clReleaseMemObject(im.buf);
            return Import{};
        }
    }
    if(!E->g.scaled && cenImg) im.view = image2d(ctx, CL_R, CL_UNSIGNED_INT8, E->g.PW, E->g.PH, im.buf, E->g.PW);  // (unscaled imports: no padding)
    if(e.persistent) {
        persistentImports[key] = im;
        std::lock_guard<std::mutex> lk(E->statMu);
        E->persistentImports++;
    } else {
        frameImports.push_back(im.buf);
        if(im.view) frameImports.push_back(im.view);
    }
    return im;
}

void Pipeline::releaseFrameImports() {
    for(auto it = frameImports.rbegin(); it != frameImports.rend(); ++it) clReleaseMemObject(*it);  // views before their buffers
    frameImports.clear();
}

// GPU encode into the job's dma-buf targets; false (nothing written) if a target cannot be imported.
bool Pipeline::encodeOutputs(cl_mem dsrc, cl_mem csrc) {
    const size_t N = (size_t)E->g.FW * E->g.FH;  // output (input-size) pixels; the sources have rows of PW
    const ExternalImage* tg[3] = {&outD, &outZ, &outC};
    const size_t esz[3] = {2, 2, 1};
    cl_mem dst[3] = {nullptr, nullptr, nullptr};
    bool ok = true;
    for(int k = 0; k < 3 && ok; k++) {
        if(!tg[k]->ptr) continue;  // output not wanted
        ExternalImage e = *tg[k];
        e.bytes = N * esz[k];
        dst[k] = importDmabuf(e, CL_MEM_WRITE_ONLY);
        ok = dst[k] != nullptr;
    }
    if(!ok) {
        for(cl_mem m : dst)
            if(m) clReleaseMemObject(m);
        if(++encodeFailStreak >= 4) encodeOff = true;
        return false;
    }
    encodeFailStreak = 0;
    if(!encTh) {
        encTh = buf(256 * sizeof(float), false);
        check(clEnqueueWriteBuffer(q, encTh, CL_TRUE, 0, 256 * sizeof(float), confThresholds().data(), 0, nullptr, nullptr), "write conf thresholds");
        encZ = buf(65536 * sizeof(uint16_t), false);
    }
    if(dst[1] && enc.depthNum != encZNum) {  // depth16 = trunc(clamp(num / v, 0, 65535)), as the CPU encode
        std::vector<uint16_t> z(65536, 0);
        for(uint32_t v = 1; v < 65536; v++) z[v] = static_cast<uint16_t>(std::min(std::max(enc.depthNum / static_cast<float>(v), 0.f), 65535.f));
        check(clEnqueueWriteBuffer(q, encZ, CL_TRUE, 0, z.size() * sizeof(uint16_t), z.data(), 0, nullptr, nullptr), "write depth table");
        encZNum = enc.depthNum;
    }
    const int32_t thr = std::max(enc.threshold, 0), flags = (dst[0] ? 1 : 0) | (dst[1] ? 2 : 0) | (dst[2] ? 4 : 0);
    cl_mem d0 = dst[0] ? dst[0] : qb, d1 = dst[1] ? dst[1] : qb, d2 = dst[2] ? dst[2] : qb;  // unused targets are never written
    launch(P.enc, "encode_out", {(size_t)E->g.FW, (size_t)E->g.FH}, {}, dsrc, csrc, thr, encTh, encZ, flags, d0, d1, d2, (int32_t)E->g.outW);
    for(int k = 0; k < 3; k++) {
        if(!dst[k]) continue;
        // map / unmap after the kernel: cache maintenance so the CPU (XLink, consumers) sees the GPU's writes
        void* p = map(dst[k], N * esz[k], CL_MAP_READ);
        unmap(dst[k], p);
    }
    check(clFinish(q), "clFinish(encode)");
    for(cl_mem m : dst)
        if(m) clReleaseMemObject(m);
    return true;
}

std::vector<std::string> prebuiltCacheDirs() {
    std::vector<std::string> dirs;
    if(const char* env = std::getenv("DEPTHAI_GPUSTEREO_PREBUILT_CACHE_DIR"); env && *env) {
        dirs.emplace_back(env);
    }
    dirs.emplace_back("/usr/share/depthai/gpustereo");
    dirs.emplace_back("/vendor/share/depthai/gpustereo");
    return dirs;
}

std::mutex& diskCacheMutex() {
    static std::mutex mu;
    return mu;
}

using BinPtr = std::shared_ptr<const std::vector<unsigned char>>;

struct SharedBinCache {
    static constexpr size_t kMaxEntries = 64;
    std::map<std::string, BinPtr> map;
    std::list<std::string> order;

    BinPtr find(const std::string& key) const {
        auto it = map.find(key);
        return it == map.end() ? nullptr : it->second;
    }

    void put(const std::string& key, BinPtr bin) {
        if(!bin || bin->empty()) return;
        auto it = map.find(key);
        if(it != map.end()) {
            it->second = std::move(bin);
            return;
        }
        if(order.size() >= kMaxEntries) {
            map.erase(order.front());
            order.pop_front();
        }
        order.push_back(key);
        map.emplace(key, std::move(bin));
    }
};

SharedBinCache& sharedBinCache() {
    static SharedBinCache cache;
    return cache;
}

std::set<std::string>& prunedCacheDirs() {
    static std::set<std::string> dirs;
    return dirs;
}

std::string ClassicalStereo::Impl::kernelCacheKey(const std::string& src, std::string& drvDirName, std::string& fileName) const {
    const std::string opts = ClassicalStereo::buildOptions(dev);
    const std::string devKey = deviceString(dev, CL_DEVICE_NAME) + "|" + deviceString(dev, CL_DEVICE_VERSION) + "|" + deviceString(dev, CL_DRIVER_VERSION);
    const uint64_t drvHash = fnv1a(devKey);
    const uint64_t srcHash = fnv1a(std::string("\0opts:", 6) + opts, fnv1a(src));
    char drvBuf[32], fileBuf[64];
    std::snprintf(drvBuf, sizeof drvBuf, "drv_%016llx", (unsigned long long)drvHash);
    std::snprintf(fileBuf, sizeof fileBuf, "classical_%016llx.bin", (unsigned long long)srcHash);
    drvDirName = drvBuf;
    fileName = fileBuf;
    return drvDirName + "/" + fileName;
}

bool ClassicalStereo::Impl::hasCachedBinary(const std::string& drvDirName, const std::string& fileName) const {
    const std::string memKey = drvDirName + "/" + fileName;
    if(sharedBinCache().find(memKey)) return true;
    std::error_code ec;
    if(!cfg.kernelCacheDir.empty()) {
        if(std::filesystem::is_regular_file(std::filesystem::path(cfg.kernelCacheDir) / drvDirName / fileName, ec)) return true;
    }
    for(const auto& dir : prebuiltCacheDirs()) {
        ec.clear();
        if(std::filesystem::is_regular_file(std::filesystem::path(dir) / drvDirName / fileName, ec)) return true;
    }
    return false;
}

// ------------------------------------------------------------------------------------------------
cl_program ClassicalStereo::Impl::buildProgram(cl_context ctx, const std::string& src) {
    const std::string opts = ClassicalStereo::buildOptions(dev);
    std::string drvDirName, fileName;
    const std::string memKey = kernelCacheKey(src, drvDirName, fileName);

    auto createFromBinary = [&](const std::vector<unsigned char>& bin) -> cl_program {
        if(bin.empty()) return nullptr;
        const unsigned char* bp = bin.data();
        size_t bs = bin.size();
        cl_int st = 0, err = 0;
        cl_program p = clCreateProgramWithBinary(ctx, 1, &dev, &bs, &bp, &st, &err);
        if(p && err == CL_SUCCESS && st == CL_SUCCESS && clBuildProgram(p, 1, &dev, opts.c_str(), nullptr, nullptr) == CL_SUCCESS) return p;
        if(p) clReleaseProgram(p);
        return nullptr;
    };

    auto tryLoadFile = [&](const std::filesystem::path& path) -> cl_program {
        std::ifstream f(path, std::ios::binary);
        if(!f) return nullptr;
        auto bin = std::make_shared<std::vector<unsigned char>>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if(cl_program p = createFromBinary(*bin)) {
            sharedBinCache().put(memKey, std::move(bin));
            return p;
        }
        return nullptr;
    };

    BinPtr memBin;
    {
        std::lock_guard<std::mutex> cacheLock(diskCacheMutex());
        memBin = sharedBinCache().find(memKey);
    }
    if(memBin) {
        if(cl_program p = createFromBinary(*memBin)) return p;
    }

    std::lock_guard<std::mutex> cacheLock(diskCacheMutex());
    if(auto raced = sharedBinCache().find(memKey); raced && raced != memBin) {
        if(cl_program p = createFromBinary(*raced)) return p;
    }

    std::filesystem::path cacheDir;
    std::filesystem::path cacheFile;
    if(!cfg.kernelCacheDir.empty()) {
        cacheDir = std::filesystem::path(cfg.kernelCacheDir) / drvDirName;
        cacheFile = cacheDir / fileName;
        if(cl_program p = tryLoadFile(cacheFile)) return p;
    }

    for(const auto& dir : prebuiltCacheDirs()) {
        if(cl_program p = tryLoadFile(std::filesystem::path(dir) / drvDirName / fileName)) return p;
    }

    cl_int err = 0;
    const char* s = src.c_str();
    size_t len = src.size();
    cl_program prog = clCreateProgramWithSource(ctx, 1, &s, &len, &err);
    check(err, "clCreateProgramWithSource");
    if(clBuildProgram(prog, 1, &dev, opts.c_str(), nullptr, nullptr) != CL_SUCCESS) {
        size_t sz = 0;
        clGetProgramBuildInfo(prog, dev, CL_PROGRAM_BUILD_LOG, 0, nullptr, &sz);
        std::string log(sz, '\0');
        clGetProgramBuildInfo(prog, dev, CL_PROGRAM_BUILD_LOG, sz, &log[0], nullptr);
        clReleaseProgram(prog);
        throw std::runtime_error("ClassicalStereo: OpenCL build failed:\n" + log);
    }

    size_t bs = 0;
    if(dynClGetProgramInfo(prog, CL_PROGRAM_BINARY_SIZES, sizeof bs, &bs, nullptr) == CL_SUCCESS && bs) {
        auto bin = std::make_shared<std::vector<unsigned char>>(bs);
        unsigned char* bp = bin->data();
        if(dynClGetProgramInfo(prog, CL_PROGRAM_BINARIES, sizeof bp, &bp, nullptr) == CL_SUCCESS) {
            if(!cacheFile.empty()) {
                std::error_code ec;
                std::filesystem::create_directories(cacheDir, ec);
                if(!ec) {
                    if(prunedCacheDirs().insert(cfg.kernelCacheDir + "|" + drvDirName).second) {
                        for(const auto& entry : std::filesystem::directory_iterator(cfg.kernelCacheDir, ec)) {
                            if(ec) break;
                            const auto nm = entry.path().filename().string();
                            if(entry.is_directory(ec) && nm.rfind("drv_", 0) == 0 && nm != drvDirName) {
                                std::error_code rmEc;
                                std::filesystem::remove_all(entry.path(), rmEc);
                            } else if(entry.is_regular_file(ec) && nm.rfind("classical_", 0) == 0) {
                                std::error_code rmEc;
                                std::filesystem::remove(entry.path(), rmEc);
                            }
                        }
                    }
                    const std::string tmp =
                        cacheFile.string() + ".tmp" + std::to_string((unsigned long long)std::hash<std::thread::id>()(std::this_thread::get_id()));
                    std::ofstream o(tmp, std::ios::binary);
                    o.write(reinterpret_cast<const char*>(bin->data()), (std::streamsize)bin->size());
                    o.close();
                    if(o)
                        std::rename(tmp.c_str(), cacheFile.c_str());
                    else
                        std::remove(tmp.c_str());
                }
            }
            sharedBinCache().put(memKey, std::move(bin));
        }
    }
    return prog;
}

Programs ClassicalStereo::Impl::buildPrograms(cl_context c) {
    Programs p;
    try {
        p.main = buildProgram(c, programSource(cfg, g, "main"));
        p.bw = buildProgram(c, programSource(cfg, g, "bw"));  // fused band WTA
        p.q = buildProgram(c, programSource(cfg, g, "q"));    // coarse level in disparity slices
        p.rf = buildProgram(c, programSource(cfg, g, "rf"));  // fill column pass with 16-row vector loads
        if(adrenoName) {  // image-object programs (the reference builds them on the Adreno only)
            p.wi = buildProgram(c, programSource(cfg, g, "wi"));
            p.img = buildProgram(c, programSource(cfg, g, "img"));
        } else if(std::getenv("CLASSICAL_DEBUG_FORCEIMG")) {  // diagnostics: the census image path on other devices
            p.img = buildProgram(c, programSource(cfg, g, "img"));
        }
        p.enc = buildProgram(c, kEncodeSource);
    } catch(...) {
        p.release();
        throw;
    }
    return p;
}

static std::tuple<Mode, int, int, int, int, int> programKey(const Config& cfg, const Geometry& g) {
    return std::make_tuple(cfg.mode, g.cell, g.BLR, g.D, g.QTY, g.NT);
}

struct PrewarmedPrograms::State {
    cl_context ctx = nullptr;
    cl_device_id dev = nullptr;
    std::tuple<Mode, int, int, int, int, int> key{};
    Programs progs;
    ~State() {
        progs.release();
    }
};

PrewarmedPrograms::PrewarmedPrograms() = default;
PrewarmedPrograms::~PrewarmedPrograms() = default;
PrewarmedPrograms::PrewarmedPrograms(PrewarmedPrograms&&) noexcept = default;
PrewarmedPrograms& PrewarmedPrograms::operator=(PrewarmedPrograms&&) noexcept = default;

PrewarmedPrograms ClassicalStereo::prewarmPrograms(cl_context ctx, cl_device_id dev, const Config& cfg) {
    Impl I;
    I.cfg = cfg;
    I.ctx = ctx;
    I.dev = dev;
    cl_ulong gm = 0;
    if(clGetDeviceInfo(dev, CL_DEVICE_GLOBAL_MEM_SIZE, sizeof gm, &gm, nullptr) == CL_SUCCESS) I.budget = (size_t)gm / 10 * 8;
    I.g = geometryFor(cfg, I.budget);
    I.adrenoName = deviceString(dev, CL_DEVICE_NAME).find("Adreno") != std::string::npos;
    PrewarmedPrograms out;
    out.state = std::make_unique<PrewarmedPrograms::State>();
    out.state->ctx = ctx;
    out.state->dev = dev;
    out.state->key = programKey(cfg, I.g);
    out.state->progs = I.buildPrograms(ctx);
    return out;
}

bool ClassicalStereo::isCacheWarm(cl_device_id dev, const Config& cfg) {
    Impl I;
    I.cfg = cfg;
    I.ctx = nullptr;
    I.dev = dev;
    cl_ulong gm = 0;
    if(clGetDeviceInfo(dev, CL_DEVICE_GLOBAL_MEM_SIZE, sizeof gm, &gm, nullptr) == CL_SUCCESS) I.budget = (size_t)gm / 10 * 8;
    I.g = geometryFor(cfg, I.budget);
    I.adrenoName = deviceString(dev, CL_DEVICE_NAME).find("Adreno") != std::string::npos;

    std::vector<const char*> names = {"main", "bw", "q", "rf"};
    if(I.adrenoName) {
        names.push_back("wi");
        names.push_back("img");
    } else if(std::getenv("CLASSICAL_DEBUG_FORCEIMG")) {
        names.push_back("img");
    }
    std::lock_guard<std::mutex> cacheLock(diskCacheMutex());
    for(const char* name : names) {
        std::string drvDirName, fileName;
        I.kernelCacheKey(programSource(cfg, I.g, name), drvDirName, fileName);
        if(!I.hasCachedBinary(drvDirName, fileName)) return false;
    }
    std::string drvDirName, fileName;
    I.kernelCacheKey(kEncodeSource, drvDirName, fileName);
    return I.hasCachedBinary(drvDirName, fileName);
}

bool ClassicalStereo::warmupCache(cl_context ctx, cl_device_id dev, const Config& cfg, const std::atomic<bool>* cancel) {
    if(cancel && cancel->load(std::memory_order_acquire)) return false;
    if(isCacheWarm(dev, cfg)) return false;

    Impl I;
    I.cfg = cfg;
    I.ctx = ctx;
    I.dev = dev;
    cl_ulong gm = 0;
    if(clGetDeviceInfo(dev, CL_DEVICE_GLOBAL_MEM_SIZE, sizeof gm, &gm, nullptr) == CL_SUCCESS) I.budget = (size_t)gm / 10 * 8;
    I.g = geometryFor(cfg, I.budget);
    I.adrenoName = deviceString(dev, CL_DEVICE_NAME).find("Adreno") != std::string::npos;

    std::vector<const char*> names = {"main", "bw", "q", "rf"};
    if(I.adrenoName) {
        names.push_back("wi");
        names.push_back("img");
    } else if(std::getenv("CLASSICAL_DEBUG_FORCEIMG")) {
        names.push_back("img");
    }
    for(const char* name : names) {
        if(cancel && cancel->load(std::memory_order_acquire)) return false;
        cl_program p = I.buildProgram(ctx, programSource(cfg, I.g, name));
        if(p) clReleaseProgram(p);
    }
    if(cancel && cancel->load(std::memory_order_acquire)) return false;
    cl_program enc = I.buildProgram(ctx, kEncodeSource);
    if(enc) clReleaseProgram(enc);
    return true;
}

ClassicalStereo::ClassicalStereo(cl_context ctx, cl_device_id dev, const Config& cfg, PrewarmedPrograms* prewarmed) : cfg_(cfg), impl_(new Impl) {
    Impl& I = *impl_;
    I.cfg = cfg;
    I.ctx = ctx;
    I.dev = dev;
    if(cfg_.framesInFlight <= 0) cfg_.framesInFlight = cfg.mode == Mode::GPU_CPU ? 3 : 2;  // STREAM_DEPTH 3 (live) / WAVE_DEPTH 2
    I.requestedFif = cfg_.framesInFlight;
    I.cfg.framesInFlight = cfg_.framesInFlight;
    {
        cl_ulong ma = 0, gm = 0;
        if(clGetDeviceInfo(dev, CL_DEVICE_MAX_MEM_ALLOC_SIZE, sizeof ma, &ma, nullptr) == CL_SUCCESS) I.maxAlloc = (size_t)ma;
        if(clGetDeviceInfo(dev, CL_DEVICE_GLOBAL_MEM_SIZE, sizeof gm, &gm, nullptr) == CL_SUCCESS) I.globalMem = (size_t)gm;
        I.budget = I.globalMem / 10 * 8;  // DEV_MEM: 80 % of the global memory for the pipelines
    }
    I.g = geometryFor(cfg, I.budget);
    I.adrenoName = deviceString(dev, CL_DEVICE_NAME).find("Adreno") != std::string::npos;
    const std::string ext = deviceString(dev, CL_DEVICE_EXTENSIONS);
    I.qcomExt = ext.find("cl_qcom_subgroup_shuffle") != std::string::npos;
    I.dmabuf = CLASSICAL_HAVE_DMABUF && ext.find("cl_qcom_dmabuf_host_ptr") != std::string::npos && ext.find("cl_qcom_ext_host_ptr") != std::string::npos;
    // SPLIT_POST (reference default 2 parts): needs the qcom wave path and the image views (dthb_ir)
    I.splitPost = cfg.mode == Mode::GPU_CPU && I.qcomExt && I.adrenoName;
    if(prewarmed && prewarmed->state && prewarmed->state->ctx == ctx && prewarmed->state->dev == dev && prewarmed->state->key == programKey(cfg, I.g)) {
        I.progs = prewarmed->state->progs;
        prewarmed->state->progs = Programs{};
        prewarmed->state.reset();
        I.prewarmUsed = true;
    } else {
        if(prewarmed) prewarmed->state.reset();
        I.progs = I.buildPrograms(ctx);
    }
    if(cfg.mode == Mode::GPU_CPU) I.cpu.reset(new CpuSgm(I.g.W, I.g.H, I.g.D, kP1, kP2, cfg.cpuThreads, I.splitPost));
    // frames in flight: as many pipelines (up to the requested number) as fit the memory budget, at least one
    I.pipes.emplace_back(new Pipeline(&I, 0));
    I.pipeBytes = I.pipes[0]->bytes;
    if(I.budget && I.pipeBytes > I.budget)
        throw std::runtime_error("ClassicalStereo: one pipeline at " + std::to_string(cfg.width) + "x" + std::to_string(cfg.height) + " needs " +
                                 std::to_string(I.pipeBytes >> 20) + " MiB of device memory, more than the budget of " + std::to_string(I.budget >> 20) +
                                 " MiB (80 % of CL_DEVICE_GLOBAL_MEM_SIZE " + std::to_string(I.globalMem >> 20) + " MiB)");
    if(I.budget && I.pipeBytes) cfg_.framesInFlight = std::max(1, std::min(cfg_.framesInFlight, (int)(I.budget / I.pipeBytes)));
    I.cfg.framesInFlight = cfg_.framesInFlight;
    for(int i = 1; i < cfg_.framesInFlight; i++) I.pipes.emplace_back(new Pipeline(&I, i));
    // qcom shuffle path compiled? (wave_flag)
    Pipeline& p = *I.pipes[0];
    cl_int err = 0;
    cl_mem fl = clCreateBuffer(ctx, CL_MEM_READ_WRITE, 4, nullptr, &err);
    check(err, "clCreateBuffer(flag)");
    int32_t f = 0;
    try {
        p.launch("wave_flag", {1}, {}, fl);
        check(clEnqueueReadBuffer(p.q, fl, CL_TRUE, 0, 4, &f, 0, nullptr, nullptr), "read wave_flag");
    } catch(...) {
        clReleaseMemObject(fl);
        throw;
    }
    clReleaseMemObject(fl);
    I.adreno = f != 0;
}

ClassicalStereo::~ClassicalStereo() {
    if(!impl_) return;
    impl_->pipes.clear();
    impl_->progs.release();
}

bool ClassicalStereo::submit(const uint8_t* left, const uint8_t* right, float fx, float baselineMm, uint64_t userTag) {
    Impl& I = *impl_;
    if((int)I.order.size() >= cfg_.framesInFlight) return false;
    const int pi = (int)(I.submitted % (uint64_t)cfg_.framesInFlight);
    Pipeline& p = *I.pipes[pi];
    {
        std::lock_guard<std::mutex> lk(p.mu);
        if(p.state != Pipeline::IDLE) throw std::logic_error("ClassicalStereo: pipeline busy (unconsumed result)");
        p.extIn = false;
        p.enc = EncodeParams{};
        padInput(I.g, left, p.inL.data());
        padInput(I.g, right, p.inR.data());
        p.fx = fx;
        p.bmm = baselineMm;
        p.tag = userTag;
        p.t0 = std::chrono::steady_clock::now();
        p.err = nullptr;
        p.state = Pipeline::QUEUED;
    }
    p.cv.notify_all();
    I.order.push_back(pi);
    I.submitted++;
    return true;
}

bool ClassicalStereo::submit(const FrameInput& in) {
    Impl& I = *impl_;
    if((int)I.order.size() >= cfg_.framesInFlight) return false;
    const int pi = (int)(I.submitted % (uint64_t)cfg_.framesInFlight);
    Pipeline& p = *I.pipes[pi];
    {
        std::lock_guard<std::mutex> lk(p.mu);
        if(p.state != Pipeline::IDLE) throw std::logic_error("ClassicalStereo: pipeline busy (unconsumed result)");
        const bool ext = in.left == nullptr || in.right == nullptr;
        if(ext && (!in.extLeft.ptr || !in.extRight.ptr)) throw std::invalid_argument("ClassicalStereo::submit: no input images");
        const bool stridedL = in.leftStride != 0 && in.leftStride != (size_t)I.g.FW;
        const bool stridedR = in.rightStride != 0 && in.rightStride != (size_t)I.g.FW;
        p.extIn = ext && !I.g.pad && !stridedL && !stridedR;  // zero-copy only when the input needs no padding or row packing
        if(p.extIn) {
            p.extL = in.extLeft;
            p.extR = in.extRight;
            p.extL.bytes = p.extR.bytes = p.inL.size();
        } else {  // host copies (padded / row-packed); dma-buf inputs that need padding are read through their CPU mapping
            padInput(I.g, ext ? static_cast<const uint8_t*>(in.extLeft.ptr) : in.left, p.inL.data(), stridedL ? in.leftStride : 0);
            padInput(I.g, ext ? static_cast<const uint8_t*>(in.extRight.ptr) : in.right, p.inR.data(), stridedR ? in.rightStride : 0);
        }
        p.enc = in.encode;
        p.outD = in.outDisparity;
        p.outZ = in.outDepth;
        p.outC = in.outConfidence;
        p.fx = in.fx;
        p.bmm = in.baselineMm;
        p.tag = in.userTag;
        p.t0 = std::chrono::steady_clock::now();
        p.err = nullptr;
        p.state = Pipeline::QUEUED;
    }
    p.cv.notify_all();
    I.order.push_back(pi);
    I.submitted++;
    return true;
}

bool ClassicalStereo::dmabufImport() const { return impl_->dmabuf; }

static bool takeResult(ClassicalStereo::Impl& I, bool block, Result& out) {
    if(I.order.empty()) return false;
    Pipeline& p = *I.pipes[I.order.front()];
    std::unique_lock<std::mutex> lk(p.mu);
    if(block)
        p.cv.wait(lk, [&] { return p.state == Pipeline::DONE; });
    else if(p.state != Pipeline::DONE)
        return false;
    I.order.pop_front();
    p.state = Pipeline::IDLE;
    if(p.err) {
        std::exception_ptr e = p.err;
        p.err = nullptr;
        std::rethrow_exception(e);
    }
    std::swap(out.disparity, p.res.disparity);
    std::swap(out.confidence, p.res.confidence);
    out.width = p.res.width;
    out.height = p.res.height;
    out.userTag = p.res.userTag;
    out.fx = p.res.fx;
    out.baselineMm = p.res.baselineMm;
    out.latencyMs = p.res.latencyMs;
    out.encoded = p.res.encoded;
    out.zeroCopyInput = p.res.zeroCopyInput;
    return true;
}

bool ClassicalStereo::poll(Result& out) { return takeResult(*impl_, false, out); }
bool ClassicalStereo::wait(Result& out) { return takeResult(*impl_, true, out); }
std::optional<Result> ClassicalStereo::poll() {
    Result r;
    if(!poll(r)) return std::nullopt;
    return r;
}
std::optional<Result> ClassicalStereo::wait() {
    Result r;
    if(!wait(r)) return std::nullopt;
    return r;
}

Result ClassicalStereo::process(const uint8_t* left, const uint8_t* right, float fx, float baselineMm) {
    Impl& I = *impl_;
    if(!I.order.empty()) throw std::logic_error("ClassicalStereo::process: frames pending (wait() for them first)");
    Pipeline& p = *I.pipes[0];
    p.extIn = false;
    p.enc = EncodeParams{};
    Result r;
    auto t0 = std::chrono::steady_clock::now();
    if(I.g.pad) {  // padded copies (edge replicated)
        padInput(I.g, left, p.inL.data());
        padInput(I.g, right, p.inR.data());
        left = p.inL.data();
        right = p.inR.data();
    }
    p.run(left, right, r);
    r.latencyMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    r.fx = fx;
    r.baselineMm = baselineMm;
    return r;
}

void ClassicalStereo::reset() {
    Impl& I = *impl_;
    for(int pi : I.order) {
        Pipeline& p = *I.pipes[pi];
        std::unique_lock<std::mutex> lk(p.mu);
        p.cv.wait(lk, [&] { return p.state == Pipeline::DONE; });
    }
    for(auto& p : I.pipes) p->hvalid = false;
}

int ClassicalStereo::pending() const { return (int)impl_->order.size(); }
int ClassicalStereo::framesInFlight() const { return cfg_.framesInFlight; }
size_t ClassicalStereo::pipelineBytes() const { return impl_->pipeBytes; }
size_t ClassicalStereo::memoryBudget() const { return impl_->budget; }
int ClassicalStereo::requestedFramesInFlight() const { return impl_->requestedFif; }
std::string ClassicalStereo::geometryInfo() const {
    const Geometry& g = impl_->g;
    char b[256];
    const int dInput = g.scaled ? (int)std::nearbyint((double)g.dMaxEff * (double)g.FW / (double)g.W) : g.dMaxEff * g.cell;
    const std::string effTag = g.dMaxEff < g.D ? (" [eff<=" + std::to_string(g.dMaxEff) + "]") : std::string();
    if(g.scaled)
        std::snprintf(b, sizeof b, "input %dx%d, grid %dx%d (cell %d, stereo %dx%d, capped-grid), D %d%s grid px (%d input px), coarse %dx%d", g.FW, g.FH, g.W,
                      g.H, g.cell, g.PW, g.PH, g.D, effTag.c_str(), dInput, g.QW, g.QH);
    else
        std::snprintf(b, sizeof b, "input %dx%d, grid %dx%d (cell %d, padded input %dx%d%s), D %d%s grid px (%d input px), coarse %dx%d", g.FW, g.FH, g.W, g.H,
                      g.cell, g.PW, g.PH, g.pad ? ", edge-replicated" : "", g.D, effTag.c_str(), dInput, g.QW, g.QH);
    std::string s = b;
    if(!impl_->pipes.empty()) {
        const Pipeline& p = *impl_->pipes[0];
        s += std::string(", image paths: census ") + (p.cenImg ? "on" : "off") + ", C " + (p.wiC ? "on" : "off") + ", Sv " + (p.wiSv ? "on" : "off") + ", C16 " +
             (p.wiC16 ? "on" : "off") + ", V " + (p.wiV ? "on" : "off") + ", seed plane " + (p.wiSp ? "on" : "off") + ", coarse " + (p.wiQc ? "on" : "off");
    }
    return s;
}
bool ClassicalStereo::adrenoWavePath() const { return impl_->adreno; }
bool ClassicalStereo::prewarmUsed() const {
    return impl_->prewarmUsed;
}
Stats ClassicalStereo::stats() const {
    std::lock_guard<std::mutex> lk(impl_->statMu);
    Stats s;
    s.frames = impl_->frames;
    s.cpuSgmMsAvg = impl_->cpuFrames ? impl_->cpuMsSum / impl_->cpuFrames : 0.0;
    s.lastDeff = impl_->lastDeff;
    s.zeroCopyFrames = impl_->zcFrames;
    s.gpuEncodedFrames = impl_->encFrames;
    s.persistentImports = impl_->persistentImports;
    s.importFailures = impl_->importFailures;
    return s;
}

}  // namespace classical
