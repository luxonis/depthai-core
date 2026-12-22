// CPU stage (NEON): port of sgm4h / sgm4h_rows / hjob_impl from the reference method_native.c
// (stereo-autoresearch deploy-v2.9). Semantics (bit-exact with the GPU int kernels):
//   costs c = C >> 1, P2 adapted by the guide gradient (p2lut), path values 0..256 held as a
//   saturated register (L) + wrapped store (Ls) + (c, m - mp) for the exact sum (see step()),
//   S = Lrl + 2 Sv + Llr, WTA = first d with S == min, right-view running argmin, band
//   sqb[i][k] = sat((S(8 c0 + k) + 2) >> 2), c0 = (d - FR) >> 3, k < 24.
// Active reference options only: Lr = NULL (SPLIT_H 0), glut = NULL (SGMF_DEV 0), MGM 0, GSGM 0.
// Differences from the reference: W, H, D are runtime values (the reference hardcodes 640x400x128);
// the debug counters (nslow, flagdiv) are dropped; uninitialised band-window padding is zeroed.
#include "classical_native.h"

#include <pthread.h>
#include <sched.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <stdexcept>

#include "neon_compat.h"

namespace classical {

namespace {

constexpr int kDMax = 128;
constexpr int kNVMax = kDMax / 16;
constexpr int kFR = 5;

struct Rows {
    int W, H, D, P1;
    const uint8_t* p2lut;
    const uint8_t *C, *img, *Sv;
    float* disp;
    int32_t* dr;
    uint8_t* sqb;
};

inline uint8_t pen(const uint8_t* p2lut, int I, int lastI) {
    int a = I - lastI;
    return p2lut[a < 0 ? -a : a];
}

/* Exact scalar step for the rare case mp + p2 >= 255 with a true 256 in the previous step. */
uint8_t step_slow(uint8x16_t L[kNVMax], uint8x16_t Lst[kNVMax], uint8x16_t cc[kNVMax], uint8x16_t dl[kNVMax], const uint8_t* cp, int p2, int mp,
                  int nv, int P1v) {
    uint8_t ls[kDMax], lw[kDMax], cv[kDMax];
    int lt[kDMax + 2], nd_ = 16 * nv;
    for(int k = 0; k < nv; k++) {
        vst1q_u8(ls + 16 * k, L[k]);
        vst1q_u8(lw + 16 * k, Lst[k]);
        vst1q_u8(cv + 16 * k, cc[k]);
    }
    lt[0] = lt[nd_ + 1] = 0x3fffffff;
    for(int d = 0; d < nd_; d++) lt[d + 1] = ls[d] + (lw[d] < cv[d]); /* true previous value */
    uint8_t nl[kDMax], nw[kDMax], nc[kDMax], ndl[kDMax], mn = 255;
    for(int d = 0; d < nd_; d++) {
        int m = lt[d + 1], nb = (lt[d] < lt[d + 2] ? lt[d] : lt[d + 2]) + P1v;
        if(nb < m) m = nb;
        if(mp + p2 < m) m = mp + p2;
        int c = cp[d] >> 1, v = c + m - mp;
        nl[d] = v > 255 ? 255 : v;
        nw[d] = (uint8_t)v;
        nc[d] = c;
        ndl[d] = (uint8_t)(m - mp);
        if(nl[d] < mn) mn = nl[d];
    }
    for(int k = 0; k < nv; k++) {
        L[k] = vld1q_u8(nl + 16 * k);
        Lst[k] = vld1q_u8(nw + 16 * k);
        cc[k] = vld1q_u8(nc + 16 * k);
        dl[k] = vld1q_u8(ndl + 16 * k);
    }
    return mn;
}

template <int NV>
inline __attribute__((always_inline)) uint8_t step(
    uint8x16_t L[kNVMax], uint8x16_t Lst[kNVMax], uint8x16_t cc[kNVMax], uint8x16_t dl[kNVMax], const uint8_t* cp, uint8_t p2, uint8_t mp, int P1v) {
    const uint8x16_t ff = vdupq_n_u8(255), vP1 = vdupq_n_u8((uint8_t)P1v), vmp = vdupq_n_u8(mp);
    const uint8x16_t lim = vqaddq_u8(vmp, vdupq_n_u8(p2));
    if(mp + p2 >= 255) { /* a saturated 256 of the previous step could now matter */
        uint8x16_t o = vdupq_n_u8(0);
        for(int k = 0; k < NV; k++) o = vorrq_u8(o, vcltq_u8(Lst[k], cc[k]));
        if(vmaxvq_u8(o)) return step_slow(L, Lst, cc, dl, cp, p2, mp, NV, P1v);
    }
    uint8x16_t old[kNVMax], mn = ff;
    for(int k = 0; k < NV; k++) old[k] = L[k];
    for(int k = 0; k < NV; k++) {
        uint8x16_t prev = k ? old[k - 1] : ff, next = k < NV - 1 ? old[k + 1] : ff;
        uint8x16_t lm = vextq_u8(prev, old[k], 15), lp = vextq_u8(old[k], next, 1);
        uint8x16_t m = vminq_u8(vminq_u8(old[k], vqaddq_u8(vminq_u8(lm, lp), vP1)), lim);
        uint8x16_t c = vshrq_n_u8(vld1q_u8(cp + 16 * k), 1);
        uint8x16_t d = vsubq_u8(m, vmp);
        cc[k] = c;
        dl[k] = d;
        L[k] = vqaddq_u8(c, d);
        Lst[k] = vaddq_u8(c, d);
        mn = vminq_u8(mn, L[k]);
    }
    return vminvq_u8(mn);
}

template <int NV>
inline __attribute__((always_inline)) uint8_t init(uint8x16_t L[kNVMax], uint8x16_t Lst[kNVMax], uint8x16_t cc[kNVMax], uint8x16_t dl[kNVMax], const uint8_t* cp) {
    uint8x16_t mn = vdupq_n_u8(255);
    for(int k = 0; k < NV; k++) {
        L[k] = Lst[k] = cc[k] = vshrq_n_u8(vld1q_u8(cp + 16 * k), 1);
        dl[k] = vdupq_n_u8(0);
        mn = vminq_u8(mn, L[k]);
    }
    return vminvq_u8(mn);
}

/* row y: L->R path into the thread-local row buffer Lr, R->L path fused with S, WTA, right-view
   running argmin and the band output (hjob_impl with gLr = 0, glut = 0) */
template <int NV>
void hjob(const Rows& R, int y, uint8_t* Lr) {
    const int W = R.W, D = R.D, P1v = R.P1;
    uint8x16_t L[kNVMax], Ls[kNVMax], cc[kNVMax], dl[kNVMax];
    const uint8_t *C = R.C, *img = R.img, *Sv = R.Sv;
    const size_t r = (size_t)y * W;
    uint8_t mp = init<NV>(L, Ls, cc, dl, C + r * D);
    for(int k = 0; k < NV; k++) vst1q_u8(Lr + 16 * k, Ls[k]);
    for(int x = 1; x < W; x++) {
        mp = step<NV>(L, Ls, cc, dl, C + (r + x) * D, pen(R.p2lut, img[r + x], img[r + x - 1]), mp, P1v);
        for(int k = 0; k < NV; k++) vst1q_u8(Lr + (size_t)x * D + 16 * k, Ls[k]);
    }
    /* right-view running argmin: lane d holds min over d' >= d of S(x + d' - d, d') and the x at
       which that candidate entered (its d' = entry x - current x) */
    uint16x8_t MS[2 * kNVMax], MX[2 * kNVMax];
    for(int k = 0; k < 2 * NV; k++) {
        MS[k] = vdupq_n_u16(0xffff);
        MX[k] = vdupq_n_u16(0);
    }
    uint16_t tmp[16 + kDMax + 16] __attribute__((aligned(16)));
    for(int k = 0; k < 16; k++) tmp[k] = 0; /* (reference: uninitialised; only read for unused band entries e < 0) */
    for(int k = 16 + 16 * NV; k < 16 + kDMax + 16; k++) tmp[k] = 0xffff; /* beyond the frame's range: never the band minimum */
    if constexpr(NV <= 4) {
        /* (reference Phase S) d < 64, so S <= 256 + 2 * 255 + 255 = 1021 and the key (S << 6) | d fits uint16 below
           0xffff: WTA = min key (first d on ties), right view = running min of keys (smallest d' on ties, as the
           take-on-equal rule of the generic path), no MX / compare / select. Same outputs. */
        uint16x8_t MK[2 * NV], DL[2 * NV];
        for(int k = 0; k < 2 * NV; k++) {
            MK[k] = vdupq_n_u16(0xffff);
            uint16_t dd[8];
            for(int j = 0; j < 8; j++) dd[j] = (uint16_t)(8 * k + j);
            DL[k] = vld1q_u16(dd);
        }
        for(int s = 0; s < W; s++) {
            int x = W - 1 - s;
            size_t i = (r + x) * D;
            mp = s == 0 ? init<NV>(L, Ls, cc, dl, C + i) : step<NV>(L, Ls, cc, dl, C + i, pen(R.p2lut, img[r + x], img[r + x + 1]), mp, P1v);
            uint16x8_t K[2 * NV];
            uint16x8_t kb = vdupq_n_u16(0xffff);
            for(int k = 0; k < NV; k++) {
                uint8x16_t sv = vld1q_u8(Sv + i + 16 * k), lr = vld1q_u8(Lr + (size_t)x * D + 16 * k);
                uint16x8_t lo = vaddq_u16(vaddw_u8(vaddl_u8(vget_low_u8(cc[k]), vget_low_u8(dl[k])), vget_low_u8(lr)), vshll_n_u8(vget_low_u8(sv), 1));
                uint16x8_t hi = vaddq_u16(vaddw_u8(vaddl_u8(vget_high_u8(cc[k]), vget_high_u8(dl[k])), vget_high_u8(lr)), vshll_n_u8(vget_high_u8(sv), 1));
                vst1q_u16(tmp + 16 + 16 * k, lo);
                vst1q_u16(tmp + 24 + 16 * k, hi);
                K[2 * k] = vsliq_n_u16(DL[2 * k], lo, 6);
                K[2 * k + 1] = vsliq_n_u16(DL[2 * k + 1], hi, 6);
                kb = vminq_u16(kb, vminq_u16(K[2 * k], K[2 * k + 1]));
            }
            int d = vminvq_u16(kb) & 63;
            R.disp[r + x] = (float)d;
            {
                const uint16_t* t = tmp + 16 + 8 * ((d - kFR) >> 3);
                uint8_t* o = R.sqb + (r + x) * 24;
                vst1q_u8(o, vcombine_u8(vqmovn_u16(vrshrq_n_u16(vld1q_u16(t), 2)), vqmovn_u16(vrshrq_n_u16(vld1q_u16(t + 8), 2))));
                vst1_u8(o + 16, vqmovn_u16(vrshrq_n_u16(vld1q_u16(t + 16), 2)));
            }
            for(int k = 0; k < 2 * NV; k++) {
                uint16x8_t nK = k < 2 * NV - 1 ? MK[k + 1] : vdupq_n_u16(0xffff);
                MK[k] = vminq_u16(K[k], vextq_u16(MK[k], nK, 1));
            }
            R.dr[r + x] = vgetq_lane_u16(MK[0], 0) & 63;
        }
        return;
    }
    for(int s = 0; s < W; s++) {
        int x = W - 1 - s;
        size_t i = (r + x) * D;
        mp = s == 0 ? init<NV>(L, Ls, cc, dl, C + i) : step<NV>(L, Ls, cc, dl, C + i, pen(R.p2lut, img[r + x], img[r + x + 1]), mp, P1v);
        uint16x8_t S16[2 * kNVMax];
        uint16x8_t best = vdupq_n_u16(0xffff);
        for(int k = 0; k < NV; k++) {
            uint8x16_t sv = vld1q_u8(Sv + i + 16 * k), lr = vld1q_u8(Lr + (size_t)x * D + 16 * k);
            /* S = L (true, = c + dl) + 2 Sv + Lr (stored) */
            uint16x8_t lo = vaddq_u16(vaddw_u8(vaddl_u8(vget_low_u8(cc[k]), vget_low_u8(dl[k])), vget_low_u8(lr)), vshll_n_u8(vget_low_u8(sv), 1));
            uint16x8_t hi = vaddq_u16(vaddw_u8(vaddl_u8(vget_high_u8(cc[k]), vget_high_u8(dl[k])), vget_high_u8(lr)), vshll_n_u8(vget_high_u8(sv), 1));
            S16[2 * k] = lo;
            S16[2 * k + 1] = hi;
            best = vminq_u16(best, vminq_u16(lo, hi));
            vst1q_u16(tmp + 16 + 16 * k, lo);
            vst1q_u16(tmp + 24 + 16 * k, hi);
        }
        /* WTA: first d with S == min */
        uint16_t b = vminvq_u16(best);
        uint16x8_t vb = vdupq_n_u16(b);
        int d = 0;
        for(int k = 0; k < 2 * NV; k += 2) {
            uint8x8_t e = vmovn_u16(vceqq_u16(S16[k], vb)), f = vmovn_u16(vceqq_u16(S16[k + 1], vb));
            uint8x16_t ef = vcombine_u8(e, f);
            uint64_t m = vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(ef), 4)), 0);
            if(m) {
                d = 8 * k + (__builtin_ctzll(m) >> 2);
                break;
            }
        }
        R.disp[r + x] = (float)d;
        { /* band of (S + 2) >> 2 (saturated): 24-byte window of chunks (d - FR) >> 3 .. + 2 */
            const uint16_t* t = tmp + 16 + 8 * ((d - kFR) >> 3);
            uint8_t* o = R.sqb + (r + x) * 24;
            vst1q_u8(o, vcombine_u8(vqmovn_u16(vrshrq_n_u16(vld1q_u16(t), 2)), vqmovn_u16(vrshrq_n_u16(vld1q_u16(t + 8), 2))));
            vst1_u8(o + 16, vqmovn_u16(vrshrq_n_u16(vld1q_u16(t + 16), 2)));
        }
        /* right view: shift M down one lane (lane d <- lane d + 1), then min with the current key */
        const uint16x8_t vx = vdupq_n_u16((uint16_t)x);
        for(int k = 0; k < 2 * NV; k++) {
            uint16x8_t nS = k < 2 * NV - 1 ? MS[k + 1] : vdupq_n_u16(0xffff);
            uint16x8_t nX = k < 2 * NV - 1 ? MX[k + 1] : vdupq_n_u16(0);
            uint16x8_t sS = vextq_u16(MS[k], nS, 1), sX = vextq_u16(MX[k], nX, 1);
            uint16x8_t take = vcleq_u16(S16[k], sS);
            MS[k] = vminq_u16(S16[k], sS);
            MX[k] = vbslq_u16(take, vx, sX);
        }
        R.dr[r + x] = vgetq_lane_u16(MX[0], 0) - x;
    }
}

using RowFn = void (*)(const Rows&, int, uint8_t*);
const RowFn kRowFns[kNVMax + 1] = {nullptr, nullptr, hjob<2>, hjob<3>, hjob<4>, hjob<5>, hjob<6>, hjob<7>, hjob<8>};

}  // namespace

namespace {
// The fastest core this process may run on (highest cpuinfo_max_freq, the highest index on ties), -1 if unknown.
int fastestCore() {
    cpu_set_t allowed;
    CPU_ZERO(&allowed);
    if(sched_getaffinity(0, sizeof allowed, &allowed) != 0) return -1;
    int best = -1;
    long bestF = -1;
    for(int c = 0; c < CPU_SETSIZE && c < 64; c++) {
        if(!CPU_ISSET(c, &allowed)) continue;
        std::ifstream f("/sys/devices/system/cpu/cpu" + std::to_string(c) + "/cpufreq/cpuinfo_max_freq");
        long v = 0;
        if(!(f >> v)) continue;
        if(v >= bestF) {
            bestF = v;
            best = c;
        }
    }
    return best;
}
}  // namespace

CpuSgm::CpuSgm(int W, int H, int D, int P1, int P2, int threads, bool pin) : W_(W), H_(H), D_(D), P1_(P1), P2_(P2) {
    if(D <= 0 || D > kDMax || D % 16) throw std::invalid_argument("CpuSgm: D must be a multiple of 16 <= 128");
    for(int a = 0; a < 256; a++) {
        int p = P2 / (1 + a / 8);
        p2lut_[a] = (uint8_t)(p > P1 + 1 ? p : P1 + 1);
    }
    nthreads_ = threads < 1 ? 1 : (threads > 8 ? 8 : threads);
    for(int i = 0; i < nthreads_; i++) scratch_.push_back(static_cast<uint8_t*>(std::aligned_alloc(64, ((size_t)W * D + 4095) / 4096 * 4096 + 4096)));
    // persistent worker pool, also for one thread (as the reference's sgm_init: the same thread runs every
    // frame's row pass, so the scheduler keeps it on a big core; the pipeline threads only wait)
    for(int i = 0; i < nthreads_; i++) threads_.emplace_back(&CpuSgm::workerLoop, this, i);
    // (reference sgm_init pin, used with SPLIT_POST: the worker sleeps between the two halves of a frame and
    // would otherwise sometimes wake on a slow core) one thread: pinned to the fastest core
    if(pin && nthreads_ == 1) {
        pinnedCore_ = fastestCore();
        if(pinnedCore_ >= 0) {
            cpu_set_t s;
            CPU_ZERO(&s);
            CPU_SET(pinnedCore_, &s);
            if(pthread_setaffinity_np(threads_[0].native_handle(), sizeof s, &s) != 0) pinnedCore_ = -1;
        }
    }
}

CpuSgm::~CpuSgm() {
    {
        std::lock_guard<std::mutex> lk(mu_);
        quit_ = true;
        gen_++;
    }
    cvGo_.notify_all();
    for(auto& t : threads_) t.join();
    for(auto* p : scratch_) std::free(p);
}

void CpuSgm::workerLoop(int id) {
    int seen = 0;
    for(;;) {
        {
            std::unique_lock<std::mutex> lk(mu_);
            cvGo_.wait(lk, [&] { return gen_ != seen; });
            seen = gen_;
            if(quit_) return;
        }
        Rows R{W_, H_, D_, P1_, p2lut_, C_, img_, Sv_, disp_, dr_, sqb_};
        RowFn fn = kRowFns[nv_];
        for(;;) {
            int j = nextJob_.fetch_add(1, std::memory_order_relaxed);
            if(j >= njobs_) break;
            fn(R, j, scratch_[id]);
        }
        {
            std::lock_guard<std::mutex> lk(mu_);
            if(++ndone_ == nthreads_) cvDone_.notify_one();
        }
    }
}

void CpuSgm::runRows(int nv, int y0, int y1) {
    std::unique_lock<std::mutex> lk(mu_);
    nv_ = nv;
    njobs_ = y1;
    nextJob_.store(y0);
    ndone_ = 0;
    gen_++;
    cvGo_.notify_all();
    cvDone_.wait(lk, [&] { return ndone_ == nthreads_; });
}

int CpuSgm::sgm4h(const uint8_t* C, const uint8_t* img, float* disp, int32_t* dright, uint8_t* sqb, int nv, const uint8_t* Sv) {
    return sgm4hRows(C, img, disp, dright, sqb, nv, Sv, 0, H_);
}

int CpuSgm::sgm4hRows(const uint8_t* C, const uint8_t* img, float* disp, int32_t* dright, uint8_t* sqb, int nv, const uint8_t* Sv, int y0, int y1) {
    if(nv < 2) nv = 2;
    if(nv > D_ / 16) nv = D_ / 16;
    C_ = C;
    img_ = img;
    Sv_ = Sv;
    disp_ = disp;
    dr_ = dright;
    sqb_ = sqb;
    auto t0 = std::chrono::steady_clock::now();
    runRows(nv, y0, y1);
    lastMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return 0;
}

}  // namespace classical
