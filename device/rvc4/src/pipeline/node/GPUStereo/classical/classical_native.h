// CPU (NEON) stage of the classical stereo engine: the horizontal SGM paths + WTA + right-view
// argmin + S/4 band output of the GPU+CPU mode (port of sgm4h / hjob_impl of the reference
// method_native.c, stereo-autoresearch deploy-v2.9, with the options active there:
// Lr = NULL (SPLIT_H 0), no SGM-Forest LUT, no MGM, no GSGM).
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace classical {

class CpuSgm {
   public:
    // W, H: matching grid (half-res), D: disparities (<= 128, multiple of 16), P1/P2: SGM penalties,
    // threads: persistent worker threads for the row jobs (the caller waits; reference CPU_THREADS = 1).
    // pin: one worker thread is pinned to the fastest core (the reference's sgm_init pin with SPLIT_POST).
    CpuSgm(int W, int H, int D, int P1, int P2, int threads, bool pin = false);
    ~CpuSgm();
    CpuSgm(const CpuSgm&) = delete;
    CpuSgm& operator=(const CpuSgm&) = delete;

    // Horizontal paths on the vertical sums Sv (W*H*D bytes, pixel-major) computed by the GPU:
    // C: cost volume (W*H*D, uint8), img: half-res guide (W*H), outputs disp (float, integer WTA),
    // dright (right-view argmin), sqb (24 bytes per pixel: band window of (S+2)>>2).
    // nv: 16-disparity chunks searched (frame range D_eff / 16). Returns 0 (as the reference).
    int sgm4h(const uint8_t* C, const uint8_t* img, float* disp, int32_t* dright, uint8_t* sqb, int nv, const uint8_t* Sv);
    // sgm4h on rows [y0, y1) only (the same per-row jobs; reference sgm4h_rows, SPLIT_POST); lastMs() = this call.
    int sgm4hRows(const uint8_t* C, const uint8_t* img, float* disp, int32_t* dright, uint8_t* sqb, int nv, const uint8_t* Sv, int y0, int y1);
    // core of the pinned worker (-1: not pinned)
    int pinnedCore() const { return pinnedCore_; }

    // last call's wall time (ms)
    double lastMs() const { return lastMs_; }

    struct Job;  // internal

   private:
    void runRows(int nv, int y0, int y1);
    void workerLoop(int id);

    int W_, H_, D_, P1_, P2_;
    uint8_t p2lut_[256];
    int nthreads_;
    std::vector<uint8_t*> scratch_;
    // current call
    const uint8_t *C_ = nullptr, *img_ = nullptr, *Sv_ = nullptr;
    float* disp_ = nullptr;
    int32_t* dr_ = nullptr;
    uint8_t* sqb_ = nullptr;
    int nv_ = 0;
    double lastMs_ = 0;
    int pinnedCore_ = -1;
    // pool
    std::vector<std::thread> threads_;
    std::mutex mu_;
    std::condition_variable cvGo_, cvDone_;
    int gen_ = 0, ndone_ = 0, njobs_ = 0;
    bool quit_ = false;
    std::atomic<int> nextJob_{0};
};

}  // namespace classical
