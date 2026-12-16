// Microbenchmark: GPUStereo output encode, old scalar (separate loops + memcpy) vs fused NEON.
//   bench_encode_aarch64 [busy-threads] [iterations]
// Build with the firmware's flags for GPUStereo.cpp (-O2, armv8-a baseline).
#include <arm_neon.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <thread>
#include <vector>

static void encodeOld(const float* d, const float* c, size_t pixels, int confidenceThreshold, float num, std::vector<uint16_t>& disp16, std::vector<uint8_t>& conf8,
                      uint16_t* dispFrame, uint16_t* depthFrame, uint8_t* confFrame) {
    const float dscale = 16.f;
    for(size_t i = 0; i < pixels; ++i) {
        const float ci = std::min(std::max(c[i], 0.f), 255.f);
        const uint8_t q = static_cast<uint8_t>(std::lrint(255.f * std::sqrt(ci * (1.f / 255.f))));
        conf8[i] = q;
        const float di = d[i];
        uint16_t v = 0;
        if(di > 0.f && (confidenceThreshold <= 0 || q >= confidenceThreshold)) v = static_cast<uint16_t>(std::min(65535.f, std::nearbyint(di * dscale)));
        disp16[i] = v;
    }
    std::memcpy(dispFrame, disp16.data(), pixels * 2);
    for(size_t i = 0; i < pixels; ++i) {
        const uint16_t dv = disp16[i];
        depthFrame[i] = dv == 0 ? 0 : static_cast<uint16_t>(std::min(std::max(num / static_cast<float>(dv), 0.f), 65535.f));
    }
    std::memcpy(confFrame, conf8.data(), pixels);
}

#define ENCODE_NEW_BODY
#include "bench_encode_new.inc"

int main(int argc, char** argv) {
    const int busy = argc > 1 ? std::atoi(argv[1]) : 0;
    const int iters = argc > 2 ? std::atoi(argv[2]) : 60;
    const size_t n = 1280 * 800;
    std::vector<float> d(n), c(n);
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> ud(-1.f, 120.f), uc(-5.f, 260.f);
    for(size_t i = 0; i < n; ++i) {
        d[i] = ud(rng);
        c[i] = uc(rng);
    }
    std::atomic<bool> stop{false};
    std::vector<std::thread> th;
    for(int t = 0; t < busy; ++t)   // CPU load like the engine's NEON row workers
        th.emplace_back([&] {
            float32x4_t a = vdupq_n_f32(1.0001f);
            std::vector<float> buf(1 << 18, 1.f);
            while(!stop.load(std::memory_order_relaxed))
                for(size_t i = 0; i + 4 <= buf.size(); i += 4) {
                    a = vmlaq_f32(a, vld1q_f32(&buf[i]), a);
                    vst1q_f32(&buf[i], a);
                }
        });
    std::vector<uint16_t> s16(n);
    std::vector<uint8_t> s8(n);
    for(int variant = 0; variant < 2; ++variant) {
        double best = 1e9, sum = 0;
        for(int k = 0; k < iters; ++k) {
            auto t0 = std::chrono::steady_clock::now();
            std::vector<uint8_t> f1(n * 2), f2(n * 2), f3(n);   // like makeFrame (zeroed)
            if(variant == 0)
                encodeOld(d.data(), c.data(), n, 13, 1.2e6f, s16, s8, reinterpret_cast<uint16_t*>(f1.data()), reinterpret_cast<uint16_t*>(f2.data()), f3.data());
            else
                encodeClassicalOutputs(d.data(), c.data(), n, 13, 1.2e6f, reinterpret_cast<uint16_t*>(f1.data()), reinterpret_cast<uint16_t*>(f2.data()), f3.data());
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            best = std::min(best, ms);
            sum += ms;
        }
        std::printf("busy %d %-4s best %.2f ms mean %.2f ms\n", busy, variant ? "new" : "old", best, sum / iters);
    }
    stop = true;
    for(auto& t : th) t.join();
}
