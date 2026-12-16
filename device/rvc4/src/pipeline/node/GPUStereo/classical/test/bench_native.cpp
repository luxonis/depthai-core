// A/B of the CPU SGM row pass: classical::CpuSgm vs the reference method_native_aarch64.so (dlopen),
// on synthetic inputs (random costs, smooth Sv); checks bit-exact outputs and times both.
//   bench_native <reference .so> [iterations] [nv]
#include <dlfcn.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

#include "../classical_native.h"

int main(int argc, char** argv) {
    if(argc < 2) {
        std::fprintf(stderr, "usage: bench_native ref.so [iters] [nv]\n");
        return 2;
    }
    const int W = 640, H = 400, D = 128, iters = argc > 2 ? std::atoi(argv[2]) : 10, nv = argc > 3 ? std::atoi(argv[3]) : 8;
    void* h = dlopen(argv[1], RTLD_NOW);
    if(!h) {
        std::fprintf(stderr, "dlopen: %s\n", dlerror());
        return 1;
    }
    auto init = (int (*)(int, int, int, int))dlsym(h, "sgm_init");
    auto ref = (int (*)(const uint8_t*, const uint8_t*, float*, int32_t*, uint8_t*, int, uint8_t*, const uint8_t*))dlsym(h, "sgm4h");
    init(1, 44, 192, 0);
    const size_t n = (size_t)W * H;
    std::vector<uint8_t> C(n * D), img(n), Sv(n * D), sq1(24 * n), sq2(24 * n);
    std::vector<float> d1(n), d2(n);
    std::vector<int32_t> r1(n), r2(n);
    std::mt19937 rng(1);
    for(size_t i = 0; i < n; i++) img[i] = (uint8_t)((i % W) / 3 + (rng() & 7));
    for(size_t i = 0; i < n * D; i++) {
        C[i] = (uint8_t)(rng() % 125);
        Sv[i] = (uint8_t)(60 + ((i % D) * 7 % 50) + (rng() & 15));
    }
    classical::CpuSgm cs(W, H, D, 44, 192, 1);
    double tr = 0, tc = 0;
    for(int it = 0; it < iters; it++) {
        auto a = std::chrono::steady_clock::now();
        ref(C.data(), img.data(), d1.data(), r1.data(), sq1.data(), nv, Sv.data(), nullptr);
        auto b = std::chrono::steady_clock::now();
        cs.sgm4h(C.data(), img.data(), d2.data(), r2.data(), sq2.data(), nv, Sv.data());
        auto c = std::chrono::steady_clock::now();
        if(it) {
            tr += std::chrono::duration<double, std::milli>(b - a).count();
            tc += std::chrono::duration<double, std::milli>(c - b).count();
        }
    }
    size_t bad = 0, badb = 0;
    for(size_t i = 0; i < n; i++) {
        bad += d1[i] != d2[i] || r1[i] != r2[i];
        const int dd = (int)d1[i], c0 = 8 * ((dd - 5) >> 3);  // compare only the band entries in range (others unspecified)
        for(int k = 0; k < 24; k++)
            if(c0 + k >= 0 && c0 + k < 16 * nv) badb += sq1[24 * i + k] != sq2[24 * i + k];
    }
    std::printf("nv %d: reference %.2f ms, port %.2f ms; mismatches disp/dright %zu, band %zu\n", nv, tr / (iters - 1), tc / (iters - 1), bad, badb);
    return bad || badb;
}
