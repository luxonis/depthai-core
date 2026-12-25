// Speckle filter: clears connected areas of at most maxSize pixels. Neighbours connect when they differ by at most maxDiff, 0 is invalid. The
// output equals cv::filterSpeckles with newVal 0. The method (runs of pixels instead of single pixels) comes from the branch opencv_rewrite
#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <utility>
#include <vector>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {

struct Speckle {
    std::unique_ptr<int32_t[]> parent;
    std::unique_ptr<uint32_t[]> runs;
    size_t cap = 0;
    std::vector<uint32_t> first;
    std::vector<uint64_t> bits;
    static void masks(const int16_t* r,
                      const int16_t* up,
                      int w,
                      int lim,
                      uint64_t* valid,
                      uint64_t* left,
                      uint64_t* above,
                      const uint64_t* validUp) {  // one bit per pixel: valid, connects to the left, connects to the row above
        uint64_t last = 0;
        for(int k = 0; k * 64 < w; ++k) {
            uint64_t v = 0, l = 0, a = 0;
            const int x = k * 64;
#ifdef __aarch64__
            if(x + 64 <= w && x && up) {
                const uint16x8_t L = vdupq_n_u16(uint16_t(std::min(lim, 65535)));
                const uint8x16_t bit = vreinterpretq_u8_u64(vdupq_n_u64(0x8040201008040201ull));
                uint8x16_t mv[4], ml[4], ma[4];
                for(int q = 0; q < 4; ++q) {
                    const int16_t *p = r + x + 16 * q, *u = up + x + 16 * q;
                    const int16x8_t c = vld1q_s16(p), e = vld1q_s16(p + 8);
                    const auto pk = [&](uint16x8_t g, uint16x8_t h) { return vandq_u8(vuzp1q_u8(vreinterpretq_u8_u16(g), vreinterpretq_u8_u16(h)), bit); };
                    const auto near = [&](int16x8_t g, int16x8_t h) { return vcleq_u16(vreinterpretq_u16_s16(vabdq_s16(g, h)), L); };
                    mv[q] = pk(vtstq_s16(c, c), vtstq_s16(e, e));
                    ml[q] = pk(near(c, vld1q_s16(p - 1)), near(e, vld1q_s16(p + 7)));
                    ma[q] = pk(near(c, vld1q_s16(u)), near(e, vld1q_s16(u + 8)));
                }
                const auto half = [](uint8x16_t* m) { return vpaddq_u8(vpaddq_u8(m[0], m[1]), vpaddq_u8(m[2], m[3])); };
                const uint64x2_t vl = vreinterpretq_u64_u8(vpaddq_u8(half(mv), half(ml)));
                const uint8x16_t ha = half(ma);
                v = vgetq_lane_u64(vl, 0);
                l = vgetq_lane_u64(vl, 1);
                a = vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(ha, ha)), 0);
            } else
#endif
                for(int b = 0; b < 64 && x + b < w; ++b) {
                    const int16_t* p = r + x + b;
                    v |= uint64_t(*p != 0) << b;
                    l |= uint64_t(x + b && std::abs(*p - p[-(x + b > 0)]) <= lim) << b;
                    a |= uint64_t(up && std::abs(*p - up[x + b]) <= lim) << b;
                }
            valid[k] = v;
            left[k] = l & v & (v << 1 | last);
            above[k] = up ? a & v & validUp[k] : 0;
            last = v >> 63;
        }
    }
    int find(int x) {
        int32_t* p = parent.get();
        while(p[x] >= 0) {
            if(p[p[x]] >= 0) p[x] = p[p[x]];
            x = p[x];
        }
        return x;
    }
    void run(int16_t* img, int64_t step, int w, int h, int maxSize, int maxDiff) {
        if(cap < size_t(w) * h) {
            cap = size_t(w) * h;
            parent.reset(new int32_t[cap]);
            runs.reset(new uint32_t[cap]);
        }
        first.resize(h + 1);
        const int K = (w + 63) / 64;
        bits.assign(7 * (K + 1), 0);
        const auto row = [&](int y) { return (int16_t*)((uint8_t*)img + step * y); };
        const auto part = [&](int k) { return &bits[k * (K + 1)]; };
        int32_t* p = parent.get();
        uint32_t* r = runs.get();
        int n = 0;  // left[K] stays 0
        uint64_t *valid = part(0), *left = part(1), *above = part(2), *validNext = part(3), *leftNext = part(4), *below = part(5), *leftUp = part(6);
        masks(row(0), nullptr, w, maxDiff, valid, left, above, nullptr);
        for(int y = 0; y < h; ++y) {
            first[y] = n;
            if(y + 1 < h)
                masks(row(y + 1), row(y), w, maxDiff, validNext, leftNext, below, valid);
            else
                std::fill(below, below + K, 0);
            if(maxSize > 0) {
                int16_t* o = row(y);
                for(int k = 0; k < K; ++k) {
                    const uint64_t lone = valid[k] & ~(left[k] | left[k] >> 1 | left[k + 1] << 63 | above[k] | below[k]);
                    valid[k] ^= lone;
                    for(uint64_t s = lone; s; s &= s - 1) o[k * 64 + __builtin_ctzll(s)] = 0;
                }
            }  // single pixels need no labels
            int m = n;
            for(int k = 0; k < K; ++k)
                for(uint64_t s = valid[k] & ~left[k]; s; s &= s - 1) r[m++] = k * 64 + __builtin_ctzll(s);  // starts
            int e = n;
            for(int k = 0; k < K; ++k)
                for(uint64_t s = valid[k] & ~(left[k] >> 1 | left[k + 1] << 63); s; s &= s - 1, ++e) {
                    const uint32_t end = k * 64 + __builtin_ctzll(s) + 1;
                    p[e] = -int32_t(end - r[e]);
                    r[e] |= end << 16;
                }
            int i = y ? first[y - 1] : 0, j = n;
            uint64_t carry = 0;
            if(y)
                for(int k = 0; k < K; ++k) {
                    const uint64_t a = above[k], again = (a << 1 | carry) & left[k] & leftUp[k];
                    carry = a >> 63;  // a link next to a link between the same two runs adds nothing
                    for(uint64_t s = a & ~again; s; s &= s - 1) {
                        const uint32_t x = k * 64 + __builtin_ctzll(s);
                        while(r[i] >> 16 <= x) ++i;
                        while(r[j] >> 16 <= x) ++j;
                        int c = find(i), d = find(j);
                        if(c != d) {
                            if(c > d) std::swap(c, d);
                            p[c] += p[d];
                            p[d] = c;
                        }
                    }
                }
            n = m;
            uint64_t* const t = leftUp;
            leftUp = left;
            left = leftNext;
            leftNext = t;
            std::swap(valid, validNext);
            std::swap(above, below);
        }
        first[h] = n;
        for(int y = 0; y < h; ++y) {
            int16_t* o = row(y);
            for(int q = first[y]; q < int(first[y + 1]); ++q) {
                int c = q;
                if(p[q] >= 0) {
                    c = p[q];
                    if(p[c] >= 0) c = p[c];
                    p[q] = c;
                }
                if(-p[c] <= maxSize) {
                    const int a = r[q] & 0xffff, b = r[q] >> 16;
                    for(int x = a; x < b; ++x) o[x] = 0;
                }
            }
        }
    }
};
}  // namespace gate
}  // namespace dai
