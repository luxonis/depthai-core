// Median of 16 bit pictures, 3x3 and 5x5, with a replicated border. The output bytes equal cv::medianBlur. The 5x5 method (sorted columns that
// two output rows share) comes from the branch opencv_rewrite
#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {

namespace median16 {

#ifdef __aarch64__
using V = uint16x8_t;
constexpr int N = 8;
inline V ld(const uint16_t* p) {
    return vld1q_u16(p);
}
inline void st(uint16_t* p, V v) {
    vst1q_u16(p, v);
}
inline V mn(V a, V b) {
    return vminq_u16(a, b);
}
inline V mx(V a, V b) {
    return vmaxq_u16(a, b);
}
template <int K>
V next(V a, V b) {
    return vextq_u16(a, b, K);
}
#else
struct V {
    uint16_t v[8];
};
constexpr int N = 8;
inline V ld(const uint16_t* p) {
    V r;
    memcpy(r.v, p, sizeof(r.v));
    return r;
}
inline void st(uint16_t* p, V a) {
    memcpy(p, a.v, sizeof(a.v));
}
inline V mn(V a, V b) {
    for(int i = 0; i < N; ++i) a.v[i] = std::min(a.v[i], b.v[i]);
    return a;
}
inline V mx(V a, V b) {
    for(int i = 0; i < N; ++i) a.v[i] = std::max(a.v[i], b.v[i]);
    return a;
}
template <int K>
V next(V a, V b) {
    V r;
    for(int i = 0; i < N; ++i) r.v[i] = i + K < N ? a.v[i + K] : b.v[i + K - N];
    return r;
}
#endif
inline void cs(V& a, V& b) {
    const V t = mn(a, b);
    b = mx(a, b);
    a = t;
}
inline V med3(V a, V b, V c) {
    return mx(mn(a, b), mn(mx(a, b), c));
}
struct Img16 {
    const uint16_t* p;
    int64_t step;
    int w, h;
    const uint16_t* row(int y) const {
        return (const uint16_t*)((const uint8_t*)p + step * std::clamp(y, 0, h - 1));
    }
};
constexpr int TILE = 256;  // columns handled together, so that all intermediate rows stay in the first level cache
inline void pad(const Img16& s, int y, int x0, int n, int r, uint16_t* o) {  // columns x0 - r .. x0 + n + r of one row
    const uint16_t* p = s.row(y);
    const int a = std::min(std::max(x0 - r, 0), s.w), b = std::min(x0 + n + r, s.w);
    int i = 0;
    for(; x0 - r + i < 0; ++i) o[i] = p[0];
    memcpy(o + i, p + a, 2 * (b - a));
    for(i += b - a; i < n + 2 * r; ++i) o[i] = p[s.w - 1];
}
inline void put(uint16_t* d, int x, int w, V v) {
    if(x + N <= w)
        st(d + x, v);
    else {
        uint16_t t[N];
        st(t, v);
        memcpy(d + x, t, 2 * (w - x));
    }
}
template <int K>
void median(const Img16& s, uint16_t* dst, int64_t dstep, int y0, int y1) {
    constexpr int R = K / 2, P = TILE + 2 * R + N;
    const auto out = [&](int y) { return (uint16_t*)((uint8_t*)dst + dstep * y); };
    if(K == 3) {
        // columns x .. x + n of two output rows; r[k] points at column x - 1. The two middle rows are shared, and every column is sorted once
        const auto seg = [](const uint16_t* const* r, uint16_t* o0, uint16_t* o1, int n) {
            struct Cols {
                V lo, mi, hi, l2, m2, h2;
            };
            const auto cols = [&](int x) {
                V a = ld(r[1] + x), c = ld(r[2] + x);
                cs(a, c);
                const V t = ld(r[0] + x), u = ld(r[3] + x), q = mx(a, t), v = mx(a, u);
                return Cols{mn(a, t), mn(q, c), mx(q, c), mn(a, u), mn(v, c), mx(v, c)};
            };
            const auto mid = [](V l0, V l1, V m0, V m1, V h0, V h1) {
                return med3(
                    mx(mx(l0, next<1>(l0, l1)), next<2>(l0, l1)), med3(m0, next<1>(m0, m1), next<2>(m0, m1)), mn(mn(h0, next<1>(h0, h1)), next<2>(h0, h1)));
            };
            Cols a = cols(0);
            for(int x = 0; x < n; x += N) {
                const Cols b = cols(x + N);
                st(o0 + x, mid(a.lo, b.lo, a.mi, b.mi, a.hi, b.hi));
                if(o1) st(o1 + x, mid(a.l2, b.l2, a.m2, b.m2, a.h2, b.h2));
                a = b;
            }
        };
        const int inner = s.w > 3 * N ? (s.w - 1 - 2 * N) / N * N : 0;  // columns N .. N + inner read inside the row
        for(int y = y0; y < y1; y += 2) {
            uint16_t *o0 = out(y), *o1 = y + 1 < y1 ? out(y + 1) : nullptr;
            const auto edge = [&](int x0) {
                alignas(32) uint16_t b[4][4 * N], t[2][N];
                const int w = std::min(N, s.w - x0);
                const uint16_t* r[4];
                for(int k = 0; k < 4; ++k) {
                    pad(s, y - 1 + k, x0, 2 * N, 1, b[k]);
                    r[k] = b[k];
                }
                seg(r, t[0], t[1], N);
                memcpy(o0 + x0, t[0], 2 * w);
                if(o1) memcpy(o1 + x0, t[1], 2 * w);
            };
            edge(0);
            const uint16_t* r[4];
            for(int k = 0; k < 4; ++k) r[k] = s.row(y - 1 + k) + N - 1;
            if(inner > 0) seg(r, o0 + N, o1 ? o1 + N : nullptr, inner);
            for(int x = N + std::max(inner, 0); x < s.w; x += N) edge(x);
        }
        return;
    }
    alignas(32) static thread_local uint16_t sorted[6][5][TILE + N], pairs[2][10][TILE + N];
    for(int x0 = 0; x0 < s.w; x0 += TILE) {
        const int w = std::min(TILE, s.w - x0), n = (w + N - 1) / N * N;
        const auto five = [&](int y) {
            alignas(32) uint16_t b[P];
            pad(s, y, x0, n, 2, b);
            auto& o = sorted[(y + 6) % 6];
            for(int x = 0; x < n; x += N) {
                V v[5];
                for(int k = 0; k < 5; ++k) v[k] = ld(b + x + k);
                cs(v[0], v[1]);
                cs(v[3], v[4]);
                cs(v[2], v[4]);
                cs(v[2], v[3]);
                cs(v[1], v[4]);
                cs(v[0], v[3]);
                cs(v[0], v[2]);
                cs(v[1], v[3]);
                cs(v[1], v[2]);
                for(int k = 0; k < 5; ++k) st(o[k] + x, v[k]);
            }
        };
        const auto merge = [&](int y, int slot) {
            const auto &a = sorted[(y + 6) % 6], &b = sorted[(y + 7) % 6];  // two sorted fives to one sorted ten
            for(int x = 0; x < n; x += N) {
                V w[10];
                for(int k = 0; k < 5; ++k) {
                    w[k] = ld(a[k] + x);
                    w[k + 5] = ld(b[k] + x);
                }
                cs(w[0], w[5]);
                cs(w[4], w[9]);
                cs(w[4], w[5]);
                cs(w[2], w[7]);
                cs(w[2], w[4]);
                cs(w[7], w[5]);
                cs(w[1], w[6]);
                cs(w[3], w[8]);
                cs(w[3], w[6]);
                cs(w[1], w[2]);
                cs(w[3], w[4]);
                cs(w[6], w[7]);
                cs(w[8], w[5]);
                const int order[10] = {0, 1, 2, 3, 4, 6, 7, 8, 5, 9};
                for(int k = 0; k < 10; ++k) st(pairs[slot][k] + x, w[order[k]]);
            }
        };
        for(int y = y0 - 2; y <= y0 + 1; ++y) five(y);
        merge(y0 - 1, 0);
        int slot = 1;
        for(int y = y0; y < y1; y += 2, slot ^= 1) {
            five(y + 2);
            five(y + 3);
            merge(y + 1, slot);  // the ring holds rows y - 2 to y + 3
            const auto &above = sorted[(y + 4) % 6], &below = sorted[(y + 9) % 6];
            const auto &a = pairs[slot ^ 1], &b = pairs[slot];
            uint16_t *o0 = out(y) + x0, *o1 = y + 1 < y1 ? out(y + 1) + x0 : nullptr;
            for(int x = 0; x < n; x += N) {
                V p[10], q[10];
                for(int k = 0; k < 10; ++k) {
                    p[k] = ld(a[k] + x);
                    q[k] = ld(b[k] + x);
                }
                // ranks 7 to 12 of the twenty values that both output rows share
                q[0] = mx(p[0], q[0]);
                p[8] = mn(p[8], q[8]);
                cs(p[8], q[0]);
                cs(p[4], q[4]);
                p[8] = mx(p[4], p[8]);
                q[4] = mn(q[4], q[0]);
                q[2] = mx(p[2], q[2]);
                p[6] = mn(p[6], q[6]);
                cs(p[6], q[2]);
                p[8] = mx(p[6], p[8]);
                cs(q[2], q[4]);
                q[1] = mx(p[1], q[1]);
                p[9] = mn(p[9], q[9]);
                cs(p[9], q[1]);
                cs(p[5], q[5]);
                p[9] = mx(p[5], p[9]);
                q[5] = mn(q[5], q[1]);
                q[3] = mx(p[3], q[3]);
                p[7] = mn(p[7], q[7]);
                cs(p[7], q[3]);
                cs(p[7], p[9]);
                q[3] = mn(q[3], q[5]);
                cs(p[7], p[8]);
                cs(p[9], q[2]);
                cs(q[3], q[4]);
                const auto pick = [&](const auto& c) {
                    return mx(mx(mx(p[7], mn(p[8], ld(c[4] + x))), mx(mn(p[9], ld(c[3] + x)), mn(q[2], ld(c[2] + x)))),
                              mx(mn(q[3], ld(c[1] + x)), mn(q[4], ld(c[0] + x))));
                };
                put(o0, x, w, pick(above));
                if(o1) put(o1, x, w, pick(below));
            }
        }
    }
}
}  // namespace median16

}  // namespace gate
}  // namespace dai
