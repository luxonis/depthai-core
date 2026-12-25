// Bilinear remap of 8 bit pictures with 1 or 2 channels and a constant border. The output bytes equal cv::remap with the fixed point maps of
// cv::convertMaps: xy holds the integer position, frac the 5 bit fractions as y << 5 | x
#pragma once

#include <algorithm>
#include <cstdint>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {

struct Src {
    const uint8_t* p;
    int64_t step;
    int w, h;
    const uint8_t* border;
};
template <int CN>
inline void pixel(const Src& s, int x, int y, int f, uint8_t* d) {
    const int fx = f & 31, fy = f >> 5;
    const auto tap = [&](int tx, int ty, int c) -> int {
        return unsigned(tx) < unsigned(s.w) && unsigned(ty) < unsigned(s.h) ? s.p[ty * s.step + tx * CN + c] : s.border[c];
    };
    for(int c = 0; c < CN; ++c)
        d[c] = ((tap(x, y, c) * (32 - fx) + tap(x + 1, y, c) * fx) * (32 - fy) + (tap(x, y + 1, c) * (32 - fx) + tap(x + 1, y + 1, c) * fx) * fy + 512) >> 10;
}
template <int CN>
void remapRow(const Src& s, const int16_t* xy, const uint16_t* frac, uint8_t* d, int n) {
    int i = 0;
#ifdef __aarch64__
    alignas(16) uint32_t o[8];
    const uint16x8_t mx = vdupq_n_u16(std::max(s.w - 1, 0)), my = vdupq_n_u16(std::max(s.h - 1, 0)), m31 = vdupq_n_u16(31), k32 = vdupq_n_u16(32);
    for(; i + 8 <= n; i += 8) {
        const uint16x8x2_t q = vld2q_u16((const uint16_t*)xy + 2 * i);
        const uint16x8_t f = vld1q_u16(frac + i);
        if(vminvq_u16(vandq_u16(vcltq_u16(q.val[0], mx), vcltq_u16(q.val[1], my))) == 0) {
            for(int k = i; k < i + 8; ++k) pixel<CN>(s, xy[2 * k], xy[2 * k + 1], frac[k], d + CN * k);
            continue;
        }
        vst1q_u32(o, vmlaq_n_u32(vmull_n_u16(vget_low_u16(q.val[0]), CN), vmovl_u16(vget_low_u16(q.val[1])), uint32_t(s.step)));
        vst1q_u32(o + 4, vmlaq_n_u32(vmull_n_u16(vget_high_u16(q.val[0]), CN), vmovl_high_u16(q.val[1]), uint32_t(s.step)));
        const uint8_t *a = s.p, *b = s.p + s.step;
        const uint16x8_t fx = vandq_u16(f, m31), fy = vshrq_n_u16(f, 5), gy = vsubq_u16(k32, fy);
        const auto down = [](uint16x8_t t, uint16x8_t u, uint16x8_t w0, uint16x8_t w1) {
            return vrshrn_high_n_u32(vrshrn_n_u32(vmlal_u16(vmull_u16(vget_low_u16(t), vget_low_u16(w0)), vget_low_u16(u), vget_low_u16(w1)), 10),
                                     vmlal_high_u16(vmull_high_u16(t, w0), u, w1),
                                     10);
        };
        if(CN == 1) {
            const auto load = [&](const uint8_t* r) {
                const auto four = [&](const uint32_t* k) {
                    uint16x4_t v = vld1_dup_u16((const uint16_t*)(r + k[0]));
                    v = vld1_lane_u16((const uint16_t*)(r + k[1]), v, 1);
                    v = vld1_lane_u16((const uint16_t*)(r + k[2]), v, 2);
                    return vld1_lane_u16((const uint16_t*)(r + k[3]), v, 3);
                };
                return vreinterpretq_u8_u16(vcombine_u16(four(o), four(o + 4)));
            };
            const uint8x16_t t = load(a), u = load(b),
                             w = vreinterpretq_u8_u16(vorrq_u16(vsubq_u16(k32, fx), vshlq_n_u16(fx, 8)));  // pairs of pixels with pairs of weights
            const uint16x8_t tt = vpaddq_u16(vmull_u8(vget_low_u8(t), vget_low_u8(w)), vmull_high_u8(t, w)),
                             uu = vpaddq_u16(vmull_u8(vget_low_u8(u), vget_low_u8(w)), vmull_high_u8(u, w));
            vst1_u8(d + i, vmovn_u16(down(tt, uu, gy, fy)));
        } else {
            const auto load = [&](const uint8_t* r, const uint32_t* k) {
                uint32x4_t v = vld1q_dup_u32((const uint32_t*)(r + k[0]));
                v = vld1q_lane_u32((const uint32_t*)(r + k[1]), v, 1);
                v = vld1q_lane_u32((const uint32_t*)(r + k[2]), v, 2);
                return vreinterpretq_u16_u32(vld1q_lane_u32((const uint32_t*)(r + k[3]), v, 3));
            };
            const uint16x8_t t0 = load(a, o), t1 = load(a, o + 4), u0 = load(b, o), u1 = load(b, o + 4);
            const uint8x16_t tl = vreinterpretq_u8_u16(vuzp1q_u16(t0, t1)), tr = vreinterpretq_u8_u16(vuzp2q_u16(t0, t1)),
                             ul = vreinterpretq_u8_u16(vuzp1q_u16(u0, u1)), ur = vreinterpretq_u8_u16(vuzp2q_u16(u0, u1));
            const uint8x16_t w1 = vreinterpretq_u8_u16(vmulq_n_u16(fx, 257)), w0 = vsubq_u8(vdupq_n_u8(32), w1);
            const uint16x8_t p = vmlal_u8(vmull_u8(vget_low_u8(tl), vget_low_u8(w0)), vget_low_u8(tr), vget_low_u8(w1)),
                             q0 = vmlal_u8(vmull_u8(vget_low_u8(ul), vget_low_u8(w0)), vget_low_u8(ur), vget_low_u8(w1));
            const uint16x8_t r = vmlal_high_u8(vmull_high_u8(tl, w0), tr, w1), q1 = vmlal_high_u8(vmull_high_u8(ul, w0), ur, w1);
            vst1q_u8(d + 2 * i,
                     vmovn_high_u16(vmovn_u16(down(p, q0, vzip1q_u16(gy, gy), vzip1q_u16(fy, fy))), down(r, q1, vzip2q_u16(gy, gy), vzip2q_u16(fy, fy))));
        }
    }
#endif
    for(; i < n; ++i) pixel<CN>(s, xy[2 * i], xy[2 * i + 1], frac[i], d + CN * i);
}
inline void remapRow(int cn, const Src& s, const int16_t* xy, const uint16_t* frac, uint8_t* d, int n) {
    cn == 1 ? remapRow<1>(s, xy, frac, d, n) : remapRow<2>(s, xy, frac, d, n);
}
}  // namespace gate
}  // namespace dai
