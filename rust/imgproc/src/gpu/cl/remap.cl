// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

#pragma OPENCL FP_CONTRACT OFF

inline int wadd(int a, int b) {
    return as_int(as_uint(a) + as_uint(b));
}

inline uchar cast15(int v) {
    return convert_uchar_sat((v + (1 << 14)) >> 15);
}

#define DEF_REMAP(CN)                                                                                                          \
    inline uint remap_u8_c##CN(global const uchar* s, int soff, int sstride, int sw, int sh, int sx, int sy, short4 w, uint bval) { \
        uint out = 0;                                                                                                          \
        if ((uint)sx < (uint)max(sw - 1, 0) && (uint)sy < (uint)max(sh - 1, 0)) {                                              \
            global const uchar* p = s + soff + sy * sstride + sx * CN;                                                         \
            for (int k = 0; k < CN; k++) {                                                                                     \
                int v = p[k] * w.s0 + p[k + CN] * w.s1 + p[k + sstride] * w.s2 + p[k + sstride + CN] * w.s3;                  \
                out |= (uint)cast15(v) << (8 * k);                                                                             \
            }                                                                                                                  \
            return out;                                                                                                        \
        }                                                                                                                      \
        if (sx >= sw || sx + 1 < 0 || sy >= sh || sy + 1 < 0) return bval & (0xFFFFFFu >> (24 - 8 * CN));                     \
        bool x0 = (uint)sx < (uint)sw, x1 = (uint)(sx + 1) < (uint)sw, y0 = (uint)sy < (uint)sh, y1 = (uint)(sy + 1) < (uint)sh; \
        for (int k = 0; k < CN; k++) {                                                                                         \
            int c = (bval >> (8 * k)) & 255;                                                                                   \
            int i = soff + sy * sstride + sx * CN + k;                                                                         \
            int v0 = x0 && y0 ? s[i] : c;                                                                                      \
            int v1 = x1 && y0 ? s[i + CN] : c;                                                                                 \
            int v2 = x0 && y1 ? s[i + sstride] : c;                                                                            \
            int v3 = x1 && y1 ? s[i + sstride + CN] : c;                                                                       \
            out |= (uint)cast15(v0 * w.s0 + v1 * w.s1 + v2 * w.s2 + v3 * w.s3) << (8 * k);                                     \
        }                                                                                                                      \
        return out;                                                                                                            \
    }

DEF_REMAP(1)
DEF_REMAP(2)
DEF_REMAP(3)

inline int3 affine_entry(global const int* t, int dw, int dh, int x, int y) {
    int X = wadd(t[2 * dw + y], t[x]) >> 5;
    int Y = wadd(t[2 * dw + dh + y], t[dw + x]) >> 5;
    return (int3)(clamp(X >> 5, -32768, 32767), clamp(Y >> 5, -32768, 32767), ((Y & 31) << 5) | (X & 31));
}

inline void store_c1(global uchar* d, uint v) {
    d[0] = (uchar)v;
}
inline void store_c2(global uchar* d, uint v) {
    vstore2(as_uchar4(v).s01, 0, d);
}
inline void store_c3(global uchar* d, uint v) {
    uchar4 b = as_uchar4(v);
    d[0] = b.s0;
    d[1] = b.s1;
    d[2] = b.s2;
}

#define DEF_REMAP_KERNELS(CN)                                                                                                  \
    kernel void remap_linear_u8_c##CN(global const uchar* src, int soff, int sstride, int sw, int sh, global const short* xy,  \
                                      int xyoff, int xystride, global const ushort* fr, int froff, int frstride,               \
                                      global uchar* dst, int doff, int dstride, int w, int h, global const short* wtab,        \
                                      uint bval) {                                                                             \
        int x = get_global_id(0), y = get_global_id(1);                                                                        \
        if (x >= w || y >= h) return;                                                                                          \
        short2 p = vload2(0, xy + xyoff + y * xystride + 2 * x);                                                               \
        int f = fr[froff + y * frstride + x] & 1023;                                                                           \
        store_c##CN(dst + doff + y * dstride + x * CN, remap_u8_c##CN(src, soff, sstride, sw, sh, p.x, p.y, vload4(f, wtab), bval)); \
    }                                                                                                                          \
    kernel void warp_affine_u8_c##CN(global const uchar* src, int soff, int sstride, int sw, int sh, global const int* tab,    \
                                     global uchar* dst, int doff, int dstride, int w, int h, global const short* wtab,         \
                                     uint bval) {                                                                              \
        int x = get_global_id(0), y = get_global_id(1);                                                                        \
        if (x >= w || y >= h) return;                                                                                          \
        int3 e = affine_entry(tab, w, h, x, y);                                                                                \
        store_c##CN(dst + doff + y * dstride + x * CN, remap_u8_c##CN(src, soff, sstride, sw, sh, e.x, e.y, vload4(e.z, wtab), bval)); \
    }

DEF_REMAP_KERNELS(1)
DEF_REMAP_KERNELS(2)
DEF_REMAP_KERNELS(3)

inline ushort remap_u16_c1(global const ushort* s, int soff, int sstride, int sw, int sh, int sx, int sy, float4 w, uint bval) {
    if ((uint)sx < (uint)max(sw - 1, 0) && (uint)sy < (uint)max(sh - 1, 0)) {
        global const ushort* p = s + soff + sy * sstride + sx;
        float s0 = (float)p[0] * w.s0;
        float s1 = (float)p[1] * w.s1;
        float s2 = (float)p[sstride] * w.s2;
        float s3 = (float)p[sstride + 1] * w.s3;
        return convert_ushort_sat_rte(((s0 + s1) + s2) + s3);
    }
    ushort c = (ushort)(bval & 0xFFFFu);
    if (sx >= sw || sx + 1 < 0 || sy >= sh || sy + 1 < 0) return c;
    bool x0 = (uint)sx < (uint)sw, x1 = (uint)(sx + 1) < (uint)sw, y0 = (uint)sy < (uint)sh, y1 = (uint)(sy + 1) < (uint)sh;
    int i = soff + sy * sstride + sx;
    float v0 = (float)(x0 && y0 ? s[i] : c);
    float v1 = (float)(x1 && y0 ? s[i + 1] : c);
    float v2 = (float)(x0 && y1 ? s[i + sstride] : c);
    float v3 = (float)(x1 && y1 ? s[i + sstride + 1] : c);
    return convert_ushort_sat_rte((((v0 * w.s0) + (v1 * w.s1)) + (v2 * w.s2)) + (v3 * w.s3));
}

kernel void remap_linear_u16_c1(global const ushort* src, int soff, int sstride, int sw, int sh, global const short* xy, int xyoff, int xystride,
                                global const ushort* fr, int froff, int frstride, global ushort* dst, int doff, int dstride, int w, int h,
                                global const float* wtab, uint bval) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    short2 p = vload2(0, xy + xyoff + y * xystride + 2 * x);
    int f = fr[froff + y * frstride + x] & 1023;
    dst[doff + y * dstride + x] = remap_u16_c1(src, soff, sstride, sw, sh, p.x, p.y, vload4(f, wtab), bval);
}

kernel void warp_affine_u16_c1(global const ushort* src, int soff, int sstride, int sw, int sh, global const int* tab, global ushort* dst, int doff,
                               int dstride, int w, int h, global const float* wtab, uint bval) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    int3 e = affine_entry(tab, w, h, x, y);
    dst[doff + y * dstride + x] = remap_u16_c1(src, soff, sstride, sw, sh, e.x, e.y, vload4(e.z, wtab), bval);
}
