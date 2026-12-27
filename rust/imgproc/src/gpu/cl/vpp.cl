// Ported from OpenCV 4.11.0 modules/imgproc/src/deriv.cpp, modules/imgproc/src/morph.dispatch.cpp, license: notices/opencv-derived-LICENSE

#pragma OPENCL FP_CONTRACT OFF

inline int mid_above(float r, float v) {
    uint rb = as_uint(r), vb = as_uint(v);
    ulong mr = (ulong)((rb & 0x7FFFFFu) | 0x800000u), mv = (ulong)((vb & 0x7FFFFFu) | 0x800000u);
    int er = (int)(rb >> 23) - 150, ev = (int)(vb >> 23) - 150;
    ulong a = (2UL * mr + 1UL) * (2UL * mr + 1UL);
    int d = 2 * er - 2 - ev;
    if (d >= 0) return 1;
    if (-d >= 40) return -1;
    ulong b = mv << -d;
    return a > b ? 1 : -1;
}

inline float sqrt_rn(float v) {
    if (v == 0.0f) return 0.0f;
    float r = sqrt(v);
    for (int k = 0; k < 6; ++k) {
        if (mid_above(r, v) < 0) {
            r = as_float(as_uint(r) + 1u);
            continue;
        }
        float p = as_float(as_uint(r) - 1u);
        if (mid_above(p, v) > 0) {
            r = p;
            continue;
        }
        break;
    }
    return r;
}

inline int refl101(int p, int len) {
    if (len == 1) return 0;
    while ((uint)p >= (uint)len) p = p < 0 ? -p : 2 * len - p - 2;
    return p;
}

#define TX 32
#define TY 8
#define RMAX 4
#define TS (TX + 2 * RMAX)

#define SOBEL(NAME, NXA, NYA, NXB, NYB) \
kernel __attribute__((reqd_work_group_size(TX, TY, 1))) void NAME(global const uchar* s, int soff, int sstride, int w, int h, \
        constant int* taps, float tthr, global const float* conf, int coff, int cstride, \
        int useconf, float cthr, global uchar* m, int moff, int mstride) { \
    local int T[(TY + 2 * RMAX) * TS]; \
    local int RA[(TY + 2 * RMAX) * TX], RC[(TY + 2 * RMAX) * TX]; \
    const int rx = max(NXA, NXB) / 2, ry = max(NYA, NYB) / 2; \
    int lx = get_local_id(0), ly = get_local_id(1); \
    int x0 = get_group_id(0) * TX, y0 = get_group_id(1) * TY; \
    int inner = x0 >= rx && x0 + TX + rx <= w && y0 >= ry && y0 + TY + ry <= h; \
    for (int ty = ly; ty < TY + 2 * ry; ty += TY) { \
        int sy = inner ? y0 - ry + ty : refl101(y0 - ry + ty, h); \
        global const uchar* row = s + soff + sy * sstride; \
        for (int tx = lx; tx < TX + 2 * rx; tx += TX) T[ty * TS + tx] = row[inner ? x0 - rx + tx : refl101(x0 - rx + tx, w)]; \
    } \
    barrier(CLK_LOCAL_MEM_FENCE); \
    for (int ty = ly; ty < TY + 2 * ry; ty += TY) { \
        int sa = 0, sc = 0; \
        _Pragma("unroll") for (int i = 0; i < NXA; ++i) sa += taps[i] * T[ty * TS + lx + rx - NXA / 2 + i]; \
        _Pragma("unroll") for (int i = 0; i < NXB; ++i) sc += taps[18 + i] * T[ty * TS + lx + rx - NXB / 2 + i]; \
        RA[ty * TX + lx] = sa; \
        RC[ty * TX + lx] = sc; \
    } \
    barrier(CLK_LOCAL_MEM_FENCE); \
    int x = x0 + lx, y = y0 + ly; \
    if (x >= w || y >= h) return; \
    int gx = 0, gy = 0; \
    _Pragma("unroll") for (int j = 0; j < NYA; ++j) gx += taps[9 + j] * RA[(ly + ry - NYA / 2 + j) * TX + lx]; \
    _Pragma("unroll") for (int j = 0; j < NYB; ++j) gy += taps[27 + j] * RC[(ly + ry - NYB / 2 + j) * TX + lx]; \
    float fx = (float)gx, fy = (float)gy; \
    float mag = sqrt_rn(fx * fx + fy * fy); \
    uchar t = mag <= tthr ? 255 : 0; \
    if (useconf && !(conf[coff + y * cstride + x] > cthr)) t = 0; \
    m[moff + y * mstride + x] = t; \
}

SOBEL(v_sobel1, 3, 1, 1, 3)
SOBEL(v_sobel3, 3, 3, 3, 3)
SOBEL(v_sobel5, 5, 5, 5, 5)
SOBEL(v_sobel7, 7, 7, 7, 7)
SOBEL(v_sobel9, 9, 9, 9, 9)
#undef SOBEL

#define OP(a, b) (dil ? max(a, b) : min(a, b))
kernel void v_morph(global const uchar* s, int soff, int sstride, global uchar* d, int doff, int dstride, int w, int h, int dil) {
    int x0 = get_global_id(0) * 8, y = get_global_id(1);
    if (x0 >= w || y >= h) return;
    uchar pad = dil ? 0 : 255;
    global const uchar* rc = s + soff + y * sstride;
    global const uchar* ru = s + soff + (y - 1) * sstride;
    global const uchar* rd = s + soff + (y + 1) * sstride;
    if (x0 + 8 <= w) {
        uchar8 c = vload8(0, rc + x0);
        uchar l = x0 > 0 ? rc[x0 - 1] : pad, r = x0 + 8 < w ? rc[x0 + 8] : pad;
        uchar8 o = OP(OP(c, (uchar8)(l, c.s0123, c.s456)), (uchar8)(c.s1234, c.s567, r));
        uchar8 up = y > 0 ? vload8(0, ru + x0) : (uchar8)pad, dn = y + 1 < h ? vload8(0, rd + x0) : (uchar8)pad;
        vstore8(OP(o, OP(up, dn)), 0, d + doff + y * dstride + x0);
        return;
    }
    for (int x = x0; x < w; ++x) {
        uchar o = rc[x];
        if (x > 0) o = OP(o, rc[x - 1]);
        if (x + 1 < w) o = OP(o, rc[x + 1]);
        if (y > 0) o = OP(o, ru[x]);
        if (y + 1 < h) o = OP(o, rd[x]);
        d[doff + y * dstride + x] = o;
    }
}
#undef OP
