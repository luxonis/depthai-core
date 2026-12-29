// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

#pragma OPENCL FP_CONTRACT OFF

inline int4 hrow_u8_c1(global const uchar* r, uint4 sx, int4 a0, int4 a1) {
    uchar2 p0 = vload2(0, r + sx.s0);
    uchar2 p1 = vload2(0, r + sx.s1);
    uchar2 p2 = vload2(0, r + sx.s2);
    uchar2 p3 = vload2(0, r + sx.s3);
    int4 v0 = (int4)(p0.s0, p1.s0, p2.s0, p3.s0);
    int4 v1 = (int4)(p0.s1, p1.s1, p2.s1, p3.s1);
    return mad24(v0, a0, mul24(v1, a1)) >> 4;
}

inline int4 hrow_u8_c2(global const uchar* r, uint2 sx, int4 a0, int4 a1) {
    uchar4 p0 = vload4(0, r + sx.s0);
    uchar4 p1 = vload4(0, r + sx.s1);
    int4 v0 = (int4)(p0.s0, p0.s1, p1.s0, p1.s1);
    int4 v1 = (int4)(p0.s2, p0.s3, p1.s2, p1.s3);
    return mad24(v0, a0, mul24(v1, a1)) >> 4;
}

inline void hrow_u8_c3_2(global const uchar* r, uint2 sx, int2 a0, int2 a1, int2* o0, int2* o1, int2* o2) {
    uchar4 q0 = vload4(0, r + sx.s0);
    uchar2 t0 = vload2(0, r + sx.s0 + 4);
    uchar4 q1 = vload4(0, r + sx.s1);
    uchar2 t1 = vload2(0, r + sx.s1 + 4);
    *o0 = mad24((int2)(q0.s0, q1.s0), a0, mul24((int2)(q0.s3, q1.s3), a1)) >> 4;
    *o1 = mad24((int2)(q0.s1, q1.s1), a0, mul24((int2)(t0.s0, t1.s0), a1)) >> 4;
    *o2 = mad24((int2)(q0.s2, q1.s2), a0, mul24((int2)(t0.s1, t1.s1), a1)) >> 4;
}

inline uchar4 vblend_u8_4(int4 h0, int4 h1, int b0, int b1) {
    return convert_uchar4(((mul24(h0, b0) >> 16) + (mul24(h1, b1) >> 16) + 2) >> 2);
}

inline uchar2 vblend_u8_2(int2 h0, int2 h1, int b0, int b1) {
    return convert_uchar2(((mul24(h0, b0) >> 16) + (mul24(h1, b1) >> 16) + 2) >> 2);
}

#define FILL_BG_U8_C1(dst, doff, dstride, x0, y0, ymax, w, bg)                              \
    do {                                                                                    \
        if ((x0) + 4 <= (w)) {                                                              \
            uchar4 bg4 = (uchar4)(bg);                                                      \
            for (int y = (y0); y < (ymax); y++) vstore4(bg4, 0, (dst) + (doff) + y * (dstride) + (x0)); \
        } else {                                                                            \
            for (int y = (y0); y < (ymax); y++)                                             \
                for (int x = (x0); x < (w); x++) (dst)[(doff) + y * (dstride) + x] = (bg);  \
        }                                                                                   \
    } while (0)

#define FILL_BG_U8_C2(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1)                                \
    do {                                                                                            \
        if ((x0) + 2 <= (w)) {                                                                      \
            uchar4 bg4 = (uchar4)(bg0, bg1, bg0, bg1);                                              \
            for (int y = (y0); y < (ymax); y++) vstore4(bg4, 0, (dst) + (doff) + y * (dstride) + (x0) * 2); \
        } else {                                                                                    \
            for (int y = (y0); y < (ymax); y++) {                                                   \
                global uchar* o = (dst) + (doff) + y * (dstride) + (x0) * 2;                        \
                o[0] = (bg0);                                                                       \
                o[1] = (bg1);                                                                       \
            }                                                                                       \
        }                                                                                           \
    } while (0)

#define FILL_BG_U8_C3(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1, bg2)   \
    do {                                                                    \
        if ((x0) + 2 <= (w)) {                                              \
            uchar4 v0 = (uchar4)(bg0, bg1, bg2, bg0);                       \
            uchar2 v1 = (uchar2)(bg1, bg2);                                 \
            for (int y = (y0); y < (ymax); y++) {                           \
                global uchar* o = (dst) + (doff) + y * (dstride) + (x0) * 3; \
                vstore4(v0, 0, o);                                          \
                vstore2(v1, 0, o + 4);                                      \
            }                                                               \
        } else {                                                            \
            for (int y = (y0); y < (ymax); y++) {                           \
                global uchar* o = (dst) + (doff) + y * (dstride) + (x0) * 3; \
                o[0] = (bg0);                                               \
                o[1] = (bg1);                                               \
                o[2] = (bg2);                                               \
            }                                                               \
        }                                                                   \
    } while (0)

#define FILL_BG_U16_C1(dst, doff, dstride, x0, y0, ymax, w, bg)                             \
    do {                                                                                    \
        if ((x0) + 4 <= (w)) {                                                              \
            ushort4 bg4 = (ushort4)(bg);                                                    \
            for (int y = (y0); y < (ymax); y++) vstore4(bg4, 0, (dst) + (doff) + y * (dstride) + (x0)); \
        } else {                                                                            \
            for (int y = (y0); y < (ymax); y++)                                             \
                for (int x = (x0); x < (w); x++) (dst)[(doff) + y * (dstride) + x] = (bg);  \
        }                                                                                   \
    } while (0)

kernel void resize_linear_u8_c1(global const uchar* src, int soff, int sstride, global const uint* t, int xo, int ao, int yo,
                                global uchar* dst, int doff, int dstride, int w, int h, int ox, int oy, int cw, int ch, int xmax,
                                uint bval) {
    int x0 = get_global_id(0) * 4, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    uchar bg = (uchar)bval;
    if (x0 + 4 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C1(dst, doff, dstride, x0, y0, ymax, w, bg);
        return;
    }
    global const uchar* sbase = src + soff;
    if (x0 >= ox && x0 + 4 <= ox + xmax && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        uint4 sx = vload4(0, t + xo + rx), a = vload4(0, t + ao + rx);
        int4 a0 = convert_int4(a & 0xFFFFu), a1 = convert_int4(a >> 16);
        int psy0 = -1, psy1 = -1;
        int4 h0 = (int4)(0), h1 = (int4)(0);
        for (int dy = 0; dy < 4; dy++) {
            int y = ry + dy;
            int sy0 = (int)t[yo + y], sy1 = (int)t[yo + ch + y];
            uint b = t[yo + 2 * ch + y];
            int b0 = (int)(b & 0xFFFFu), b1 = (int)(b >> 16);
            if (sy0 == psy0 && sy1 == psy1) {
            } else if (sy0 == psy1) {
                h0 = h1;
                h1 = (sy1 == sy0) ? h0 : hrow_u8_c1(sbase + sy1 * sstride, sx, a0, a1);
            } else {
                h0 = hrow_u8_c1(sbase + sy0 * sstride, sx, a0, a1);
                h1 = (sy1 == sy0) ? h0 : hrow_u8_c1(sbase + sy1 * sstride, sx, a0, a1);
            }
            psy0 = sy0;
            psy1 = sy1;
            vstore4(vblend_u8_4(h0, h1, b0, b1), 0, dst + doff + (y0 + dy) * dstride + x0);
        }
        return;
    }
    int xend = min(x0 + 4, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) drow[x] = bg;
            continue;
        }
        int ry = y - oy;
        uint b = t[yo + 2 * ch + ry];
        int b0 = (int)(b & 0xFFFFu), b1 = (int)(b >> 16);
        global const uchar* r0 = sbase + (int)t[yo + ry] * sstride;
        global const uchar* r1 = sbase + (int)t[yo + ch + ry] * sstride;
        for (int x = x0; x < xend; x++) {
            if (x < ox || x >= ox + cw) {
                drow[x] = bg;
                continue;
            }
            int rx = x - ox;
            uint a = t[ao + rx];
            int a0 = (int)(a & 0xFFFFu), a1 = (int)(a >> 16), sx = (int)t[xo + rx];
            int h0 = rx < xmax ? (r0[sx] * a0 + r0[sx + 1] * a1) >> 4 : r0[sx] << 7;
            int h1 = rx < xmax ? (r1[sx] * a0 + r1[sx + 1] * a1) >> 4 : r1[sx] << 7;
            drow[x] = (uchar)((((b0 * h0) >> 16) + ((b1 * h1) >> 16) + 2) >> 2);
        }
    }
}

kernel void resize_linear_u8_c2(global const uchar* src, int soff, int sstride, global const uint* t, int xo, int ao, int yo,
                                global uchar* dst, int doff, int dstride, int w, int h, int ox, int oy, int cw, int ch, int xmax,
                                uint bval) {
    int x0 = get_global_id(0) * 2, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    uchar bg0 = (uchar)bval, bg1 = (uchar)(bval >> 8);
    if (x0 + 2 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C2(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1);
        return;
    }
    global const uchar* sbase = src + soff;
    if (x0 >= ox && x0 + 2 <= ox + xmax && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        uint2 sx = vload2(0, t + xo + rx) * 2u, a = vload2(0, t + ao + rx);
        int a00 = (int)(a.s0 & 0xFFFFu), a01 = (int)(a.s0 >> 16), a10 = (int)(a.s1 & 0xFFFFu), a11 = (int)(a.s1 >> 16);
        int4 a0 = (int4)(a00, a00, a10, a10), a1 = (int4)(a01, a01, a11, a11);
        int psy0 = -1, psy1 = -1;
        int4 h0 = (int4)(0), h1 = (int4)(0);
        for (int dy = 0; dy < 4; dy++) {
            int y = ry + dy;
            int sy0 = (int)t[yo + y], sy1 = (int)t[yo + ch + y];
            uint b = t[yo + 2 * ch + y];
            int b0 = (int)(b & 0xFFFFu), b1 = (int)(b >> 16);
            if (sy0 == psy0 && sy1 == psy1) {
            } else if (sy0 == psy1) {
                h0 = h1;
                h1 = (sy1 == sy0) ? h0 : hrow_u8_c2(sbase + sy1 * sstride, sx, a0, a1);
            } else {
                h0 = hrow_u8_c2(sbase + sy0 * sstride, sx, a0, a1);
                h1 = (sy1 == sy0) ? h0 : hrow_u8_c2(sbase + sy1 * sstride, sx, a0, a1);
            }
            psy0 = sy0;
            psy1 = sy1;
            vstore4(vblend_u8_4(h0, h1, b0, b1), 0, dst + doff + (y0 + dy) * dstride + x0 * 2);
        }
        return;
    }
    int xend = min(x0 + 2, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) {
                drow[x * 2] = bg0;
                drow[x * 2 + 1] = bg1;
            }
            continue;
        }
        int ry = y - oy;
        uint b = t[yo + 2 * ch + ry];
        int b0 = (int)(b & 0xFFFFu), b1 = (int)(b >> 16);
        global const uchar* r0 = sbase + (int)t[yo + ry] * sstride;
        global const uchar* r1 = sbase + (int)t[yo + ch + ry] * sstride;
        for (int x = x0; x < xend; x++) {
            global uchar* o = drow + x * 2;
            if (x < ox || x >= ox + cw) {
                o[0] = bg0;
                o[1] = bg1;
                continue;
            }
            int rx = x - ox;
            uint a = t[ao + rx];
            int a0 = (int)(a & 0xFFFFu), a1 = (int)(a >> 16), sx = (int)t[xo + rx] * 2;
            for (int k = 0; k < 2; k++) {
                int h0 = rx < xmax ? (r0[sx + k] * a0 + r0[sx + k + 2] * a1) >> 4 : r0[sx + k] << 7;
                int h1 = rx < xmax ? (r1[sx + k] * a0 + r1[sx + k + 2] * a1) >> 4 : r1[sx + k] << 7;
                o[k] = (uchar)((((b0 * h0) >> 16) + ((b1 * h1) >> 16) + 2) >> 2);
            }
        }
    }
}

kernel void resize_linear_u8_c3(global const uchar* src, int soff, int sstride, global const uint* t, int xo, int ao, int yo,
                                global uchar* dst, int doff, int dstride, int w, int h, int ox, int oy, int cw, int ch, int xmax,
                                uint bval) {
    int x0 = get_global_id(0) * 2, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    uchar bg0 = (uchar)bval, bg1 = (uchar)(bval >> 8), bg2 = (uchar)(bval >> 16);
    if (x0 + 2 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C3(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1, bg2);
        return;
    }
    global const uchar* sbase = src + soff;
    if (x0 >= ox && x0 + 2 <= ox + xmax && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        uint2 sx = vload2(0, t + xo + rx) * 3u, a = vload2(0, t + ao + rx);
        int2 a0 = convert_int2(a & 0xFFFFu), a1 = convert_int2(a >> 16);
        int psy0 = -1, psy1 = -1;
        int2 h00 = (int2)(0), h01 = (int2)(0), h02 = (int2)(0);
        int2 h10 = (int2)(0), h11 = (int2)(0), h12 = (int2)(0);
        for (int dy = 0; dy < 4; dy++) {
            int y = ry + dy;
            int sy0 = (int)t[yo + y], sy1 = (int)t[yo + ch + y];
            uint b = t[yo + 2 * ch + y];
            int b0 = (int)(b & 0xFFFFu), b1 = (int)(b >> 16);
            if (sy0 == psy0 && sy1 == psy1) {
            } else if (sy0 == psy1) {
                h00 = h10;
                h01 = h11;
                h02 = h12;
                if (sy1 != sy0) hrow_u8_c3_2(sbase + sy1 * sstride, sx, a0, a1, &h10, &h11, &h12);
            } else {
                hrow_u8_c3_2(sbase + sy0 * sstride, sx, a0, a1, &h00, &h01, &h02);
                if (sy1 == sy0) {
                    h10 = h00;
                    h11 = h01;
                    h12 = h02;
                } else {
                    hrow_u8_c3_2(sbase + sy1 * sstride, sx, a0, a1, &h10, &h11, &h12);
                }
            }
            psy0 = sy0;
            psy1 = sy1;
            uchar2 c0 = vblend_u8_2(h00, h10, b0, b1), c1 = vblend_u8_2(h01, h11, b0, b1), c2 = vblend_u8_2(h02, h12, b0, b1);
            global uchar* o = dst + doff + (y0 + dy) * dstride + x0 * 3;
            vstore4((uchar4)(c0.s0, c1.s0, c2.s0, c0.s1), 0, o);
            vstore2((uchar2)(c1.s1, c2.s1), 0, o + 4);
        }
        return;
    }
    int xend = min(x0 + 2, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) {
                drow[x * 3] = bg0;
                drow[x * 3 + 1] = bg1;
                drow[x * 3 + 2] = bg2;
            }
            continue;
        }
        int ry = y - oy;
        uint b = t[yo + 2 * ch + ry];
        int b0 = (int)(b & 0xFFFFu), b1 = (int)(b >> 16);
        global const uchar* r0 = sbase + (int)t[yo + ry] * sstride;
        global const uchar* r1 = sbase + (int)t[yo + ch + ry] * sstride;
        for (int x = x0; x < xend; x++) {
            global uchar* o = drow + x * 3;
            if (x < ox || x >= ox + cw) {
                o[0] = bg0;
                o[1] = bg1;
                o[2] = bg2;
                continue;
            }
            int rx = x - ox;
            uint a = t[ao + rx];
            int a0 = (int)(a & 0xFFFFu), a1 = (int)(a >> 16), sx = (int)t[xo + rx] * 3;
            for (int k = 0; k < 3; k++) {
                int h0 = rx < xmax ? (r0[sx + k] * a0 + r0[sx + k + 3] * a1) >> 4 : r0[sx + k] << 7;
                int h1 = rx < xmax ? (r1[sx + k] * a0 + r1[sx + k + 3] * a1) >> 4 : r1[sx + k] << 7;
                o[k] = (uchar)((((b0 * h0) >> 16) + ((b1 * h1) >> 16) + 2) >> 2);
            }
        }
    }
}

kernel void resize_area2_u8_c1(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h,
                               int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 4, y0 = get_global_id(1) * 2;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 2, h);
    uchar bg = (uchar)bval;
    if (x0 + 4 <= ox || x0 >= ox + cw || y0 + 2 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C1(dst, doff, dstride, x0, y0, ymax, w, bg);
        return;
    }
    if (x0 >= ox && x0 + 4 <= ox + cw && y0 >= oy && y0 + 2 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 2; dy++) {
            global const uchar* r0 = src + soff + 2 * (ry + dy) * sstride + 2 * rx;
            uchar8 a = vload8(0, r0), b = vload8(0, r0 + sstride);
            uint4 s = convert_uint4(a.even) + convert_uint4(a.odd) + convert_uint4(b.even) + convert_uint4(b.odd);
            vstore4(convert_uchar4((s + 2u) >> 2), 0, dst + doff + (y0 + dy) * dstride + x0);
        }
        return;
    }
    int xend = min(x0 + 4, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) drow[x] = bg;
            continue;
        }
        global const uchar* r0 = src + soff + 2 * (y - oy) * sstride;
        for (int x = x0; x < xend; x++) {
            if (x < ox || x >= ox + cw) {
                drow[x] = bg;
                continue;
            }
            int sx = 2 * (x - ox);
            drow[x] = (uchar)((r0[sx] + r0[sx + 1] + r0[sx + sstride] + r0[sx + sstride + 1] + 2) >> 2);
        }
    }
}

kernel void resize_area2_u8_c2(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h,
                               int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 2, y0 = get_global_id(1) * 2;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 2, h);
    uchar bg0 = (uchar)bval, bg1 = (uchar)(bval >> 8);
    if (x0 + 2 <= ox || x0 >= ox + cw || y0 + 2 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C2(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1);
        return;
    }
    if (x0 >= ox && x0 + 2 <= ox + cw && y0 >= oy && y0 + 2 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 2; dy++) {
            global const uchar* r0 = src + soff + 2 * (ry + dy) * sstride + 4 * rx;
            uchar8 a = vload8(0, r0), b = vload8(0, r0 + sstride);
            uint4 s = convert_uint4((uchar4)(a.s01, a.s45)) + convert_uint4((uchar4)(a.s23, a.s67))
                    + convert_uint4((uchar4)(b.s01, b.s45)) + convert_uint4((uchar4)(b.s23, b.s67));
            vstore4(convert_uchar4((s + 1u + ((s >> 2) & 1u)) >> 2), 0, dst + doff + (y0 + dy) * dstride + x0 * 2);
        }
        return;
    }
    int xend = min(x0 + 2, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) {
                drow[x * 2] = bg0;
                drow[x * 2 + 1] = bg1;
            }
            continue;
        }
        global const uchar* r0 = src + soff + 2 * (y - oy) * sstride;
        for (int x = x0; x < xend; x++) {
            global uchar* o = drow + x * 2;
            if (x < ox || x >= ox + cw) {
                o[0] = bg0;
                o[1] = bg1;
                continue;
            }
            int sx = 4 * (x - ox);
            for (int k = 0; k < 2; k++) {
                int s = r0[sx + k] + r0[sx + k + 2] + r0[sx + k + sstride] + r0[sx + k + sstride + 2];
                o[k] = (uchar)((s + 1 + ((s >> 2) & 1)) >> 2);
            }
        }
    }
}

kernel void resize_area2_u8_c3(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h,
                               int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 2, y0 = get_global_id(1) * 2;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 2, h);
    uchar bg0 = (uchar)bval, bg1 = (uchar)(bval >> 8), bg2 = (uchar)(bval >> 16);
    if (x0 + 2 <= ox || x0 >= ox + cw || y0 + 2 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C3(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1, bg2);
        return;
    }
    if (x0 >= ox && x0 + 2 <= ox + cw && y0 >= oy && y0 + 2 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 2; dy++) {
            global const uchar* r0 = src + soff + 2 * (ry + dy) * sstride + 6 * rx;
            global const uchar* r1 = r0 + sstride;
            uchar8 a0 = vload8(0, r0), b0 = vload8(0, r1);
            uchar4 a1 = vload4(0, r0 + 8), b1 = vload4(0, r1 + 8);
            uint4 s0 = convert_uint4((uchar4)(a0.s0, a0.s1, a0.s2, a0.s6)) + convert_uint4((uchar4)(a0.s3, a0.s4, a0.s5, a1.s1))
                     + convert_uint4((uchar4)(b0.s0, b0.s1, b0.s2, b0.s6)) + convert_uint4((uchar4)(b0.s3, b0.s4, b0.s5, b1.s1));
            uint2 s1 = convert_uint2((uchar2)(a0.s7, a1.s0)) + convert_uint2((uchar2)(a1.s2, a1.s3))
                     + convert_uint2((uchar2)(b0.s7, b1.s0)) + convert_uint2((uchar2)(b1.s2, b1.s3));
            global uchar* o = dst + doff + (y0 + dy) * dstride + x0 * 3;
            vstore4(convert_uchar4((s0 + 2u) >> 2), 0, o);
            vstore2(convert_uchar2((s1 + 2u) >> 2), 0, o + 4);
        }
        return;
    }
    int xend = min(x0 + 2, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) {
                drow[x * 3] = bg0;
                drow[x * 3 + 1] = bg1;
                drow[x * 3 + 2] = bg2;
            }
            continue;
        }
        global const uchar* r0 = src + soff + 2 * (y - oy) * sstride;
        for (int x = x0; x < xend; x++) {
            global uchar* o = drow + x * 3;
            if (x < ox || x >= ox + cw) {
                o[0] = bg0;
                o[1] = bg1;
                o[2] = bg2;
                continue;
            }
            int sx = 6 * (x - ox);
            for (int k = 0; k < 3; k++) {
                o[k] = (uchar)((r0[sx + k] + r0[sx + k + 3] + r0[sx + k + sstride] + r0[sx + k + sstride + 3] + 2) >> 2);
            }
        }
    }
}

inline float4 hrow_u16_c1(global const ushort* r, uint4 sx, float4 a0, float4 a1) {
    ushort2 p0 = vload2(0, r + sx.s0), p1 = vload2(0, r + sx.s1), p2 = vload2(0, r + sx.s2), p3 = vload2(0, r + sx.s3);
    return (float4)(p0.s0, p1.s0, p2.s0, p3.s0) * a0 + (float4)(p0.s1, p1.s1, p2.s1, p3.s1) * a1;
}

kernel void resize_linear_u16_c1(global const ushort* src, int soff, int sstride, global const uint* t, int xo, int ao, int yo,
                                 global ushort* dst, int doff, int dstride, int w, int h, int ox, int oy, int cw, int ch, int xmax,
                                 uint bval) {
    int x0 = get_global_id(0) * 4, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    ushort bg = (ushort)bval;
    if (x0 + 4 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U16_C1(dst, doff, dstride, x0, y0, ymax, w, bg);
        return;
    }
    global const ushort* sbase = src + soff;
    if (x0 >= ox && x0 + 4 <= ox + xmax && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        uint4 sx = vload4(0, t + xo + rx), w01 = vload4(0, t + ao + 2 * rx), w23 = vload4(0, t + ao + 2 * rx + 4);
        float4 a0 = as_float4((uint4)(w01.s0, w01.s2, w23.s0, w23.s2));
        float4 a1 = as_float4((uint4)(w01.s1, w01.s3, w23.s1, w23.s3));
        int psy0 = -1, psy1 = -1;
        float4 h0 = (float4)(0.0f), h1 = (float4)(0.0f);
        for (int dy = 0; dy < 4; dy++) {
            int y = ry + dy;
            int sy0 = (int)t[yo + y], sy1 = (int)t[yo + ch + y];
            float b0 = as_float(t[yo + 2 * ch + 2 * y]), b1 = as_float(t[yo + 2 * ch + 2 * y + 1]);
            if (sy0 == psy0 && sy1 == psy1) {
            } else if (sy0 == psy1) {
                h0 = h1;
                h1 = (sy1 == sy0) ? h0 : hrow_u16_c1(sbase + sy1 * sstride, sx, a0, a1);
            } else {
                h0 = hrow_u16_c1(sbase + sy0 * sstride, sx, a0, a1);
                h1 = (sy1 == sy0) ? h0 : hrow_u16_c1(sbase + sy1 * sstride, sx, a0, a1);
            }
            psy0 = sy0;
            psy1 = sy1;
            vstore4(convert_ushort4_sat_rte(h0 * b0 + h1 * b1), 0, dst + doff + (y0 + dy) * dstride + x0);
        }
        return;
    }
    int xend = min(x0 + 4, w);
    for (int y = y0; y < ymax; y++) {
        global ushort* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) drow[x] = bg;
            continue;
        }
        int ry = y - oy;
        float b0 = as_float(t[yo + 2 * ch + 2 * ry]), b1 = as_float(t[yo + 2 * ch + 2 * ry + 1]);
        global const ushort* r0 = sbase + (int)t[yo + ry] * sstride;
        global const ushort* r1 = sbase + (int)t[yo + ch + ry] * sstride;
        for (int x = x0; x < xend; x++) {
            if (x < ox || x >= ox + cw) {
                drow[x] = bg;
                continue;
            }
            int rx = x - ox, sx = (int)t[xo + rx];
            float a0 = as_float(t[ao + 2 * rx]), a1 = as_float(t[ao + 2 * rx + 1]);
            float h0 = rx < xmax ? (float)r0[sx] * a0 + (float)r0[sx + 1] * a1 : (float)r0[sx];
            float h1 = rx < xmax ? (float)r1[sx] * a0 + (float)r1[sx + 1] * a1 : (float)r1[sx];
            drow[x] = convert_ushort_sat_rte(h0 * b0 + h1 * b1);
        }
    }
}

kernel void resize_area2_u16_c1(global const ushort* src, int soff, int sstride, global ushort* dst, int doff, int dstride, int w, int h,
                                int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 4, y0 = get_global_id(1) * 2;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 2, h);
    ushort bg = (ushort)bval;
    if (x0 + 4 <= ox || x0 >= ox + cw || y0 + 2 <= oy || y0 >= oy + ch) {
        FILL_BG_U16_C1(dst, doff, dstride, x0, y0, ymax, w, bg);
        return;
    }
    if (x0 >= ox && x0 + 4 <= ox + cw && y0 >= oy && y0 + 2 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 2; dy++) {
            global const ushort* r0 = src + soff + 2 * (ry + dy) * sstride + 2 * rx;
            ushort8 a = vload8(0, r0), b = vload8(0, r0 + sstride);
            uint4 s = convert_uint4(a.even) + convert_uint4(a.odd) + convert_uint4(b.even) + convert_uint4(b.odd);
            vstore4(convert_ushort4((s + 2u) >> 2), 0, dst + doff + (y0 + dy) * dstride + x0);
        }
        return;
    }
    int xend = min(x0 + 4, w);
    for (int y = y0; y < ymax; y++) {
        global ushort* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) drow[x] = bg;
            continue;
        }
        global const ushort* r0 = src + soff + 2 * (y - oy) * sstride;
        for (int x = x0; x < xend; x++) {
            if (x < ox || x >= ox + cw) {
                drow[x] = bg;
                continue;
            }
            int sx = 2 * (x - ox);
            drow[x] = (ushort)(((uint)r0[sx] + r0[sx + 1] + r0[sx + sstride] + r0[sx + sstride + 1] + 2u) >> 2);
        }
    }
}

kernel void resize_copy_u8_c1(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h,
                              int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 4, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    uchar bg = (uchar)bval;
    if (x0 + 4 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C1(dst, doff, dstride, x0, y0, ymax, w, bg);
        return;
    }
    if (x0 >= ox && x0 + 4 <= ox + cw && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 4; dy++) vstore4(vload4(0, src + soff + (ry + dy) * sstride + rx), 0, dst + doff + (y0 + dy) * dstride + x0);
        return;
    }
    int xend = min(x0 + 4, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) drow[x] = bg;
            continue;
        }
        global const uchar* srow = src + soff + (y - oy) * sstride;
        for (int x = x0; x < xend; x++) drow[x] = (x < ox || x >= ox + cw) ? bg : srow[x - ox];
    }
}

kernel void resize_copy_u8_c2(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h,
                              int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 2, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    uchar bg0 = (uchar)bval, bg1 = (uchar)(bval >> 8);
    if (x0 + 2 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C2(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1);
        return;
    }
    if (x0 >= ox && x0 + 2 <= ox + cw && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 4; dy++) vstore4(vload4(0, src + soff + (ry + dy) * sstride + rx * 2), 0, dst + doff + (y0 + dy) * dstride + x0 * 2);
        return;
    }
    int xend = min(x0 + 2, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) {
                drow[x * 2] = bg0;
                drow[x * 2 + 1] = bg1;
            }
            continue;
        }
        global const uchar* srow = src + soff + (y - oy) * sstride;
        for (int x = x0; x < xend; x++) {
            global uchar* o = drow + x * 2;
            if (x < ox || x >= ox + cw) {
                o[0] = bg0;
                o[1] = bg1;
            } else {
                int sx = (x - ox) * 2;
                o[0] = srow[sx];
                o[1] = srow[sx + 1];
            }
        }
    }
}

kernel void resize_copy_u8_c3(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h,
                              int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 2, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    uchar bg0 = (uchar)bval, bg1 = (uchar)(bval >> 8), bg2 = (uchar)(bval >> 16);
    if (x0 + 2 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U8_C3(dst, doff, dstride, x0, y0, ymax, w, bg0, bg1, bg2);
        return;
    }
    if (x0 >= ox && x0 + 2 <= ox + cw && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 4; dy++) {
            global const uchar* s = src + soff + (ry + dy) * sstride + rx * 3;
            global uchar* o = dst + doff + (y0 + dy) * dstride + x0 * 3;
            vstore4(vload4(0, s), 0, o);
            vstore2(vload2(0, s + 4), 0, o + 4);
        }
        return;
    }
    int xend = min(x0 + 2, w);
    for (int y = y0; y < ymax; y++) {
        global uchar* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) {
                drow[x * 3] = bg0;
                drow[x * 3 + 1] = bg1;
                drow[x * 3 + 2] = bg2;
            }
            continue;
        }
        global const uchar* srow = src + soff + (y - oy) * sstride;
        for (int x = x0; x < xend; x++) {
            global uchar* o = drow + x * 3;
            if (x < ox || x >= ox + cw) {
                o[0] = bg0;
                o[1] = bg1;
                o[2] = bg2;
            } else {
                int sx = (x - ox) * 3;
                o[0] = srow[sx];
                o[1] = srow[sx + 1];
                o[2] = srow[sx + 2];
            }
        }
    }
}

kernel void resize_copy_u16_c1(global const ushort* src, int soff, int sstride, global ushort* dst, int doff, int dstride, int w, int h,
                               int ox, int oy, int cw, int ch, uint bval) {
    int x0 = get_global_id(0) * 4, y0 = get_global_id(1) * 4;
    if (x0 >= w || y0 >= h) return;
    int ymax = min(y0 + 4, h);
    ushort bg = (ushort)bval;
    if (x0 + 4 <= ox || x0 >= ox + cw || y0 + 4 <= oy || y0 >= oy + ch) {
        FILL_BG_U16_C1(dst, doff, dstride, x0, y0, ymax, w, bg);
        return;
    }
    if (x0 >= ox && x0 + 4 <= ox + cw && y0 >= oy && y0 + 4 <= oy + ch) {
        int rx = x0 - ox, ry = y0 - oy;
        for (int dy = 0; dy < 4; dy++) vstore4(vload4(0, src + soff + (ry + dy) * sstride + rx), 0, dst + doff + (y0 + dy) * dstride + x0);
        return;
    }
    int xend = min(x0 + 4, w);
    for (int y = y0; y < ymax; y++) {
        global ushort* drow = dst + doff + y * dstride;
        if (y < oy || y >= oy + ch) {
            for (int x = x0; x < xend; x++) drow[x] = bg;
            continue;
        }
        global const ushort* srow = src + soff + (y - oy) * sstride;
        for (int x = x0; x < xend; x++) drow[x] = (x < ox || x >= ox + cw) ? bg : srow[x - ox];
    }
}
