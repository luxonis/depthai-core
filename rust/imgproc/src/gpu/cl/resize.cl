// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

#pragma OPENCL FP_CONTRACT OFF

#define DEF_RESIZE(CN)                                                                                                                 \
    kernel void resize_linear_u8_c##CN(global const uchar* src, int soff, int sstride, global const uint* t, int xo, int ao, int yo,  \
                                       global uchar* dst, int doff, int dstride, int w, int h, int xmax) {                            \
        int x = get_global_id(0), y = get_global_id(1);                                                                                \
        if (x >= w || y >= h) return;                                                                                                  \
        uint a = t[ao + x], b = t[yo + 2 * h + y];                                                                                     \
        int a0 = (short)(a & 0xFFFFu), a1 = (short)(a >> 16), b0 = (short)(b & 0xFFFFu), b1 = (short)(b >> 16);                        \
        int sx = (int)t[xo + x] * CN;                                                                                                  \
        global const uchar* r0 = src + soff + (int)t[yo + y] * sstride + sx;                                                           \
        global const uchar* r1 = src + soff + (int)t[yo + h + y] * sstride + sx;                                                       \
        global uchar* o = dst + doff + y * dstride + x * CN;                                                                           \
        for (int k = 0; k < CN; k++) {                                                                                                 \
            int h0 = x < xmax ? (r0[k] * a0 + r0[k + CN] * a1) >> 4 : r0[k] << 7;                                                      \
            int h1 = x < xmax ? (r1[k] * a0 + r1[k + CN] * a1) >> 4 : r1[k] << 7;                                                      \
            short v = (short)(((b0 * h0) >> 16) + ((b1 * h1) >> 16) + 2);                                                              \
            o[k] = (uchar)(v >> 2);                                                                                                    \
        }                                                                                                                              \
    }

DEF_RESIZE(1)
DEF_RESIZE(2)
DEF_RESIZE(3)

kernel void resize_area2_u8(global const uchar* src, int soff, int sstride, global uchar* dst, int doff, int dstride, int w, int h, int cn) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    global const uchar* r0 = src + soff + 2 * y * sstride + 2 * x * cn;
    global uchar* o = dst + doff + y * dstride + x * cn;
    for (int k = 0; k < cn; k++) {
        int s = r0[k] + r0[k + cn] + r0[k + sstride] + r0[k + sstride + cn];
        o[k] = (uchar)((s + (cn == 2 ? 1 + ((s >> 2) & 1) : 2)) >> 2);
    }
}

kernel void resize_linear_u16_c1(global const ushort* src, int soff, int sstride, global const uint* t, int xo, int ao, int yo, global ushort* dst,
                                 int doff, int dstride, int w, int h, int xmax) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    int sx = (int)t[xo + x];
    float a0 = as_float(t[ao + 2 * x]), a1 = as_float(t[ao + 2 * x + 1]);
    float b0 = as_float(t[yo + 2 * h + 2 * y]), b1 = as_float(t[yo + 2 * h + 2 * y + 1]);
    global const ushort* r0 = src + soff + (int)t[yo + y] * sstride + sx;
    global const ushort* r1 = src + soff + (int)t[yo + h + y] * sstride + sx;
    float h0 = x < xmax ? (float)r0[0] * a0 + (float)r0[1] * a1 : (float)r0[0];
    float h1 = x < xmax ? (float)r1[0] * a0 + (float)r1[1] * a1 : (float)r1[0];
    dst[doff + y * dstride + x] = convert_ushort_sat_rte(h0 * b0 + h1 * b1);
}

kernel void resize_area2_u16_c1(global const ushort* src, int soff, int sstride, global ushort* dst, int doff, int dstride, int w, int h) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    global const ushort* r0 = src + soff + 2 * y * sstride + 2 * x;
    uint s = (uint)r0[0] + r0[1] + r0[sstride] + r0[sstride + 1];
    dst[doff + y * dstride + x] = (ushort)((s + 2) >> 2);
}
