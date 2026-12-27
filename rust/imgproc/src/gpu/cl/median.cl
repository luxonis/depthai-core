// Ported from OpenCV 4.11.0 modules/imgproc/src/median_blur.dispatch.cpp, license: notices/opencv-derived-LICENSE

#define S2(a, b) { TV t_ = min(a, b); b = max(a, b); a = t_; }
#define SORT3(a, b, c) S2(a, b) S2(b, c) S2(a, b)
#define SORT5(w0, w1, w2, w3, w4) S2(w0, w1) S2(w3, w4) S2(w2, w4) S2(w2, w3) S2(w1, w4) S2(w0, w3) S2(w0, w2) S2(w1, w3) S2(w1, w2)
#define MED3(a, b, c) max(min(a, b), min(max(a, b), c))

#if V == 1
#define ROWPTR(y) (s + soff + clamp((y), 0, h - 1) * sstride)
#define LOAD3(y, a, b, c) { global const T* p_ = ROWPTR(y); a = p_[clamp(x0 - 1, 0, w - 1)]; b = p_[x0]; c = p_[min(x0 + 1, w - 1)]; }
#define LOAD5(y, a, b, c, d, e) { global const T* p_ = ROWPTR(y); a = p_[max(x0 - 2, 0)]; b = p_[max(x0 - 1, 0)]; c = p_[x0]; \
    d = p_[min(x0 + 1, w - 1)]; e = p_[min(x0 + 2, w - 1)]; }
#define STORE(v, y) d[doff + (y) * dstride + x0] = v
#else
#define ROWPTR(y) (s + soff + clamp((y), 0, h - 1) * sstride + x0)
#define WIDE(y) CAT(vload, 8)(0, ROWPTR(y) - 2)
#define LOAD3(y, a, b, c) { TW q_ = WIDE(y); a = q_.s1234; b = q_.s2345; c = q_.s3456; }
#define LOAD5(y, a, b, c, d, e) { TW q_ = WIDE(y); a = q_.s0123; b = q_.s1234; c = q_.s2345; d = q_.s3456; e = q_.s4567; }
#define STORE(v, y) vstore4(v, 0, d + doff + (y) * dstride + x0)
#endif

#define ROW5(y, n) TV n##0, n##1, n##2, n##3, n##4; LOAD5(y, n##0, n##1, n##2, n##3, n##4) SORT5(n##0, n##1, n##2, n##3, n##4)
#define ROW3(y, n) TV n##0, n##1, n##2; LOAD3(y, n##0, n##1, n##2) SORT3(n##0, n##1, n##2)

#define MERGE5(a, b, o) TV o##0 = a##0, o##1 = a##1, o##2 = a##2, o##3 = a##3, o##4 = a##4, o##5 = b##0, o##6 = b##1, \
    o##7 = b##2, o##8 = b##3, o##9 = b##4; \
    S2(o##0, o##5) S2(o##4, o##9) S2(o##4, o##5) S2(o##2, o##7) S2(o##2, o##4) S2(o##7, o##5) S2(o##1, o##6) S2(o##3, o##8) \
    S2(o##3, o##6) S2(o##1, o##2) S2(o##3, o##4) S2(o##6, o##7) S2(o##8, o##5) \
    { TV m_ = o##5; o##5 = o##6; o##6 = o##7; o##7 = o##8; o##8 = m_; }

#define RANKS(a, b, r) TV r##0, r##1, r##2, r##3, r##4, r##5; { \
    TV w0 = a##0, w1 = a##1, w2 = a##2, w3 = a##3, w4 = a##4, w5 = a##5, w6 = a##6, w7 = a##7, w8 = a##8, w9 = a##9; \
    TV w10 = b##0, w11 = b##1, w12 = b##2, w13 = b##3, w14 = b##4, w15 = b##5, w16 = b##6, w17 = b##7, w18 = b##8, w19 = b##9; \
    w10 = max(w0, w10); w8 = min(w8, w18); S2(w8, w10) S2(w4, w14) w8 = max(w4, w8); w14 = min(w14, w10); \
    w12 = max(w2, w12); w6 = min(w6, w16); S2(w6, w12) w8 = max(w6, w8); S2(w12, w14) \
    w11 = max(w1, w11); w9 = min(w9, w19); S2(w9, w11) S2(w5, w15) w9 = max(w5, w9); w15 = min(w15, w11); \
    w13 = max(w3, w13); w7 = min(w7, w17); S2(w7, w13) S2(w7, w9) w13 = min(w13, w15); \
    S2(w7, w8) S2(w9, w12) S2(w13, w14) \
    r##0 = w7; r##1 = w8; r##2 = w9; r##3 = w12; r##4 = w13; r##5 = w14; }

#define RANK12(r, c) max(max(max(max(max(r##0, min(r##1, c##4)), min(r##2, c##3)), min(r##3, c##2)), min(r##4, c##1)), min(r##5, c##0))

kernel void CAT(NAME, _5)(global const T* s, int soff, int sstride, global T* d, int doff, int dstride, int w, int h, int xs, int n, int xc) {
    int bx = get_global_id(0), y0 = get_global_id(1) * R;
    if (bx >= n || y0 >= h) return;
#if V == 1
    int x0 = bx < xs ? bx : xc + bx - xs;
#else
    int x0 = xs + bx * V;
#endif
    ROW5(y0 - 1, a) ROW5(y0, b) MERGE5(a, b, t)
    for (int p = 0; p < R; p += 2) {
        int y = y0 + p;
        if (y >= h) break;
        ROW5(y + 1, e) ROW5(y + 2, f) MERGE5(e, f, u)
        RANKS(t, u, r)
        { ROW5(y - 2, c) STORE(RANK12(r, c), y); }
        if (y + 1 < h) { ROW5(y + 3, c) STORE(RANK12(r, c), y + 1); }
        t0 = u0; t1 = u1; t2 = u2; t3 = u3; t4 = u4; t5 = u5; t6 = u6; t7 = u7; t8 = u8; t9 = u9;
    }
}

kernel void CAT(NAME, _3)(global const T* s, int soff, int sstride, global T* d, int doff, int dstride, int w, int h, int xs, int n, int xc) {
    int bx = get_global_id(0), y0 = get_global_id(1) * R;
    if (bx >= n || y0 >= h) return;
#if V == 1
    int x0 = bx < xs ? bx : xc + bx - xs;
#else
    int x0 = xs + bx * V;
#endif
    ROW3(y0 - 1, a) ROW3(y0, b)
    for (int p = 0; p < R; p += 2) {
        int y = y0 + p;
        if (y >= h) break;
        ROW3(y + 1, c) ROW3(y + 2, e)
        TV lo = max(b0, c0), mn = min(b1, c1), mx = max(b1, c1), hi = min(b2, c2);
        STORE(MED3(max(lo, a0), max(mn, min(a1, mx)), min(hi, a2)), y);
        if (y + 1 < h) STORE(MED3(max(lo, e0), max(mn, min(e1, mx)), min(hi, e2)), y + 1);
        a0 = c0; a1 = c1; a2 = c2; b0 = e0; b1 = e1; b2 = e2;
    }
}

#undef S2
#undef SORT3
#undef SORT5
#undef MED3
#undef ROWPTR
#undef WIDE
#undef LOAD3
#undef LOAD5
#undef STORE
#undef ROW5
#undef ROW3
#undef MERGE5
#undef RANKS
#undef RANK12
