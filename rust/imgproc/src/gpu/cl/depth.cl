#pragma OPENCL FP_CONTRACT OFF

// Adreno compiler (E031.42.20.00): 8-lane u8/u16 vector arithmetic can abort the compiler and poison later builds
// in the same process (widen to uint8/int8 as below); verify new kernels on device, not only PoCL.
kernel void d_prep(global const ushort* s, int soff, int sstride, global const uchar* r, int roff, int rstride, int useref,
                   global ushort* d, int w, int h, int bmin, int bmax, uint scale) {
    int x0 = get_global_id(0) * 8, y = get_global_id(1);
    if (x0 >= w || y >= h) return;
    global const ushort* sp = s + soff + y * sstride;
    global const uchar* rp = r + roff + y * rstride;
    if (x0 + 8 <= w) {
        uint8 v = convert_uint8(vload8(0, sp + x0));
        if (useref) {
            int8 b = convert_int8(vload8(0, rp + x0));
            v = select(v, (uint8)0, (b < bmin) | (b > bmax));
        }
        vstore8(convert_ushort8(v * scale), 0, d + y * w + x0);
        return;
    }
    for (int x = x0; x < w; ++x) {
        uint v = sp[x];
        if (useref) {
            int b = rp[x];
            if (b < bmin || b > bmax) v = 0;
        }
        d[y * w + x] = (ushort)(v * scale);
    }
}

#define S2(a, b) { uint t_ = min(a, b); b = max(a, b); a = t_; }
kernel void d_decimate(global const ushort* s, int w, int h, global ushort* d, int dw, int dh, int f, int mode) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= dw || y >= dh) return;
    uint out = 0;
    if (x < w / f && y < h / f) {
        global const ushort* p = s + y * f * w + x * f;
        if (mode == 0) {
            out = p[0];
        } else if (mode == 2) {
            int sum = 0, n = 0;
            for (int j = 0; j < f; ++j)
                for (int i = 0; i < f; ++i) {
                    int v = p[j * w + i];
                    sum += v;
                    n += v != 0;
                }
            out = n ? (uint)(sum / n) : 0u;
        } else if (f == 2) {
            uint a = p[0], b = p[1], c = p[w], e = p[w + 1];
            int n = (a != 0) + (b != 0) + (c != 0) + (e != 0);
            a = a ? a : 65535u; b = b ? b : 65535u; c = c ? c : 65535u; e = e ? e : 65535u;
            S2(a, b) S2(c, e) S2(a, c) S2(b, e) S2(b, c)
            int k = (n - 1) / 2;
            out = n == 0 ? 0u : (k == 0 ? a : b);
        } else {
            uint v0 = p[0], v1 = p[1], v2 = p[2], v3 = p[w], v4 = p[w + 1], v5 = p[w + 2], v6 = p[2 * w], v7 = p[2 * w + 1], v8 = p[2 * w + 2];
            int n = (v0 != 0) + (v1 != 0) + (v2 != 0) + (v3 != 0) + (v4 != 0) + (v5 != 0) + (v6 != 0) + (v7 != 0) + (v8 != 0);
            v0 = v0 ? v0 : 65535u; v1 = v1 ? v1 : 65535u; v2 = v2 ? v2 : 65535u; v3 = v3 ? v3 : 65535u; v4 = v4 ? v4 : 65535u;
            v5 = v5 ? v5 : 65535u; v6 = v6 ? v6 : 65535u; v7 = v7 ? v7 : 65535u; v8 = v8 ? v8 : 65535u;
            S2(v0, v1) S2(v2, v3) S2(v4, v5) S2(v6, v7) S2(v0, v2) S2(v1, v3) S2(v4, v6) S2(v5, v7) S2(v1, v2) S2(v5, v6)
            S2(v0, v4) S2(v3, v7) S2(v1, v5) S2(v2, v6) S2(v1, v4) S2(v3, v6) S2(v2, v4) S2(v3, v5) S2(v3, v4)
            S2(v0, v8) S2(v1, v8) S2(v2, v8) S2(v3, v8) S2(v4, v8) S2(v5, v8) S2(v6, v8) S2(v7, v8)
            int k = (n - 1) / 2;
            out = n == 0 ? 0u : k == 0 ? v0 : k == 1 ? v1 : k == 2 ? v2 : k == 3 ? v3 : v4;
        }
    }
    d[y * dw + x] = out;
}
#undef S2

inline ulong sticky_shr(ulong v, int s) {
    return s >= 64 ? (ulong)(v != 0) : (v >> s) | (ulong)((v & ((1UL << s) - 1UL)) != 0);
}

// Adreno emulates OpenCL fma() (~13x slower than mul+add); compute exact fused rounding in integer math.
inline float fma_cq(uint c, uint ma, int ea, float q) {
    ulong a = (ulong)c * ma;
    uint qb = as_uint(q);
    if (a == 0) return q;
    if (qb == 0) return ldexp(convert_float_rte(a), ea);
    ulong b = (ulong)((qb & 0x7FFFFFu) | 0x800000u);
    int eb = (int)(qb >> 23) - 150;
    int d = eb - ea;
    ulong x;
    int e;
    if (d >= 0) {
        if (d <= 38) { x = a + (b << d); e = ea; }
        else { x = (b << 38) + sticky_shr(a, d - 38); e = eb - 38; }
    } else {
        if (-d <= 22) { x = (a << -d) + b; e = eb; }
        else { x = (a << 22) + sticky_shr(b, -d - 22); e = ea - 22; }
    }
    return ldexp(convert_float_rte(x), e);
}

inline int sp_blend(int c, int n, uint ma, int ea, float alpha, float beta, int exact) {
    float q = (float)n * beta;
    return convert_int_rtz((exact ? fma_cq((uint)c, ma, ea, q) : (float)c * alpha + q) + 0.5f);
}

inline ushort8 ld8(global const ushort* p, int i, int n, int step) {
    if (i + 8 <= n) {
        if (step == 1) return vload8(0, p + i);
        return (ushort8)(p[i * step], p[(i + 1) * step], p[(i + 2) * step], p[(i + 3) * step], p[(i + 4) * step], p[(i + 5) * step],
                         p[(i + 6) * step], p[(i + 7) * step]);
    }
    ushort8 v = 0;
    v.s0 = i < n ? p[i * step] : 0;
    v.s1 = i + 1 < n ? p[(i + 1) * step] : 0;
    v.s2 = i + 2 < n ? p[(i + 2) * step] : 0;
    v.s3 = i + 3 < n ? p[(i + 3) * step] : 0;
    v.s4 = i + 4 < n ? p[(i + 4) * step] : 0;
    v.s5 = i + 5 < n ? p[(i + 5) * step] : 0;
    v.s6 = i + 6 < n ? p[(i + 6) * step] : 0;
    return v;
}

inline void st8(ushort8 v, global ushort* p, int i, int n, int step) {
    if (i + 8 <= n && step == 1) {
        vstore8(v, 0, p + i);
        return;
    }
    if (i < n) p[i * step] = v.s0;
    if (i + 1 < n) p[(i + 1) * step] = v.s1;
    if (i + 2 < n) p[(i + 2) * step] = v.s2;
    if (i + 3 < n) p[(i + 3) * step] = v.s3;
    if (i + 4 < n) p[(i + 4) * step] = v.s4;
    if (i + 5 < n) p[(i + 5) * step] = v.s5;
    if (i + 6 < n) p[(i + 6) * step] = v.s6;
    if (i + 7 < n) p[(i + 7) * step] = v.s7;
}

#define BLEND(c, n) sp_blend(c, n, ma, ea, alpha, beta, exact)
#define EACH8(M, b) M(v.s0, b) M(v.s1, b + 1) M(v.s2, b + 2) M(v.s3, b + 3) M(v.s4, b + 4) M(v.s5, b + 5) M(v.s6, b + 6) M(v.s7, b + 7)
#define EACH8R(M, b) M(v.s7, b + 7) M(v.s6, b + 6) M(v.s5, b + 5) M(v.s4, b + 4) M(v.s3, b + 3) M(v.s2, b + 2) M(v.s1, b + 1) M(v.s0, b)

#define LR(V, X) if ((X) >= 1 && (X) <= w - 2) { \
    int n = prev, c = V, both = n >= 1 && c >= 1, hole = n >= 1 && c < 1, d = abs(c - n), f = fill + 1; \
    int r = both && d >= 1 && d <= delta ? BLEND(c, n) : (hole && f < radius ? n : c); \
    fill = both ? 0 : (hole ? f : fill); V = (ushort)r; prev = r; }
#define RL(V, X) if ((X) <= w - 2) { \
    int n = prev, c = V, both = n >= 1 && c >= 1, hole = n >= 1 && c < 1, f = fill + 1; \
    int r = both && abs(c - n) <= delta ? BLEND(c, n) : (hole && f < radius ? n : c); \
    fill = both ? 0 : (hole ? f : fill); V = (ushort)r; prev = r; }
#define TB(V, Y) if ((Y) >= 1) { int c = V; if (c >= 1 && prev >= 1 && abs(c - prev) < delta) c = BLEND(c, prev); V = (ushort)c; prev = c; }
#define BT(V, Y) if ((Y) <= h - 2) { int c = V; if (c >= 1 && prev >= 1 && abs(c - prev) < delta) c = BLEND(c, prev); V = (ushort)c; prev = c; }

kernel void d_spatial_h(global ushort* img, int w, int h, uint ma, int ea, float alpha, float beta, int exact, int delta, int radius) {
    int y = get_global_id(0);
    if (y >= h) return;
    global ushort* row = img + y * w;
    if (w >= 3) {
        int prev = row[0], fill = 0;
        ushort8 nx = ld8(row, 0, w, 1);
        for (int b = 0; b < w; b += 8) {
            ushort8 v = nx;
            if (b + 8 < w) nx = ld8(row, b + 8, w, 1);
            EACH8(LR, b)
            st8(v, row, b, w, 1);
        }
    }
    if (w >= 2) {
        int prev = row[w - 1], fill = 0;
        int last = (w - 1) / 8 * 8;
        ushort8 nx = ld8(row, last, w, 1);
        for (int b = last; b >= 0; b -= 8) {
            ushort8 v = nx;
            if (b >= 8) nx = ld8(row, b - 8, w, 1);
            EACH8R(RL, b)
            st8(v, row, b, w, 1);
        }
    }
}

kernel void d_spatial_v(global ushort* img, int w, int h, uint ma, int ea, float alpha, float beta, int exact, int delta) {
    int x = get_global_id(0);
    if (x >= w) return;
    global ushort* col = img + x;
    {
        int prev = col[0];
        ushort8 nx = ld8(col, 0, h, w);
        for (int b = 0; b < h; b += 8) {
            ushort8 v = nx;
            if (b + 8 < h) nx = ld8(col, b + 8, h, w);
            EACH8(TB, b)
            st8(v, col, b, h, w);
        }
    }
    {
        int prev = col[(h - 1) * w];
        int last = (h - 1) / 8 * 8;
        ushort8 nx = ld8(col, last, h, w);
        for (int b = last; b >= 0; b -= 8) {
            ushort8 v = nx;
            if (b >= 8) nx = ld8(col, b - 8, h, w);
            EACH8R(BT, b)
            st8(v, col, b, h, w);
        }
    }
}
#undef LR
#undef RL
#undef TB
#undef BT
#undef EACH8
#undef EACH8R
#undef BLEND

#define TP_ONE(C, P, H) { \
    int cv = C, pv = P, hv = H, nz = cv != 0, pz = pv == 0; \
    int agree = nz && !pz && abs(cv - pv) < delta; \
    int r = agree ? convert_int_rtz(fma_cq((uint)cv, ma, ea, (float)pv * beta)) : 0; \
    int hx = hv & window; \
    int holds = t == 0 || (t == 1 && hx != 0) || (t == 2 && (hx & (hx - 1)) != 0) || (t == 8 && hx == 0xff); \
    int keep = !nz && !pz && holds; \
    C = (ushort)(agree ? r : (keep ? pv : cv)); \
    P = (ushort)(nz ? (agree ? r : cv) : pv); \
    H = (uchar)(nz ? (agree ? (hv | bit) : bit) : (hv & ~bit)); }

kernel void d_temporal(global ushort* img, int w, int h, global const ushort* acc, int aoff, int astride, global const uchar* hist, int hoff,
                       int hstride, global ushort* acc2, int a2off, int a2stride, global uchar* hist2, int h2off, int h2stride, uint ma,
                       int ea, float beta, int delta, int window, int t, int bit) {
    int x0 = get_global_id(0) * 8, y = get_global_id(1);
    if (x0 >= w || y >= h) return;
    global ushort* f = img + y * w;
    global const ushort* a = acc + aoff + y * astride;
    global const uchar* hi = hist + hoff + y * hstride;
    global ushort* a2 = acc2 + a2off + y * a2stride;
    global uchar* h2 = hist2 + h2off + y * h2stride;
    if (x0 + 8 <= w) {
        ushort8 c = vload8(0, f + x0), p = vload8(0, a + x0);
        uchar8 q = vload8(0, hi + x0);
        TP_ONE(c.s0, p.s0, q.s0) TP_ONE(c.s1, p.s1, q.s1) TP_ONE(c.s2, p.s2, q.s2) TP_ONE(c.s3, p.s3, q.s3)
        TP_ONE(c.s4, p.s4, q.s4) TP_ONE(c.s5, p.s5, q.s5) TP_ONE(c.s6, p.s6, q.s6) TP_ONE(c.s7, p.s7, q.s7)
        vstore8(c, 0, f + x0);
        vstore8(p, 0, a2 + x0);
        vstore8(q, 0, h2 + x0);
        return;
    }
    for (int x = x0; x < w; ++x) {
        ushort c = f[x], p = a[x];
        uchar q = hi[x];
        TP_ONE(c, p, q)
        f[x] = c;
        a2[x] = p;
        h2[x] = q;
    }
}
#undef TP_ONE

inline ushort dp_one(ushort v, global const ushort* table, int userange, int rmin, int rmax) {
    int d = table[v];
    return (ushort)(userange && (d < rmin || d > rmax) ? 0 : d);
}

kernel void d_depth(global const ushort* s, int w, int h, global const ushort* table, global ushort* d, int doff, int dstride, int userange,
                    int rmin, int rmax) {
    int x0 = get_global_id(0) * 8, y = get_global_id(1);
    if (x0 >= w || y >= h) return;
    global ushort* dp = d + doff + y * dstride;
    if (x0 + 8 <= w) {
        ushort8 v = vload8(0, s + y * w + x0);
        ushort8 o = (ushort8)(dp_one(v.s0, table, userange, rmin, rmax), dp_one(v.s1, table, userange, rmin, rmax), dp_one(v.s2, table, userange, rmin, rmax),
                              dp_one(v.s3, table, userange, rmin, rmax), dp_one(v.s4, table, userange, rmin, rmax), dp_one(v.s5, table, userange, rmin, rmax),
                              dp_one(v.s6, table, userange, rmin, rmax), dp_one(v.s7, table, userange, rmin, rmax));
        vstore8(o, 0, dp + x0);
        return;
    }
    for (int x = x0; x < w; ++x) dp[x] = dp_one(s[y * w + x], table, userange, rmin, rmax);
}

kernel void d_out(global const ushort* s, int w, int h, global ushort* d, int doff, int dstride) {
    int x0 = get_global_id(0) * 8, y = get_global_id(1);
    if (x0 >= w || y >= h) return;
    global ushort* dp = d + doff + y * dstride;
    if (x0 + 8 <= w) {
        vstore8(vload8(0, s + y * w + x0), 0, dp + x0);
        return;
    }
    for (int x = x0; x < w; ++x) dp[x] = s[y * w + x];
}

inline int sp_find(volatile global int* L, int x) {
    int p = L[x];
    while (p != x) {
        int g = L[p];
        if (g != p) L[x] = g;
        x = p;
        p = g;
    }
    return x;
}

inline void sp_unite(volatile global int* L, int a, int b) {
    for (;;) {
        a = sp_find(L, a);
        b = sp_find(L, b);
        if (a == b) return;
        if (a < b) {
            int old = atomic_min(&L[b], a);
            if (old == b) return;
            b = old;
        } else {
            int old = atomic_min(&L[a], b);
            if (old == a) return;
            a = old;
        }
    }
}

inline int sp_linked(short a, short b, int maxd) {
    return a != 0 && b != 0 && (int)max(a, b) - (int)min(a, b) <= maxd;
}

#define SP_EACH32(M) M(a.s0, 0) M(a.s1, 1) M(a.s2, 2) M(a.s3, 3) M(a.s4, 4) M(a.s5, 5) M(a.s6, 6) M(a.s7, 7) M(b.s0, 8) M(b.s1, 9) \
    M(b.s2, 10) M(b.s3, 11) M(b.s4, 12) M(b.s5, 13) M(b.s6, 14) M(b.s7, 15) M(c.s0, 16) M(c.s1, 17) M(c.s2, 18) M(c.s3, 19) M(c.s4, 20) \
    M(c.s5, 21) M(c.s6, 22) M(c.s7, 23) M(d.s0, 24) M(d.s1, 25) M(d.s2, 26) M(d.s3, 27) M(d.s4, 28) M(d.s5, 29) M(d.s6, 30) M(d.s7, 31)
#define SP_RUN(V, K) { if ((K) == 0 || !sp_linked(V, prev, maxd)) start = i0 + (K); L[i0 + (K)] = start; prev = V; }

kernel void sp_runs(global const short* s, int w, int h, global int* L, int maxd) {
    int x0 = get_global_id(0) * 32, y = get_global_id(1);
    if (x0 >= w || y >= h) return;
    global const short* row = s + y * w;
    int i0 = y * w + x0, start = i0;
    short prev = 0;
    if (x0 + 32 <= w) {
        short8 a = vload8(0, row + x0), b = vload8(1, row + x0), c = vload8(2, row + x0), d = vload8(3, row + x0);
        SP_EACH32(SP_RUN)
        return;
    }
    for (int x = x0; x < w; ++x) {
        short v = row[x];
        if (x == x0 || !sp_linked(v, prev, maxd)) start = y * w + x;
        L[y * w + x] = start;
        prev = v;
    }
}

kernel void sp_links(global const short* s, int w, int h, volatile global int* L, int maxd) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    int i = y * w + x;
    short v = s[i];
    if (v == 0) return;
    int inner = x % 32 != 0;
    short l = x > 0 ? s[i - 1] : 0;
    int left = x > 0 && sp_linked(v, l, maxd);
    if (x > 0 && !inner && left) sp_unite(L, i, i - 1);
    if (y > 0) {
        short u = s[i - w];
        if (sp_linked(v, u, maxd)) {
            int implied = inner && left && sp_linked(l, s[i - w - 1], maxd) && sp_linked(u, s[i - w - 1], maxd);
            if (!implied) sp_unite(L, i, i - w);
        }
    }
}

inline int sp_root(global const int* L, int x) {
    int p = L[x];
    while (p != x) {
        x = p;
        p = L[x];
    }
    return x;
}

kernel void sp_flatten(global const short* s, int w, int h, global const int* L, global int* R) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    int i = y * w + x;
    R[i] = s[i] != 0 ? sp_root(L, i) : -1;
}

kernel void sp_zero(int w, int h, global int* size) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    size[y * w + x] = 0;
}

#define SP_SLOTS 128
inline void sp_add(local int* keys, local int* vals, volatile global int* size, int maxsize, int r, int n) {
    int k = r & (SP_SLOTS - 1);
    for (int probe = 0; probe < 4; ++probe) {
        int old = atomic_cmpxchg(&keys[k], -1, r);
        if (old == -1 || old == r) {
            atomic_add(&vals[k], n);
            return;
        }
        k = (k + 1) & (SP_SLOTS - 1);
    }
    if (size[r] <= maxsize) atomic_add(&size[r], n);
}

kernel __attribute__((reqd_work_group_size(8, 8, 1))) void sp_count(global const short* s, int w, int h, global const int* L, volatile global int* size,
                                                                   int maxsize) {
    local int keys[SP_SLOTS], vals[SP_SLOTS];
    int li = get_local_id(1) * 8 + get_local_id(0);
    keys[li] = -1;
    keys[li + 64] = -1;
    vals[li] = 0;
    vals[li + 64] = 0;
    barrier(CLK_LOCAL_MEM_FENCE);
    int x0 = get_global_id(0) * 32, y = get_global_id(1);
    if (x0 < w && y < h) {
        int cur = -1, n = 0;
        for (int x = x0; x < min(x0 + 32, w); ++x) {
            int i = y * w + x;
            if (s[i] == 0) continue;
            int r = L[i];
            if (r != cur) {
                if (n) sp_add(keys, vals, size, maxsize, cur, n);
                cur = r;
                n = 0;
            }
            ++n;
        }
        if (n) sp_add(keys, vals, size, maxsize, cur, n);
    }
    barrier(CLK_LOCAL_MEM_FENCE);
    for (int k = li; k < SP_SLOTS; k += 64) {
        int r = keys[k];
        if (r >= 0 && size[r] <= maxsize) atomic_add(&size[r], vals[k]);
    }
}

kernel void sp_apply(global short* s, int w, int h, global const int* L, global const int* size, int maxsize) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= w || y >= h) return;
    int i = y * w + x;
    if (s[i] != 0 && size[L[i]] <= maxsize) s[i] = 0;
}
