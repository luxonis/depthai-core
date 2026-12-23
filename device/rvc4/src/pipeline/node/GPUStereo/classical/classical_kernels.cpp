// OpenCL sources of the classical stereo engine (pruned to active kernels only).
// Python %-format templates: substituted at runtime by ClassicalStereo (kernelSource).
#include "classical_kernels.h"

namespace classical {

const char* const kKernelTemplate = R"CLSRC(
#ifdef cl_qcom_subgroup_shuffle
#pragma OPENCL EXTENSION cl_qcom_subgroup_shuffle : enable
#pragma OPENCL EXTENSION cl_qcom_reqd_sub_group_size : enable
#pragma OPENCL EXTENSION cl_khr_subgroups : enable
#define QSG_HALF __attribute__((qcom_reqd_sub_group_size("half")))   /* Phase S: half waves where faster (Adreno) */
#else
#define QSG_HALF
#endif
#define D %(D)d
#define CELL %(CELL)d   /* Phase 7 (p7b): grid cell = CELL x CELL full-res px; disparity unit = CELL full-res px */
#define CSH %(CSH)d    /* log2(CELL * CELL / 2): cost normalisation (sum of CELL^2 per-pixel census costs) */
#define QSH %(QSH)d    /* log2(4 CELL^2): coarse-level pixel = 2 CELL x 2 CELL full-res px */
#define OFFH (CELL / 2)
#define BLR %(BLR)d   /* Phase 7 (p7b): pre-census blur, 1 = 3x3 binomial, 2 = 5x5 binomial */
#define CRS %(CRS)d
__constant int BINW[] = {%(BINW)s};   /* binomial weights C(2 BLR, k) */   /* Phase 7 (p7b): census tap radius scale (full-res px per v4.7 tap unit) */   /* odd volume: half a grid step in full-res px */
#define QD (D / 2)
#define NT (D / 8)   /* = 16: the per-step reductions read one int16 from local memory */
#define INV %(INVALID)d
#define FR_FILL %(FR_FILL)d
#define FR_MARGIN %(FR_MARGIN)d
#define QMIN %(QMIN)d
#define CENSUS_DZ %(CENSUS_DZ)d
#define SYMM_SCALE %(SYMM_SCALE)d
#define BIG 0x3fffffff
#define SGMF_ON %(SGMF_ON)d
#define BT_PEN %(BT_PEN)d
#define OH_MIN %(OH_MIN)d
#define TG_MIN %(TG_MIN)d
#define TG_D %(TG_D)d
#define OUTER_HALF %(OUTER_HALF)d
#define ADAPT_K %(ADAPT_K)d
#define EDGE_HI %(EDGE_HI)ff
#define EDGE_LO %(EDGE_LO)ff
#define STD_HI %(STD_HI)ff
#define STD_LO %(STD_LO)ff
#define VS 4.0f   /* fixed-point scale of the aggregated volume (uchar: averages <= 62) */
#define CR_X 4
#define CR_Y 3
#define CX %(CX)d
#define CY %(CY)d
#define FR %(FR)d
#define RG %(RG)d   /* rows per work-group in dthf / dthb */
#define LR_TOL 0.75f
#define FILL_T 18.0f
#define SEED_T 7.0f
#define FILL_MIN 1e-2f
#define KEEP_DIS 32.0f
#define FILL_W 16.0f
#define DS %(DS)d    /* odd full-res disparity slices exist for half-res d < DS */
#define EDGE_DIS 4.0f
#define TEMP_K %(TEMP_K)ff
#define TEMP_T %(TEMP_T)ff
#define TEMP_TD (1.0f / 32.0f)   /* tolerance and penalty scaled by 1 + d / 32 (near objects move more px) */
#define TEMP_A %(TEMP_A)ff
#define TEMP_B %(TEMP_B)ff
#define TEMP_PEN %(TEMP_PEN)d   /* 1: disagreement lowers the confidence; 0: keeps the frame's own */
#define DSC(d) 1.0f   /* range-independent confidence (no disparity scaling) */
#define PLANE_LAM 1e-3f
#define RES_K 1.0f
#define EX_K 2.0f
#define SP_R 4
#define SP_SS 4.0f
#define SP_SR 10.0f
#define SP_LAM 0.1f
#define SP_GATE 0.5f
#define SP_QK 1.0f
#define CURV_K 30.0f
#define CURV_KF 10.0f
#define FINE_SGM_W 3
#define STD_DIS 2.4f
#define CURV_FLOOR 0.6f
#define UP_TOL 1.0f
__constant float A_LUT[256] = {%(ALUT)s};
__constant float F_LUT[256] = {%(FLUT)s};
__constant float Q_LUT[256] = {%(QLUT)s};


__kernel void census(__global const uchar* img, __global uint* out, __global uint* mout, int W, int H, int T) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    int Tm = T < -1 ? -2 - T : T;
    int c = img[y * W + x], q;
    uint bits = 0, m = 0, m2 = 0;   /* m2: mask at the looser threshold (TGATE) */
    int sg = 0, Tmo = OUTER_HALF ? Tm >> 1 : Tm;   /* inner taps across an intensity edge; outer-tap threshold */
    q = img[clamp(y + CRS * (-1), 0, H - 1) * W + clamp(x + CRS * (1), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (2), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (2), 0, H - 1) * W + clamp(x + CRS * (2), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (2), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (2), 0, H - 1) * W + clamp(x + CRS * (-2), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (-2), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-2), 0, H - 1) * W + clamp(x + CRS * (-2), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-2), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-2), 0, H - 1) * W + clamp(x + CRS * (2), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (3), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (3), 0, H - 1) * W + clamp(x + CRS * (3), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (3), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (3), 0, H - 1) * W + clamp(x + CRS * (-3), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (-3), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-3), 0, H - 1) * W + clamp(x + CRS * (-3), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-3), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-3), 0, H - 1) * W + clamp(x + CRS * (3), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (4), 0, H - 1) * W + clamp(x + CRS * (4), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (4), 0, H - 1) * W + clamp(x + CRS * (-4), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-4), 0, H - 1) * W + clamp(x + CRS * (-4), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-4), 0, H - 1) * W + clamp(x + CRS * (4), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    if (OUTER_HALF && OH_MIN > 0 && popcount(m) < OH_MIN) Tmo = Tm;   /* textured (few valid inner bits): keep the outer threshold */
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (8), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (8), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (-8), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-8), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (16), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (16), 0, H - 1) * W + clamp(x + CRS * (16), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (16), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (16), 0, H - 1) * W + clamp(x + CRS * (-16), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (0), 0, H - 1) * W + clamp(x + CRS * (-16), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-16), 0, H - 1) * W + clamp(x + CRS * (-16), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = img[clamp(y + CRS * (-16), 0, H - 1) * W + clamp(x + CRS * (0), 0, W - 1)]; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    if (TG_MIN > 0 && T < -1 && popcount(m >> 11) < TG_MIN) m = m2;   /* TGATE (right view): strict threshold only where enough inner bits stay valid */
    if (ADAPT_K > 0 && sg >= ADAPT_K) m &= ~0x7ffu;   /* texture-adaptive footprint: edge pixel -> outer taps (low 11 bits) off */
    if (T < -1) { out[2 * (y * W + x)] = bits; out[2 * (y * W + x) + 1] = m; return; }   /* T = -2 - t: (bits, mask) pairs */
    out[y * W + x] = bits;
    if (T >= 0) mout[y * W + x] = m;
}

inline int hmin8(int8 v) { int4 a = min(v.lo, v.hi); int2 b = min(a.lo, a.hi); return min(b.x, b.y); }

inline int pen2(int P1_, int P2_, int I, int lastI) { return max(P1_ + 1, P2_ / (1 + (int)abs(I - lastI) / 8)); }

#define GPEN(a, b) pen2(P1_, P2_, I, lastI)


inline float dtw(__global const uchar* img, int p, int q, float k1, float k2) {
    return A_LUT[abs((int)img[p] - (int)img[q])];
}

inline void dtv_body(__global const uchar8* C, __global uchar8* V, __global const uchar* img,
                     int W, int H, float k1, float k2, int nc, int first, int t, int x) {
    float8 J = first ? convert_float8(C[(size_t)x * nc + t]) * (VS / 2) : convert_float8(V[(size_t)x * nc + t]);
    V[(size_t)x * nc + t] = convert_uchar8_sat_rte(J);
    int lastI = img[x];
    for (int y = 1; y < H; y++) {
        int p = y * W + x, I = img[p];
        size_t i = (size_t)p * nc + t;
        float8 c = first ? convert_float8(C[i]) * (VS / 2) : convert_float8(V[i]);
        J = c + A_LUT[abs(I - lastI)] * (J - c);
        V[i] = convert_uchar8_sat_rte(J);
        lastI = I;
    }
    lastI = img[(H - 1) * W + x];
    for (int y = H - 2; y >= 0; y--) {
        int p = y * W + x, I = img[p];
        size_t i = (size_t)p * nc + t;
        float8 c = convert_float8(V[i]);
        J = c + A_LUT[abs(I - lastI)] * (J - c);
        V[i] = convert_uchar8_sat_rte(J);
        lastI = I;
    }
}

inline void dthf_body(__global uchar8* V, __global const uchar* img, int W, float k1, float k2, int nc, int t, int y,
                      __global float8* Je) {
    int row = y * W, lastI = img[row];
    float8 J = convert_float8(V[(size_t)row * nc + t]);
    for (int x = 1; x < W; x++) {
        int I = img[row + x];
        size_t i = (size_t)(row + x) * nc + t;
        float8 c = convert_float8(V[i]);
        J = c + A_LUT[abs(I - lastI)] * (J - c);
        V[i] = convert_uchar8_sat_rte(J);
        lastI = I;
    }
    Je[y * nc + t] = J;
}

inline void band_put(__global uchar8* Vw, uchar8 u, int e0, int t) {
    int sl = t - (e0 >> 3);
    if (sl >= 0 && sl < 3) Vw[sl] = u;
}

inline void dthb_body(__global const uchar8* V, __global const uchar* img, int W, float k1, float k2, int nc, int t, int y,
                      __global const float8* Je, __global const float* disp, __global uchar8* Vb) {
    int row = y * W;
    float8 J = Je[y * nc + t];
    band_put(Vb + (size_t)(row + W - 1) * 3, V[(size_t)(row + W - 1) * nc + t], (int)disp[row + W - 1] - FR, t);
    for (int x = W - 2; x >= 0; x--) {
        size_t i = (size_t)(row + x) * nc + t;
        float8 c = convert_float8(V[i]);
        J = c + dtw(img, row + x, row + x + 1, k1, k2) * (J - c);
        band_put(Vb + (size_t)(row + x) * 3, convert_uchar8_sat_rte(J), (int)disp[row + x] - FR, t);
    }
}

inline void dth_fb_body(__global uchar8* V, __global const uchar* img, int W, int nc, int t, int y,
                        __global const float* disp, __global uchar8* Vb) {
    int row = y * W, lastI = img[row];
    float8 J = convert_float8(V[(size_t)row * nc + t]);
    for (int x = 1; x < W; x++) {
        int I = img[row + x];
        size_t i = (size_t)(row + x) * nc + t;
        float8 c = convert_float8(V[i]);
        J = c + A_LUT[abs(I - lastI)] * (J - c);
        V[i] = convert_uchar8_sat_rte(J);
        lastI = I;
    }
    band_put(Vb + (size_t)(row + W - 1) * 3, convert_uchar8_sat_rte(J), (int)disp[row + W - 1] - FR, t);
    for (int x = W - 2; x >= 0; x--) {
        int I = img[row + x];
        size_t i = (size_t)(row + x) * nc + t;
        float8 c = convert_float8(V[i]);
        J = c + A_LUT[abs(I - lastI)] * (J - c);
        band_put(Vb + (size_t)(row + x) * 3, convert_uchar8_sat_rte(J), (int)disp[row + x] - FR, t);
        lastI = I;
    }
}

__kernel QSG_HALF void dth_fb(__global uchar8* V, __global uchar8* Vo, __global const uchar* img, int W, int H,
                              __global const float* disp, __global uchar8* Vb, __global uchar8* Vob, int ovb, int ovob,
                              __global const int* deffp) {
    Vb += ovb; Vob += ovob;
    int g = get_group_id(1), ne = H / RG;
    if (g < ne) { if (8 * (int)get_local_id(0) >= deffp[0]) return; dth_fb_body(V, img, W, NT, get_local_id(0), get_global_id(1), disp, Vb); return; }
    int lin = get_local_id(1) * NT + get_local_id(0), y = (g - ne) * (RG * NT / (DS / 8)) + lin / (DS / 8);
    if (y < H) dth_fb_body(Vo, img, W, DS / 8, lin %% (DS / 8), y, disp, Vob);
}

__kernel QSG_HALF void dthf(__global uchar8* V, __global uchar8* Vo, __global const uchar* img, int W, int H, float k1, float k2,
                   __global float8* Je, __global float8* Jo, __global const int* deffp) {
    int g = get_group_id(1), ne = H / RG;
    if (g < ne) { if (8 * (int)get_local_id(0) >= deffp[0]) return; dthf_body(V, img, W, k1, k2, NT, get_local_id(0), get_global_id(1), Je); return; }
    int lin = get_local_id(1) * NT + get_local_id(0), y = (g - ne) * (RG * NT / (DS / 8)) + lin / (DS / 8);
    if (y < H) dthf_body(Vo, img, W, k1, k2, DS / 8, lin %% (DS / 8), y, Jo);
}

__kernel void dthb(__global const uchar8* V, __global const uchar8* Vo, __global const uchar* img, int W, int H, float k1, float k2,
                   __global const float8* Je, __global const float8* Jo, __global const float* disp,
                   __global uchar8* Vb, __global uchar8* Vob, int ovb, int ovob, __global const int* deffp) {
    Vb += ovb; Vob += ovob;   /* the band windows may live inside another buffer */
    int g = get_group_id(1), ne = H / RG;
    if (g < ne) { if (8 * (int)get_local_id(0) >= deffp[0]) return; dthb_body(V, img, W, k1, k2, NT, get_local_id(0), get_global_id(1), Je, disp, Vb); return; }
    int lin = get_local_id(1) * NT + get_local_id(0), y = (g - ne) * (RG * NT / (DS / 8)) + lin / (DS / 8);
    if (y < H) dthb_body(Vo, img, W, k1, k2, DS / 8, lin %% (DS / 8), y, Jo, disp, Vob);
}

__kernel void dtv_even16(__global const uchar16* C, __global uchar16* V, __global const uchar* img,
                       int W, int H, float k1, float k2, __global const int* deffp) {
    int t = get_global_id(0), x = get_global_id(1);
    if (16 * t >= deffp[0]) return;
    float16 J = 0.0f;
    for (int y = 0; y < H; y++) {
        int i = y * W + x;
        float16 cf = convert_float16(C[(size_t)i * (NT / 2) + t]) * (VS / 2);
        J = y == 0 ? cf : cf + dtw(img, i, i - W, k1, k2) * (J - cf);
        V[(size_t)i * (NT / 2) + t] = convert_uchar16_sat_rte(J);
    }
    for (int s = 0; s < H; s++) {
        int y = H - 1 - s, i = y * W + x;
        float16 v = convert_float16(V[(size_t)i * (NT / 2) + t]);
        J = s == 0 ? v : v + dtw(img, i, i + W, k1, k2) * (J - v);
        V[(size_t)i * (NT / 2) + t] = convert_uchar16_sat_rte(J);
    }
}

__kernel void downsample2(__global const uchar* src, __global uchar* dst, int W, int H) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    int W2 = CELL * W, i = CELL * y * W2 + CELL * x, s = 0;
    for (int j = 0; j < CELL; j++) for (int u = 0; u < CELL; u++) s += src[i + j * W2 + u];
    dst[y * W + x] = (uchar)((s + CELL * CELL / 2) >> (CSH + 1));
}

__kernel void halfconf(__global const float* disp, __global float* conf, __global const int* dright,
                       __global float2* nd, __global float* q, int W, int H, __global const uchar* img, __global float2* sp) {
    int x = get_global_id(0), y = get_global_id(1), s = y * W + x;
    float d = disp[s], c = conf[s];
    int xr = (int)round(x - d);
    if (xr < 0 || fabs((float)dright[y * W + xr] - d) > LR_TOL) c *= 0.1f;
    if (x < (int)d) c = 0.0f;
    /* near disparity discontinuities: discount by the 3x3 disparity range beyond 1 px */
    float lo = d, hi = d, s1 = 0.0f, s2 = 0.0f;
    for (int v = -1; v <= 1; v++)
        for (int u = -1; u <= 1; u++) {
            float e = disp[clamp(y + v, 0, H - 1) * W + clamp(x + u, 0, W - 1)];
            lo = min(lo, e); hi = max(hi, e); s1 += e; s2 += e * e;
        }
    q[s] /= 1.0f + (d - lo > hi - d ? STD_HI : STD_LO) * STD_DIS * sqrt(max(s2 / 9.0f - (s1 / 9.0f) * (s1 / 9.0f), 0.0f));
    c /= 1.0f + (d - lo > hi - d ? EDGE_HI : EDGE_LO) * EDGE_DIS * max(hi - lo - 1.0f, 0.0f);   /* EDGE_HI / LO: asymmetric option (leaks carry the high disparity) */
    conf[s] = c;
    float w = c >= SEED_T && d >= 1.0f ? 1.0f : 0.0f;
    nd[s] = (float2)(w * d, w);
    sp[s] = (float2)(w > 0.0f ? d : -1.0f, (float)img[s]);   /* Phase S: seed_plane's taps (seed disparity or -1, guide) */
}

inline void affine_scan(__local float* sm, __local float2* sb, int r) {
    for (int off = 1; off < 64; off <<= 1) {
        float m = sm[r], mp = 1.0f;
        float2 bv = sb[r], bp = 0.0f;
        if (r >= off) { mp = sm[r - off]; bp = sb[r - off]; }
        barrier(CLK_LOCAL_MEM_FENCE);
        if (r >= off) { sm[r] = m * mp; sb[r] = m * bp + bv; }
        barrier(CLK_LOCAL_MEM_FENCE);
    }
}

inline float moment(float2 v, int c, int x, int y, int W, int H) {
    float w = v.y, d = w > 0.0f ? v.x / w : 0.0f;
    float xs = (x - 0.5f * W) * 0.01f, ys = (y - 0.5f * H) * 0.01f;
    /* Phase S: branch-free (the 10 channels share a wave): channel c = (w f1) f2 with f1, f2 in {1, xs, ys, d};
       x 1.0f is exact, so every channel is the same product as the former switch */
    float f1 = c == 0 ? 1.0f : (c == 1 || c == 3 || c == 4) ? xs : (c == 2 || c == 5) ? ys : d;
    float f2 = (c == 3 || c == 7) ? xs : (c == 4 || c == 5 || c == 8) ? ys : c == 9 ? d : 1.0f;
    return w * f1 * f2;
}

__kernel QSG_HALF void rfrow_m(__global const float2* nd, __global float* T, __global const uchar* img, int W, int H, float k1, float k2, int ot) {
    T += ot;
    int y = get_global_id(0), c = get_global_id(1);
    if (y >= H) return;
    __global float* Xc = T + (size_t)c * W * H + y;
    __global const uchar* g = img + y * W;
    __global const float2* nr = nd + y * W;
    float J = moment(nr[0], c, 0, y, W, H);
    Xc[0] = J;
    int lastI = g[0];
    for (int x = 1; x < W; x++) {
        int I = g[x];
        float a = F_LUT[abs(I - lastI)], v = moment(nr[x], c, x, y, W, H);
        J = v + a * (J - v); Xc[x * H] = J;
        lastI = I;
    }
    lastI = g[W - 1];
    for (int x = W - 2; x >= 0; x--) {
        int I = g[x];
        float a = F_LUT[abs(lastI - I)], v = Xc[x * H];
        J = v + a * (J - v); Xc[x * H] = J;
        lastI = I;
    }
}

__kernel void rfcol_t(__global const float* T, __global float* X, __global const uchar* img, int W, int H, float k1, float k2, int ot) {
    T += ot;
    int x = get_global_id(0), c = get_global_id(1);
    if (x >= W) return;
    __global const float* Tc = T + (size_t)c * W * H + (size_t)x * H;
    __global float* Xc = X + (size_t)c * W * H;
    float J = Tc[0];
    Xc[x] = J;
    int lastI = img[x];
    for (int y = 1; y < H; y++) {
        int i = y * W + x, I = img[i];
        float a = F_LUT[abs(I - lastI)], v = Tc[y];
        J = v + a * (J - v); Xc[i] = J;
        lastI = I;
    }
    lastI = img[(H - 1) * W + x];
    for (int y = H - 2; y >= 0; y--) {
        int i = y * W + x, I = img[i];
        float a = F_LUT[abs(I - lastI)], v = Xc[i];
        J = v + a * (J - v); Xc[i] = J;
        lastI = I;
    }
}

__kernel __attribute__((reqd_work_group_size(64, 1, 1))) QSG_HALF
void rf_q_row_fused(__global const float2* nd, __global const uchar* img, __global float2* dst,
                    __global uchar* imgq, int W, int H, int QW_,
                    __local float2* J, __local float* A, __local uchar* G) {
    int line = get_group_id(0), lid = get_local_id(0);
    __local float sm[64];
    __local float2 sb[64];
    int y0 = 2 * line, y1 = min(y0 + 1, H - 1);
    size_t r0 = (size_t)y0 * W, r1 = (size_t)y1 * W, oq = (size_t)line * QW_;
    for (int j = lid; j < QW_; j += 64) {
        int x0 = 2 * j, x1 = min(x0 + 1, W - 1);
        J[j] = nd[r0 + x0] + nd[r0 + x1] + nd[r1 + x0] + nd[r1 + x1];
        uchar g = (uchar)(((int)img[r0 + x0] + (int)img[r0 + x1] + (int)img[r1 + x0] + (int)img[r1 + x1] + 2) >> 2);
        G[j] = g;
        imgq[oq + j] = g;
    }
    barrier(CLK_LOCAL_MEM_FENCE);
    for (int j = lid; j < QW_; j += 64)
        A[j] = j + 1 < QW_ ? Q_LUT[abs((int)G[j + 1] - (int)G[j])] : 0.0f;
    barrier(CLK_LOCAL_MEM_FENCE);
    int C = (QW_ + 63) / 64, j0 = min(lid * C, QW_), j1 = min(j0 + C, QW_);
    float M = 1.0f;
    float2 B = 0.0f;
    for (int j = j0; j < j1; j++) { float m = j > 0 ? A[j - 1] : 0.0f; M *= m; B = m * B + (1.0f - m) * J[j]; }
    sm[lid] = M; sb[lid] = B;
    barrier(CLK_LOCAL_MEM_FENCE);
    affine_scan(sm, sb, lid);
    float2 v = lid > 0 ? sb[lid - 1] : 0.0f;
    for (int j = j0; j < j1; j++) { float m = j > 0 ? A[j - 1] : 0.0f; v = m * v + (1.0f - m) * J[j]; J[j] = v; }
    barrier(CLK_LOCAL_MEM_FENCE);
    int r = 63 - lid;
    M = 1.0f; B = 0.0f;
    for (int j = j1 - 1; j >= j0; j--) { float m = j < QW_ - 1 ? A[j] : 0.0f; M *= m; B = m * B + (1.0f - m) * J[j]; }
    sm[r] = M; sb[r] = B;
    barrier(CLK_LOCAL_MEM_FENCE);
    affine_scan(sm, sb, r);
    v = r > 0 ? sb[r - 1] : 0.0f;
    for (int j = j1 - 1; j >= j0; j--) { float m = j < QW_ - 1 ? A[j] : 0.0f; v = m * v + (1.0f - m) * J[j]; J[j] = v; }
    barrier(CLK_LOCAL_MEM_FENCE);
    for (int j = lid; j < QW_; j += 64) dst[oq + j] = J[j];
}

__kernel __attribute__((reqd_work_group_size(64, 1, 1))) QSG_HALF
void rf_q_col_robust_fused(__global const float2* src, __global float2* nd, __global const uchar* imgq,
                           int W, int H, int QW_, int QH_, float tau,
                           __local float2* J, __local float* A, __local uchar* G) {
    int x = get_group_id(0), lid = get_local_id(0);
    __local float sm[64];
    __local float2 sb[64];
    for (int j = lid; j < QH_; j += 64) {
        size_t s = (size_t)j * QW_ + x;
        J[j] = src[s];
        G[j] = imgq[s];
    }
    barrier(CLK_LOCAL_MEM_FENCE);
    for (int j = lid; j < QH_; j += 64)
        A[j] = j + 1 < QH_ ? Q_LUT[abs((int)G[j + 1] - (int)G[j])] : 0.0f;
    barrier(CLK_LOCAL_MEM_FENCE);
    int C = (QH_ + 63) / 64, j0 = min(lid * C, QH_), j1 = min(j0 + C, QH_);
    float M = 1.0f;
    float2 B = 0.0f;
    for (int j = j0; j < j1; j++) { float m = j > 0 ? A[j - 1] : 0.0f; M *= m; B = m * B + (1.0f - m) * J[j]; }
    sm[lid] = M; sb[lid] = B;
    barrier(CLK_LOCAL_MEM_FENCE);
    affine_scan(sm, sb, lid);
    float2 v = lid > 0 ? sb[lid - 1] : 0.0f;
    for (int j = j0; j < j1; j++) { float m = j > 0 ? A[j - 1] : 0.0f; v = m * v + (1.0f - m) * J[j]; J[j] = v; }
    barrier(CLK_LOCAL_MEM_FENCE);
    int r = 63 - lid;
    M = 1.0f; B = 0.0f;
    for (int j = j1 - 1; j >= j0; j--) { float m = j < QH_ - 1 ? A[j] : 0.0f; M *= m; B = m * B + (1.0f - m) * J[j]; }
    sm[r] = M; sb[r] = B;
    barrier(CLK_LOCAL_MEM_FENCE);
    affine_scan(sm, sb, r);
    v = r > 0 ? sb[r - 1] : 0.0f;
    for (int j = j1 - 1; j >= j0; j--) { float m = j < QH_ - 1 ? A[j] : 0.0f; v = m * v + (1.0f - m) * J[j]; J[j] = v; }
    barrier(CLK_LOCAL_MEM_FENCE);
    int x0 = 2 * x;
    float inv_tau = 1.0f / tau;
    for (int j = lid; j < QH_; j += 64) {
        float2 f = J[j];
        if (f.y <= 1e-6f) continue;
        float df = f.x / f.y;
        int y0 = 2 * j;
        for (int dy = 0; dy < 2; dy++) {
            int yy = y0 + dy;
            if (yy >= H) continue;
            size_t row = (size_t)yy * W;
            for (int dx = 0; dx < 2; dx++) {
                int xx = x0 + dx;
                if (xx >= W) continue;
                size_t s = row + xx;
                float2 u = nd[s];
                if (u.y > 0.0f) {
                    float d = u.x / u.y, w = native_exp(-fabs(d - df) * inv_tau);
                    nd[s] = (float2)(u.x * w, u.y * w);
                }
            }
        }
    }
}

__kernel void plane_solve(__global const float* X, __global float2* nd, __global float* ex, int W, int H) {
    int x = get_global_id(0), y = get_global_id(1), s = y * W + x, n = W * H;
    float m0 = X[s], m1 = X[n + s], m2 = X[2 * n + s], m3 = X[3 * n + s], m4 = X[4 * n + s], m5 = X[5 * n + s];
    float b0 = X[6 * n + s], b1 = X[7 * n + s], b2 = X[8 * n + s];
    float df0 = m0 > 1e-9f ? b0 / m0 : 0.0f, df = df0, r2 = 0.0f;
    if (m0 > 1e-6f) {
        r2 = X[9 * n + s] / m0 - df0 * df0;
        /* centered form: means and central moments first (float32-friendly) */
        float iw = 1.0f / m0, mx = m1 * iw, my = m2 * iw;
        float sxx = m3 * iw - mx * mx + PLANE_LAM, sxy = m4 * iw - mx * my, syy = m5 * iw - my * my + PLANE_LAM;
        float sxd = b1 * iw - mx * df0, syd = b2 * iw - my * df0;
        float det = sxx * syy - sxy * sxy;
        if (det > 1e-12f) {
            float bx = (syy * sxd - sxy * syd) / det, by = (sxx * syd - sxy * sxd) / det;
            float d1 = df0 + bx * ((x - 0.5f * W) * 0.01f - mx) + by * ((y - 0.5f * H) * 0.01f - my);
            if (d1 > 0.5f && fabs(d1 - df0) < 20.0f) { df = d1; r2 -= bx * sxd + by * syd; }
        }
    }
    nd[s] = (float2)(df * m0, m0);
    ex[s] = fabs(df - df0) + RES_K * sqrt(max(r2, 0.0f));   /* extrapolation amount + rms seed residual: fill uncertainty */
}

__kernel void seed_plane(__global const float* disp, __global const float* conf, __global const uchar* img,
                         __global float* dout, __global float2* nd, __global float* q, int W, int H, __global const float2* sp) {
    int x = get_global_id(0), y = get_global_id(1), s = y * W + x;
    float d = disp[s];
    dout[s] = d;
    if (conf[s] < FILL_T || d < 1.0f) return;
    float I = img[s];
    float m0 = 0, m1 = 0, m2 = 0, m3 = 0, m4 = 0, m5 = 0, b0 = 0, b1 = 0, b2 = 0;
    for (int v = -SP_R; v <= SP_R; v += 2) {
        int yy = clamp(y + v, 0, H - 1);
        for (int u = -SP_R; u <= SP_R; u += 2) {
            int q = yy * W + clamp(x + u, 0, W - 1);
            float2 pq = sp[q];   /* (disp, guide) of a seed (conf >= FILL_T, d >= 1: halfconf), x = -1 otherwise */
            float dq = pq.x;
            if (dq < 0.0f) continue;
            float w = native_exp(-(float)(u * u + v * v) * (0.5f / (SP_SS * SP_SS)) - fabs(pq.y - I) * (1.0f / SP_SR));
            float fu = u, fv = v;
            m0 += w; m1 += w * fu; m2 += w * fv; m3 += w * fu * fu; m4 += w * fu * fv; m5 += w * fv * fv;
            b0 += w * dq; b1 += w * dq * fu; b2 += w * dq * fv;
        }
    }
    float iw = 1.0f / m0, mx = m1 * iw, my = m2 * iw, d0 = b0 * iw;
    float sxx = m3 * iw - mx * mx + SP_LAM, sxy = m4 * iw - mx * my, syy = m5 * iw - my * my + SP_LAM;
    float sxd = b1 * iw - mx * d0, syd = b2 * iw - my * d0, det = sxx * syy - sxy * sxy;
    float d1 = d0;
    if (det > 1e-9f) d1 = d0 - (syy * sxd - sxy * syd) / det * mx - (sxx * syd - sxy * sxd) / det * my;
    q[s] /= 1.0f + SP_QK * fabs(d1 - d);   /* misfit to the local plane: less precise */
    if (fabs(d1 - d) < SP_GATE) { dout[s] = d1; if (nd[s].y > 0.0f) nd[s] = (float2)(d1 * nd[s].y, nd[s].y); }
}

inline float final_disp(__global const float* disp, __global const float* conf, __global const float2* nd, int s) {
    float d = disp[s];
    float2 f = nd[s];
    if (conf[s] >= FILL_T) return d;
    float df = f.y > FILL_MIN ? f.x / f.y : d;
    return df >= 0.5f ? df : 0.0f;
}

__kernel QSG_HALF void downscale_u8(__global const uchar* src, __global uchar* dst, int FW_, int FH_, int PW_, int PH_) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= PW_ || y >= PH_) return;
    float sx = (float)FW_ / (float)PW_, sy = (float)FH_ / (float)PH_;
    float x0 = x * sx, x1 = (x + 1) * sx;
    float y0 = y * sy, y1 = (y + 1) * sy;
    int ix0 = (int)floor(x0), ix1 = min((int)ceil(x1), FW_);
    int iy0 = (int)floor(y0), iy1 = min((int)ceil(y1), FH_);
    float acc = 0.0f, wsum = 0.0f;
    for (int iy = iy0; iy < iy1; iy++) {
        float wy = min((float)(iy + 1), y1) - max((float)iy, y0);
        size_t row = (size_t)iy * FW_;
        for (int ix = ix0; ix < ix1; ix++) {
            float wx = min((float)(ix + 1), x1) - max((float)ix, x0);
            float w = wx * wy;
            acc += w * (float)src[row + ix];
            wsum += w;
        }
    }
    dst[(size_t)y * PW_ + x] = convert_uchar_sat_rte(acc / max(wsum, 1e-6f));
}

__kernel QSG_HALF void fill_up(__global const float* disp, __global const float* conf, __global const float2* nd,
                      __global float* dfull, __global float* cfull, __global const float* q, __global const float* ex, int W, int H,
                      __global uchar* seed, __global const float* pd, __global const float* pcf, int hasprev,
                      __global const uchar* fullL, __global const uchar* img, int OW, int OH) {
    int X = get_global_id(0), Y = get_global_id(1);
    if (X >= OW || Y >= OH) return;
    float invSX = (float)W / (float)OW, invSY = (float)H / (float)OH;
    int s = min((int)((Y + 0.5f) * invSY), H - 1) * W + min((int)((X + 0.5f) * invSX), W - 1);
    float d = disp[s], c = conf[s];
    float2 f = nd[s];
    float df = f.y > FILL_MIN ? f.x / f.y : d;
    if (c < FILL_T) {
        d = df >= 0.5f ? df : 0.0f;
        c = f.y > FILL_MIN ? FILL_W * DSC(d) * pow(f.y, 0.75f) / (1.0f + 2.0f * fabs(df - disp[s])) / (1.0f + EX_K * ex[s]) : 0.0f;  /* filled pixels interleave with weak seeds */
    } else c = DSC(d) * c * q[s] * sqrt(q[s]) / (1.0f + KEEP_DIS * fabs(df - d));
    /* upsampling: bilinear over the 2x2 nearest grid pixels when they agree within
       UP_TOL, else guide-snapped nearest neighbor against native fullL (no flying pixels across depth edges) */
    float fx = clamp((X + 0.5f) * invSX - 0.5f, 0.0f, W - 1.0f), fy = clamp((Y + 0.5f) * invSY - 0.5f, 0.0f, H - 1.0f);
    int x0 = (int)fx, y0 = (int)fy, x1 = min(x0 + 1, W - 1), y1 = min(y0 + 1, H - 1);
    float ax = fx - x0, ay = fy - y0;
    int i00 = y0 * W + x0, i01 = y0 * W + x1, i10 = y1 * W + x0, i11 = y1 * W + x1;
    float d00 = final_disp(disp, conf, nd, i00), d01 = final_disp(disp, conf, nd, i01);
    float d10 = final_disp(disp, conf, nd, i10), d11 = final_disp(disp, conf, nd, i11);
    float lo = min(min(d00, d01), min(d10, d11)), hi = max(max(d00, d01), max(d10, d11));
    size_t o = (size_t)Y * OW + X;
    if (lo > 0.0f && hi - lo <= UP_TOL) {
        d = (1 - ay) * ((1 - ax) * d00 + ax * d01) + ay * ((1 - ax) * d10 + ax * d11);
    } else if (hi > 0.0f) {
        int Ic = (int)fullL[o];
        float bcost = 1e9f, bd = d;
        float e00 = d00 > 0.0f ? (float)abs(Ic - (int)img[i00]) + 2.0f * (ax + ay) : 1e9f;
        float e01 = d01 > 0.0f ? (float)abs(Ic - (int)img[i01]) + 2.0f * ((1.0f - ax) + ay) : 1e9f;
        float e10 = d10 > 0.0f ? (float)abs(Ic - (int)img[i10]) + 2.0f * (ax + (1.0f - ay)) : 1e9f;
        float e11 = d11 > 0.0f ? (float)abs(Ic - (int)img[i11]) + 2.0f * ((1.0f - ax) + (1.0f - ay)) : 1e9f;
        if (e00 < bcost) { bcost = e00; bd = d00; }
        if (e01 < bcost) { bcost = e01; bd = d01; }
        if (e10 < bcost) { bcost = e10; bd = d10; }
        if (e11 < bcost) { bcost = e11; bd = d11; }
        d = bd;
    }
    d *= (float)OW / (float)W;
    if (hasprev) {   /* temporal stage fused (when no full-res stage follows), as temporal_full */
        float p = pd[o], cp = pcf[o];
        bool both = d > 0.0f && p > 0.0f;
        float diff = both ? fabs(d - p) : 0.0f;
        bool agree = both && diff < TEMP_T * (1.0f + d * TEMP_TD);
        float wp = TEMP_A * cp, dn = agree ? (c * d + wp * p) / max(c + wp, 1e-6f) : d;
        if (agree || TEMP_PEN) c = c / (1.0f + TEMP_K * diff / (1.0f + d * TEMP_TD)) + (agree ? TEMP_B * cp : 0.0f);
        d = dn;
    }
    dfull[o] = d;
    cfull[o] = c;
}

#define NB (2 * FR + 1)

__kernel QSG_HALF void dtv(__global const uchar8* C, __global uchar8* V, __global const uchar* img,
                  int W, int H, float k1, float k2, int nc, int first) {
    dtv_body(C, V, img, W, H, k1, k2, nc, first, get_global_id(0), get_global_id(1));
}

#define NPX 4

__kernel void cost4m(__global const uint* cl_, __global const uint2* crm, __global const uint* ml,
                     __global uchar8* C, int W, int nc, int odd, __global const int* deffp, int cmp) {
    /* Phase S: cmp (GPU-only, Adreno): for D_eff <= 64 the even volume is stored compact, 8 chunks (64 B) per pixel
       (the 8-lane wave kernels read it with that stride) */
    int ncs = (cmp && deffp[0] <= 64) ? 8 : nc;
    int t = get_global_id(0), x = NPX * get_global_id(1), y = get_global_id(2);
    if (8 * t >= deffp[0]) {   /* FRANGE: beyond the frame's disparity range (odd chunks < DS / 8 <= D_eff always run) */
#if FR_FILL
        for (int p = 0; p < NPX; p++) C[((size_t)y * W + x + p) * nc + t] = (uchar8)255;   /* the wave SGM reads its lanes' chunks */
#endif
        return;
    }
    int W2 = CELL * W, d0 = t * 8;
    ushort a[NPX][8];
    #pragma unroll
    for (int p = 0; p < NPX; p++)
        #pragma unroll
        for (int k = 0; k < 8; k++) a[p][k] = 0;
    for (int j = 0; j < CELL; j++)
        for (int ii = 0; ii < CELL; ii++) {
            int X = CELL * x + ii, row = (CELL * y + j) * W2;
            uint l[NPX], m[NPX];
            ushort nl[NPX];
            #pragma unroll
            for (int p = 0; p < NPX; p++) { l[p] = cl_[row + X + CELL * p]; m[p] = ml[row + X + CELL * p]; nl[p] = (ushort)popcount(m[p]); }
            #pragma unroll
            for (int k = 1 - NPX; k < 8; k++) {
                int xr = X - CELL * (d0 + k) - OFFH * odd, xc = row + clamp(xr, 0, W2 - 1);
                uint2 rm = crm[xc];
                uint r = rm.x, mq = rm.y;
                bool ok = xr >= 0 && xr < W2;
                #pragma unroll
                for (int p = 0; p < NPX; p++) {
                    int kk = k + p;
                    if (kk >= 0 && kk < 8) {
                        uint mm = m[p] & mq;
                        /* bits dropped by the right mask count half a mismatch (doubled scale) */
                        uint tt = (l[p] ^ r) & mm, dd = m[p] & ~mq;   /* 2 pop(t) + pop(d) = pop(t) + pop(t | d), one 64-bit popcount */
                        a[p][kk] += ok ? (ushort)popcount(as_ulong((uint2)(tt, tt | dd))) : (ushort)(2 * INV);
                    }
                }
            }
        }
    #pragma unroll
    for (int p = 0; p < NPX; p++) {
        ushort8 v = (ushort8)(a[p][0], a[p][1], a[p][2], a[p][3], a[p][4], a[p][5], a[p][6], a[p][7]);
        C[((size_t)y * W + x + p) * ncs + t] = convert_uchar8_sat((v + (ushort8)(1 << (CSH - 1))) >> (ushort8)CSH);
    }
}

#define QTY %(QTY)d

__kernel void q_prep(__global const uchar* bl, __global const uchar* br, __global uchar* q, int oq, int QW, int QH) {
    q += oq;
    int x = get_global_id(0), y = get_global_id(1), W2 = 2 * CELL * QW;
    if (x >= QW || y >= QH) return;   /* Phase 7: rounded-up launch */
    int sl = 0, sr = 0;
    for (int j = 0; j < 2 * CELL; j++)
        for (int i = 0; i < 2 * CELL; i++) { int o = (2 * CELL * y + j) * W2 + 2 * CELL * x + i; sl += bl[o]; sr += br[o]; }
    q[y * QW + x] = (uchar)((sl + (1 << (QSH - 1))) >> QSH);
    q[QW * QH + y * QW + x] = (uchar)((sr + (1 << (QSH - 1))) >> QSH);
}

__kernel void q_census(__global const uchar* q, int oq, __global uint* cen, int oc, int ps, int QW, int QH) {   /* ps: output row pitch (uints) */
    q += oq; cen += oc;
    int x = get_global_id(0), y = get_global_id(1), v = get_global_id(2);
    if (x >= QW || y >= QH) return;   /* Phase 7: rounded-up launch */
    __global const uchar* im = q + v * QW * QH;
    int c = im[y * QW + x];
    uint bits = 0;
    int k = 0;
    for (int dy = -2; dy <= 2; dy++)
        for (int dx = -2; dx <= 2; dx++) {
            if (dy == 0 && dx == 0) continue;
            int qq = im[clamp(y + dy, 0, QH - 1) * QW + clamp(x + dx, 0, QW - 1)];
            bits |= (uint)(qq < c) << k;
            k++;
        }
    cen[(v * QH + y) * ps + x] = bits;
}

__kernel void q_deff(__global int* hist, __global int* deff, int dMaxEff) {
    int dm = 0;
    for (int d = 0; d < QD; d++) { if (hist[d] >= QMIN) dm = d; hist[d] = 0; }
    int e = ((2 * dm + FR_MARGIN + 15) / 16) * 16;
    deff[0] = clamp(e, 32, dMaxEff);
}

__kernel void copy_g(__global const uint4* g, __global uint4* gh) { gh[get_global_id(0)] = g[get_global_id(0)]; }

#ifdef cl_qcom_subgroup_shuffle
#pragma OPENCL EXTENSION cl_qcom_subgroup_shuffle : enable
#pragma OPENCL EXTENSION cl_qcom_reqd_sub_group_size : enable
#pragma OPENCL EXTENSION cl_khr_subgroups : enable
/* Phase S: wave work-group size (128 = one full wave, 64 = a half wave); pixels per work-group */
#define WLS %(WLS)d
#define WSG %(WSG)s
#define PP8 (WLS / 8)
#define NL (NT <= 8 ? 8 : NT <= 16 ? 16 : 32)   /* lanes per pixel: NT rounded up to a power of two (node) */
#define LOK (NL == NT || sub < NT)   /* lane of a real disparity chunk (node: NT not a power of two) */
#define PP16 (WLS / NL)   /* pixels per work-group, NL lanes each */
#define WLSA8 %(WLSA8)d
#define WSGA8 %(WSGA8)s
#define PP8A (WLSA8 / 8)
#define SV8S %(SV8S)d   /* 8-lane Sv pixel stride: 16 (GPU-only, Lr in the upper half), NT (GPU+CPU: the CPU reads Sv) */
#define LD8(i) %(LD8)s   /* 8-lane Ld scratch: V's upper half when NT >= 16, else the Ld buffer */
#define SH_UP(v) qcom_sub_group_shuffle_up(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)
#define SH_DN(v) qcom_sub_group_shuffle_down(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)

#define SH_UPO(v, o) qcom_sub_group_shuffle_up(v, (uint)(o), CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)
#define SH_DNO(v, o) qcom_sub_group_shuffle_down(v, (uint)(o), CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)
/* 16 lanes per pixel (sub = lane %% 16), 8 disparities per lane, 8 pixels per wave */
inline int8 wst8(int8 L, int8 c, int P1_, int p2, int mp, int sub) {
    int lft = SH_UP(L.s7), rgt = SH_DN(L.s0);
    if (sub == 0) lft = BIG;
    if (sub == NT - 1) rgt = BIG;
    int8 lm = (int8)(lft, L.s0, L.s1, L.s2, L.s3, L.s4, L.s5, L.s6);
    int8 lp = (int8)(L.s1, L.s2, L.s3, L.s4, L.s5, L.s6, L.s7, rgt);
    return c + min(min(L, min(lm, lp) + P1_), mp + p2) - mp;
}
/* min over the 16 lanes of a pixel (butterfly; partners never leave the group) */
inline int gmin16(int v, int sub) {
    /* min within each group of 8 lanes (rotations stay inside the group), then across the two halves */
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 4u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 2u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    { int u = SH_UPO(v, 8), d = SH_DNO(v, 8); v = min(v, (sub & 8) ? u : d); }
#if NL >= 32   /* Phase 7: D 256 -> 32 lanes per pixel */
    { int u = SH_UPO(v, 16), d = SH_DNO(v, 16); v = min(v, (sub & 16) ? u : d); }
#endif
    return v;
}

__kernel __attribute__((reqd_work_group_size(WLS, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSG)))
void sgmA_w(__global const uchar8* C, __global const uchar* img, __global uchar8* Ld, __global uchar8* Sv, __global uchar8* Lr,
            int W, int H, int P1_, int P2_, __global uchar8* V, float k1, float k2, int fuse, __global const int* deffp, __global uchar* pp, int svs) {
    /* Phase S: Sv pixel stride svs (uchar8 units): 16 = plain (the CPU reads it), 32 = Sv and Lr interleaved per pixel */
    const int nd = deffp[0] >> 3;   /* chunks beyond the frame range read as cost 255 (no fill in cost4m) */
    if (nd <= 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int g = get_group_id(0), l = get_local_id(0), p = l / NL, sub = l %% NL;
    int8 L = 0;
    int mp = 0;
    float8 J = 0.0f;   /* fused vertical DT of the even volume (fuse = 1), exactly as vbody / dtv_even */
    if (g < W / PP16) {
        int x = g * PP16 + p, lastI = img[x];
        for (int y = 0; y < H; y++) {
            int i = y * W + x, I = img[i];
            uchar8 cu = (sub < nd ? C[(size_t)i * NT + sub] : (uchar8)255);
            int8 c = convert_int8(cu >> (uchar)1);
            if (fuse) {
                float8 cf = convert_float8(cu) * (VS / 2);
                J = y == 0 ? cf : cf + A_LUT[abs(I - lastI)] * (J - cf);
                if (LOK) V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = y == 0 ? c : wst8(L, c, P1_, GPEN(i, i - W), mp, sub);
            mp = gmin16(hmin8(L), sub);
            if (LOK) Ld[(size_t)i * NT + sub] = convert_uchar8(L);
            lastI = I;
        }
        lastI = img[(H - 1) * W + x];
        for (int s = 0; s < H; s++) {
            int y = H - 1 - s, i = y * W + x, I = img[i];
            int8 c = convert_int8((sub < nd ? C[(size_t)i * NT + sub] : (uchar8)255) >> (uchar)1);
            if (fuse) {
                float8 v = LOK ? convert_float8(V[(size_t)i * NT + sub]) : (float8)0.0f;
                J = s == 0 ? v : v + A_LUT[abs(I - lastI)] * (J - v);
                if (LOK) V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = s == 0 ? c : wst8(L, c, P1_, GPEN(i, i + W), mp, sub);
            mp = gmin16(hmin8(L), sub);
            if (LOK) Sv[(size_t)i * svs + sub] = convert_uchar8((L + convert_int8(Ld[(size_t)i * NT + sub]) + 1) >> 1);
            lastI = I;
        }
    } else {
        int row = ((g - W / PP16) * PP16 + p) * W, lastI = img[row];
        for (int x = 0; x < W; x++) {
            int i = row + x, I = img[i];
            int8 c = convert_int8((sub < nd ? C[(size_t)i * NT + sub] : (uchar8)255) >> (uchar)1);
            L = x == 0 ? c : wst8(L, c, P1_, GPEN(i, i - 1), mp, sub);
            mp = gmin16(hmin8(L), sub);
            if (LOK) Sv[(size_t)i * svs + NT + sub] = convert_uchar8(L);   /* Lr after the pixel's Sv (svs 32) */
#if SGMF_ON   /* SGM-Forest (item 7): P1 = winner of the forward horizontal path (first minimum, lanes inside D_eff) */
            { int pk = gmin16(sub < nd ? hmin8((L << 8) | ((int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub)) : BIG, sub) & 255; if (sub == 0) pp[i] = (uchar)pk; }
#endif
            lastI = I;
        }
    }
}

/* sqw: S / 4 band as a 24-byte chunk window per pixel (chunks (d - FR) >> 3 .. + 2, see band_put) */
__kernel __attribute__((reqd_work_group_size(WLS, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSG)))
void sgmB_w(__global const uchar8* C, __global const uchar* img, __global const uchar8* Sv, __global const uchar8* Lr,
            __global float* disp, __global int* dright, __global uchar8* sqw, int W, int H, int P1_, int P2_, __global const int* deffp,
            __global const uchar* pp, __global const uchar* lut, int svs) {
    const int nd = deffp[0] >> 3;
    if (nd <= 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int l = get_local_id(0), p = l / NL, sub = l %% NL, row = (get_group_id(0) * PP16 + p) * W;
    int8 L = 0, M = BIG, dv = (int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub;
    int mp = 0, lastI = img[row + W - 1];
#if SGMF_ON
    int p1n = pp[row + W - 1];   /* P1 of the next pixel (prefetched one step ahead) */
#endif
    for (int s = 0; s < W; s++) {
        int x = W - 1 - s, i = row + x, I = img[i];
        size_t o = (size_t)i * NT + sub;
#if SGMF_ON
        int p1 = p1n; if (x > 0) p1n = pp[i - 1];
#endif
        int8 c = convert_int8((sub < nd ? C[o] : (uchar8)255) >> (uchar)1);
        L = s == 0 ? c : wst8(L, c, P1_, GPEN(i, i + 1), mp, sub);
        mp = gmin16(hmin8(L), sub);
        size_t os = (size_t)i * svs + (LOK ? sub : 0);
        int8 S = L + 2 * convert_int8(Sv[os]) + convert_int8(Sv[os + NT]);   /* Lr interleaved after Sv (sgmA_w) */
        int8 key = LOK ? (S << 8) | dv : (int8)BIG;
        int d = gmin16(hmin8(key), sub) & 255;
        int nxt = SH_DN(M.s0);
        if (sub == NT - 1) nxt = BIG;
        M = min(key, (int8)(M.s1, M.s2, M.s3, M.s4, M.s5, M.s6, M.s7, nxt));
#if SGMF_ON   /* SGM-Forest selector (P0 vs P1, tabulated forest): the chosen disparity and its band window */
        if (lut[d * 255 + clamp(p1 - d, -127, 127) + 127]) d = p1;
#endif
        int sl = sub - ((d - FR) >> 3);
        if (LOK && sl >= 0 && sl < 3) sqw[(size_t)i * 3 + sl] = convert_uchar8_sat((S + 2) >> 2);
        if (sub == 0) { disp[i] = (float)d; dright[i] = M.s0 & 255; }
        lastI = I;
    }
}
/* ---- 8 lanes per pixel (frame range D_eff <= 64): generated from the 16-lane kernels ---- */
inline int8 wst8_8(int8 L, int8 c, int P1_, int p2, int mp, int sub) {
    int lft = SH_UP(L.s7), rgt = SH_DN(L.s0);
    if (sub == 0) lft = BIG;
    if (sub == 7) rgt = BIG;
    int8 lm = (int8)(lft, L.s0, L.s1, L.s2, L.s3, L.s4, L.s5, L.s6);
    int8 lp = (int8)(L.s1, L.s2, L.s3, L.s4, L.s5, L.s6, L.s7, rgt);
    return c + min(min(L, min(lm, lp) + P1_), mp + p2) - mp;
}
/* min over the 8 lanes of a pixel (rotations stay inside the aligned group of 8) */
inline int gmin8(int v, int sub) {
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 4u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 2u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    return v;
}

__kernel __attribute__((reqd_work_group_size(WLSA8, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSGA8)))
void sgmA_w8(__global const uchar8* C, __global const uchar* img, __global uchar8* Ld, __global uchar8* Sv, __global uchar8* Lr,
            int W, int H, int P1_, int P2_, __global uchar8* V, float k1, float k2, int fuse, __global const int* deffp, __global uchar* pp, int cs) {
    /* cs: C pixel stride (uchar8 units): 16, or 8 when cost4m stored the volume compact (GPU-only) */
    const int nd = deffp[0] >> 3;   /* chunks beyond the frame range read as cost 255 (no fill in cost4m) */
    if (nd > 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int g = get_group_id(0), l = get_local_id(0), p = l / 8, sub = l %% 8;
    int8 L = 0;
    int mp = 0;
    float8 J = 0.0f;   /* fused vertical DT of the even volume (fuse = 1), exactly as vbody / dtv_even */
    if (g < W / PP8A) {
        int x = g * PP8A + p, lastI = img[x];
        for (int y = 0; y < H; y++) {
            int i = y * W + x, I = img[i];
            uchar8 cu = (sub < nd ? C[(size_t)i * cs + sub] : (uchar8)255);
            int8 c = convert_int8(cu >> (uchar)1);
            if (fuse) {
                float8 cf = convert_float8(cu) * (VS / 2);
                J = y == 0 ? cf : cf + A_LUT[abs(I - lastI)] * (J - cf);
                V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = y == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i - W), mp, sub);
            mp = gmin8(hmin8(L), sub);
            LD8(i) = convert_uchar8(L);   /* Phase S: Ld in V's unused upper half (8 lanes: chunks >= 8 unused) */
            lastI = I;
        }
        lastI = img[(H - 1) * W + x];
        for (int s = 0; s < H; s++) {
            int y = H - 1 - s, i = y * W + x, I = img[i];
            int8 c = convert_int8((sub < nd ? C[(size_t)i * cs + sub] : (uchar8)255) >> (uchar)1);
            if (fuse) {
                float8 v = convert_float8(V[(size_t)i * NT + sub]);
                J = s == 0 ? v : v + A_LUT[abs(I - lastI)] * (J - v);
                V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = s == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i + W), mp, sub);
            mp = gmin8(hmin8(L), sub);
            Sv[(size_t)i * SV8S + sub] = convert_uchar8((L + convert_int8(LD8(i)) + 1) >> 1);
            lastI = I;
        }
    } else {
        int ry = (g - W / PP8A) * PP8A + p, rok = ry < H;   /* row guard (H %% PP8A != 0) */
        int row = min(ry, H - 1) * W, lastI = img[row];
        for (int x = 0; x < W; x++) {
            int i = row + x, I = img[i];
            int8 c = convert_int8((sub < nd ? C[(size_t)i * cs + sub] : (uchar8)255) >> (uchar)1);
            L = x == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i - 1), mp, sub);
            mp = gmin8(hmin8(L), sub);
            if (rok) Sv[(size_t)i * SV8S + 8 + sub] = convert_uchar8(L);   /* Phase S: Lr in the unused upper half of Sv (8 lanes) */
#if SGMF_ON   /* SGM-Forest (item 7): P1 = winner of the forward horizontal path (first minimum, lanes inside D_eff) */
            { int pk = gmin8(sub < nd ? hmin8((L << 8) | ((int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub)) : BIG, sub) & 255; if (sub == 0) pp[i] = (uchar)pk; }
#endif
            lastI = I;
        }
    }
}

/* sqw: S / 4 band as a 24-byte chunk window per pixel (chunks (d - FR) >> 3 .. + 2, see band_put) */
__kernel __attribute__((reqd_work_group_size(WLS, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSG)))
void sgmB_w8(__global const uchar8* C, __global const uchar* img, __global const uchar8* Sv, __global const uchar8* Lr,
            __global float* disp, __global int* dright, __global uchar8* sqw, int W, int H, int P1_, int P2_, __global const int* deffp,
            __global const uchar* pp, __global const uchar* lut, int cs) {
    const int nd = deffp[0] >> 3;
    if (nd > 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int l = get_local_id(0), p = l / 8, sub = l %% 8, row = (get_group_id(0) * PP8 + p) * W;
    int8 L = 0, M = BIG, dv = (int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub;
    int mp = 0, lastI = img[row + W - 1];
#if SGMF_ON
    int p1n = pp[row + W - 1];   /* P1 of the next pixel (prefetched one step ahead) */
#endif
    for (int s = 0; s < W; s++) {
        int x = W - 1 - s, i = row + x, I = img[i];
        size_t o = (size_t)i * SV8S + sub;
#if SGMF_ON
        int p1 = p1n; if (x > 0) p1n = pp[i - 1];
#endif
        int8 c = convert_int8((sub < nd ? C[(size_t)i * cs + sub] : (uchar8)255) >> (uchar)1);
        L = s == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i + 1), mp, sub);
        mp = gmin8(hmin8(L), sub);
        int8 S = L + 2 * convert_int8(Sv[o]) + convert_int8(Sv[o + 8]);   /* Lr in Sv's upper half (sgmA_w8) */
        int8 key = (S << 8) | dv;
        int d = gmin8(hmin8(key), sub) & 255;
        int nxt = SH_DN(M.s0);
        if (sub == 7) nxt = BIG;
        M = min(key, (int8)(M.s1, M.s2, M.s3, M.s4, M.s5, M.s6, M.s7, nxt));
#if SGMF_ON   /* SGM-Forest selector (P0 vs P1, tabulated forest): the chosen disparity and its band window */
        if (lut[d * 255 + clamp(p1 - d, -127, 127) + 127]) d = p1;
#endif
        int sl = sub - ((d - FR) >> 3);
        if (sl >= 0 && sl < 3) sqw[(size_t)i * 3 + sl] = convert_uchar8_sat((S + 2) >> 2);
        if (sub == 0) { disp[i] = (float)d; dright[i] = M.s0 & 255; }
        lastI = I;
    }
}
#define WAVE_SGM 1
#else
inline void pstep(int* L, __global const uchar* cp, int P1_, int p2, int mp, int dl, int de) {
    int prev = BIG;
    for (int d = 0; d < dl; d++) {   /* dl: disparity limit (frame range: 64 when the device uses 8 lanes) */
        int nxt = d < dl - 1 ? L[d + 1] : BIG, cur = L[d];
        L[d] = ((d < de ? cp[d] : 255) >> 1) + min(min(cur, min(prev, nxt) + P1_), mp + p2) - mp;
        prev = cur;
    }
}
inline int pinit(int* L, __global const uchar* cp, int dl, int de) { int m = BIG; for (int d = 0; d < D; d++) { L[d] = d < dl ? (d < de ? cp[d] : 255) >> 1 : BIG; m = min(m, L[d]); } return m; }
inline int pmin(const int* L, int dl) { int m = BIG; for (int d = 0; d < dl; d++) m = min(m, L[d]); return m; }

__kernel void sgmA_w(__global const uchar* C, __global const uchar* img, __global uchar* Ld, __global uchar* Sv, __global uchar* Lr,
                     int W, int H, int P1_, int P2_, __global uchar* V, float k1, float k2, int fuse, int dl, __global const int* deffp, __global uchar* pp) {   /* fuse unsupported here */
    const int de = deffp[0], dp = min(dl, de);   /* SGM-Forest P1: first minimum over d < dp (as the wave lanes) */
    int g = get_global_id(0), L[D], mp;
    if (g < W) {
        int x = g, lastI = img[x];
        for (int y = 0; y < H; y++) {
            int i = y * W + x, I = img[i];
            if (y == 0) mp = pinit(L, C + (size_t)i * D, dl, de); else { pstep(L, C + (size_t)i * D, P1_, GPEN(i, i - W), mp, dl, de); mp = pmin(L, dl); }
            for (int d = 0; d < D; d++) Ld[(size_t)i * D + d] = (uchar)L[d];
            lastI = I;
        }
        lastI = img[(H - 1) * W + x];
        for (int s = 0; s < H; s++) {
            int y = H - 1 - s, i = y * W + x, I = img[i];
            if (s == 0) mp = pinit(L, C + (size_t)i * D, dl, de); else { pstep(L, C + (size_t)i * D, P1_, GPEN(i, i + W), mp, dl, de); mp = pmin(L, dl); }
            for (int d = 0; d < D; d++) Sv[(size_t)i * D + d] = (uchar)((L[d] + (int)Ld[(size_t)i * D + d] + 1) >> 1);
            lastI = I;
        }
    } else {
        int row = (g - W) * W, lastI = img[row];
        for (int x = 0; x < W; x++) {
            int i = row + x, I = img[i];
            if (x == 0) mp = pinit(L, C + (size_t)i * D, dl, de); else { pstep(L, C + (size_t)i * D, P1_, GPEN(i, i - 1), mp, dl, de); mp = pmin(L, dl); }
            for (int d = 0; d < D; d++) Lr[(size_t)i * D + d] = (uchar)L[d];
#if SGMF_ON
            { int b = BIG, bd = 0; for (int d = 0; d < dp; d++) if (L[d] < b) { b = L[d]; bd = d; } pp[i] = (uchar)bd; }
#endif
            lastI = I;
        }
    }
}

__kernel void sgmB_w(__global const uchar* C, __global const uchar* img, __global const uchar* Sv, __global const uchar* Lr,
                     __global float* disp, __global int* dright, __global uchar* sqb, int W, int H, int P1_, int P2_, int dl, __global const int* deffp,
                     __global const uchar* pp, __global const uchar* lut) {
    const int de = deffp[0];
    int row = get_global_id(0) * W, L[D], M[D], mp = 0, lastI = img[row + W - 1];
    for (int d = 0; d < D; d++) M[d] = BIG;
    for (int s = 0; s < W; s++) {
        int x = W - 1 - s, i = row + x, I = img[i];
        if (s == 0) mp = pinit(L, C + (size_t)i * D, dl, de); else { pstep(L, C + (size_t)i * D, P1_, GPEN(i, i + 1), mp, dl, de); mp = pmin(L, dl); }
        int S[D], kmin = BIG;
        for (int d = 0; d < D; d++) {
            size_t o = (size_t)i * D + d;
            S[d] = d < dl ? L[d] + 2 * (int)Sv[o] + (int)Lr[o] : BIG;
            int key = d < dl ? (S[d] << 8) | d : BIG;   /* beyond the disparity limit: never the minimum */
            kmin = min(kmin, key);
            M[d] = min(key, d < D - 1 ? M[d + 1] : BIG);
        }
        int dd = kmin & 255;
#if SGMF_ON
        { int p1 = pp[i]; if (lut[dd * 255 + clamp(p1 - dd, -127, 127) + 127]) dd = p1; }
#endif
        int e0 = 8 * ((dd - FR) >> 3);
        for (int k = 0; k < 24; k++) { int e = e0 + k; if (e >= 0 && e < D) sqb[(size_t)i * 24 + k] = convert_uchar_sat((S[e] + 2) >> 2); }
        disp[i] = (float)dd; dright[i] = M[0] & 255;
        lastI = I;
    }
}
#define WAVE_SGM 0
#endif
__kernel void wave_flag(__global int* out) { out[0] = WAVE_SGM; }


/* 3x3 binomial blur (noise robustness of the census comparisons). */
/* Phase 7 (p7b): separable binomial blur (BLR >= 2), exact integer: row pass into uint, column pass with the rounding */
__kernel void blur_h(__global const uchar* src, __global uint* tmp, int W, int H) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    int r = y * W, h = 0;
    for (int i = -BLR; i <= BLR; i++) h += BINW[i + BLR] * src[r + clamp(x + i, 0, W - 1)];
    tmp[r + x] = h;
}
__kernel void blur_v(__global const uint* tmp, __global uchar* dst, int W, int H) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    uint v = 0;   /* node: unsigned (255 x 4096^2 overflows int at BLR 6; as research track B) */
    for (int j = -BLR; j <= BLR; j++) v += (uint)BINW[j + BLR] * tmp[clamp(y + j, 0, H - 1) * W + x];
    dst[y * W + x] = (uchar)((v + (1 << (4 * BLR - 1))) >> (4 * BLR));
}
__kernel void blur3(__global const uchar* src, __global uchar* dst, int W, int H) {
    int x = get_global_id(0), y = get_global_id(1);
#if BLR >= 2   /* Phase 7 (p7b): (2 BLR + 1)^2 binomial (sigma sqrt(BLR / 2) full-res px) */
    if (x >= W || y >= H) return;
    uint v = 0;   /* node: unsigned (overflows int at BLR 6) */
    for (int j = -BLR; j <= BLR; j++) {
        int r = clamp(y + j, 0, H - 1) * W, h = 0;
        for (int i = -BLR; i <= BLR; i++) h += BINW[i + BLR] * src[r + clamp(x + i, 0, W - 1)];
        v += (uint)BINW[j + BLR] * (uint)h;
    }
    dst[y * W + x] = (uchar)((v + (1 << (4 * BLR - 1))) >> (4 * BLR));
#else
    int xm = max(x - 1, 0), xp = min(x + 1, W - 1), ym = max(y - 1, 0) * W, yp = min(y + 1, H - 1) * W, y0 = y * W;
    int v = src[ym + xm] + 2 * src[ym + x] + src[ym + xp] + 2 * (src[y0 + xm] + 2 * src[y0 + x] + src[y0 + xp])
          + src[yp + xm] + 2 * src[yp + x] + src[yp + xp];
    dst[y0 + x] = (uchar)((v + 8) >> 4);
#endif
}

)CLSRC";

const char* const kKernelPrefix_wi = R"CLSRC(
#ifdef cl_qcom_subgroup_shuffle
#pragma OPENCL EXTENSION cl_qcom_subgroup_shuffle : enable
#pragma OPENCL EXTENSION cl_qcom_reqd_sub_group_size : enable
#pragma OPENCL EXTENSION cl_khr_subgroups : enable
#define QSG_HALF __attribute__((qcom_reqd_sub_group_size("half")))   /* Phase S: half waves where faster (Adreno) */
#else
#define QSG_HALF
#endif
#define D %(D)d
#define CELL %(CELL)d   /* Phase 7 (p7b): grid cell = CELL x CELL full-res px; disparity unit = CELL full-res px */
#define CSH %(CSH)d    /* log2(CELL * CELL / 2): cost normalisation (sum of CELL^2 per-pixel census costs) */
#define QSH %(QSH)d    /* log2(4 CELL^2): coarse-level pixel = 2 CELL x 2 CELL full-res px */
#define OFFH (CELL / 2)
#define BLR %(BLR)d   /* Phase 7 (p7b): pre-census blur, 1 = 3x3 binomial, 2 = 5x5 binomial */
#define CRS %(CRS)d
__constant int BINW[] = {%(BINW)s};   /* binomial weights C(2 BLR, k) */   /* Phase 7 (p7b): census tap radius scale (full-res px per v4.7 tap unit) */   /* odd volume: half a grid step in full-res px */
#define QD (D / 2)
#define NT (D / 8)   /* = 16: the per-step reductions read one int16 from local memory */
#define INV %(INVALID)d
#define FR_FILL %(FR_FILL)d
#define FR_MARGIN %(FR_MARGIN)d
#define QMIN %(QMIN)d
#define CENSUS_DZ %(CENSUS_DZ)d
#define SYMM_SCALE %(SYMM_SCALE)d
#define BIG 0x3fffffff
#define SGMF_ON %(SGMF_ON)d
#define BT_PEN %(BT_PEN)d
#define OH_MIN %(OH_MIN)d
#define TG_MIN %(TG_MIN)d
#define TG_D %(TG_D)d
#define OUTER_HALF %(OUTER_HALF)d
#define ADAPT_K %(ADAPT_K)d
#define EDGE_HI %(EDGE_HI)ff
#define EDGE_LO %(EDGE_LO)ff
#define STD_HI %(STD_HI)ff
#define STD_LO %(STD_LO)ff
#define VS 4.0f   /* fixed-point scale of the aggregated volume (uchar: averages <= 62) */
#define CR_X 4
#define CR_Y 3
#define CX %(CX)d
#define CY %(CY)d
#define FR %(FR)d
#define RG %(RG)d   /* rows per work-group in dthf / dthb */
#define LR_TOL 0.75f
#define FILL_T 18.0f
#define SEED_T 7.0f
#define FILL_MIN 1e-2f
#define KEEP_DIS 32.0f
#define FILL_W 16.0f
#define DS %(DS)d    /* odd full-res disparity slices exist for half-res d < DS */
#define EDGE_DIS 4.0f
#define TEMP_K %(TEMP_K)ff
#define TEMP_T %(TEMP_T)ff
#define TEMP_TD (1.0f / 32.0f)   /* tolerance and penalty scaled by 1 + d / 32 (near objects move more px) */
#define TEMP_A %(TEMP_A)ff
#define TEMP_B %(TEMP_B)ff
#define TEMP_PEN %(TEMP_PEN)d   /* 1: disagreement lowers the confidence; 0: keeps the frame's own */
#define DSC(d) 1.0f   /* range-independent confidence (no disparity scaling) */
#define PLANE_LAM 1e-3f
#define RES_K 1.0f
#define EX_K 2.0f
#define SP_R 4
#define SP_SS 4.0f
#define SP_SR 10.0f
#define SP_LAM 0.1f
#define SP_GATE 0.5f
#define SP_QK 1.0f
#define CURV_K 30.0f
#define CURV_KF 10.0f
#define FINE_SGM_W 3
#define STD_DIS 2.4f
#define CURV_FLOOR 0.6f
#define UP_TOL 1.0f
__constant float A_LUT[256] = {%(ALUT)s};
__constant float F_LUT[256] = {%(FLUT)s};
__constant float Q_LUT[256] = {%(QLUT)s};


inline int hmin8(int8 v) { int4 a = min(v.lo, v.hi); int2 b = min(a.lo, a.hi); return min(b.x, b.y); }

inline int pen2(int P1_, int P2_, int I, int lastI) { return max(P1_ + 1, P2_ / (1 + (int)abs(I - lastI) / 8)); }

#define GPEN(a, b) pen2(P1_, P2_, I, lastI)


inline void band_put(__global uchar8* Vw, uchar8 u, int e0, int t) {
    int sl = t - (e0 >> 3);
    if (sl >= 0 && sl < 3) Vw[sl] = u;
}

#ifdef cl_qcom_subgroup_shuffle
#pragma OPENCL EXTENSION cl_qcom_subgroup_shuffle : enable
#pragma OPENCL EXTENSION cl_qcom_reqd_sub_group_size : enable
#pragma OPENCL EXTENSION cl_khr_subgroups : enable
/* Phase S: wave work-group size (128 = one full wave, 64 = a half wave); pixels per work-group */
#define WLS %(WLS)d
#define WSG %(WSG)s
#define PP8 (WLS / 8)
#define NL (NT <= 8 ? 8 : NT <= 16 ? 16 : 32)   /* lanes per pixel: NT rounded up to a power of two (node) */
#define LOK (NL == NT || sub < NT)   /* lane of a real disparity chunk (node: NT not a power of two) */
#define PP16 (WLS / NL)   /* pixels per work-group, NL lanes each */
#define WLSA8 %(WLSA8)d
#define WSGA8 %(WSGA8)s
#define PP8A (WLSA8 / 8)
#define SV8S %(SV8S)d   /* 8-lane Sv pixel stride: 16 (GPU-only, Lr in the upper half), NT (GPU+CPU: the CPU reads Sv) */
#define LD8(i) %(LD8)s   /* 8-lane Ld scratch: V's upper half when NT >= 16, else the Ld buffer */
#define SH_UP(v) qcom_sub_group_shuffle_up(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)
#define SH_DN(v) qcom_sub_group_shuffle_down(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)

#define SH_UPO(v, o) qcom_sub_group_shuffle_up(v, (uint)(o), CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)
#define SH_DNO(v, o) qcom_sub_group_shuffle_down(v, (uint)(o), CLK_SUB_GROUP_SHUFFLE_WIDTH_WAVE_SIZE_QCOM, BIG)
/* 16 lanes per pixel (sub = lane %% 16), 8 disparities per lane, 8 pixels per wave */
inline int8 wst8(int8 L, int8 c, int P1_, int p2, int mp, int sub) {
    int lft = SH_UP(L.s7), rgt = SH_DN(L.s0);
    if (sub == 0) lft = BIG;
    if (sub == NT - 1) rgt = BIG;
    int8 lm = (int8)(lft, L.s0, L.s1, L.s2, L.s3, L.s4, L.s5, L.s6);
    int8 lp = (int8)(L.s1, L.s2, L.s3, L.s4, L.s5, L.s6, L.s7, rgt);
    return c + min(min(L, min(lm, lp) + P1_), mp + p2) - mp;
}
/* min over the 16 lanes of a pixel (butterfly; partners never leave the group) */
inline int gmin16(int v, int sub) {
    /* min within each group of 8 lanes (rotations stay inside the group), then across the two halves */
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 4u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 2u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    { int u = SH_UPO(v, 8), d = SH_DNO(v, 8); v = min(v, (sub & 8) ? u : d); }
#if NL >= 32   /* Phase 7: D 256 -> 32 lanes per pixel */
    { int u = SH_UPO(v, 16), d = SH_DNO(v, 16); v = min(v, (sub & 16) ? u : d); }
#endif
    return v;
}


inline int8 wst8_8(int8 L, int8 c, int P1_, int p2, int mp, int sub) {
    int lft = SH_UP(L.s7), rgt = SH_DN(L.s0);
    if (sub == 0) lft = BIG;
    if (sub == 7) rgt = BIG;
    int8 lm = (int8)(lft, L.s0, L.s1, L.s2, L.s3, L.s4, L.s5, L.s6);
    int8 lp = (int8)(L.s1, L.s2, L.s3, L.s4, L.s5, L.s6, L.s7, rgt);
    return c + min(min(L, min(lm, lp) + P1_), mp + p2) - mp;
}

inline int gmin8(int v, int sub) {
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 4u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 2u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    v = min(v, qcom_sub_group_shuffle_rotate_down(v, 1u, CLK_SUB_GROUP_SHUFFLE_WIDTH_W8_QCOM, BIG));
    return v;
}

)CLSRC";

const char* const kKernelOwn_img = R"CLSRC(
/* Phase S: census reading the blurred image through the texture path (clamp-to-edge = the coordinate clamps) */
__constant sampler_t CSMP = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP_TO_EDGE | CLK_FILTER_NEAREST;

__kernel void census_i(__read_only image2d_t im, __global uint* out, __global uint* mout, int W, int H, int T) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    int Tm = T < -1 ? -2 - T : T;
    int c = (int)read_imageui(im, CSMP, (int2)(x, y)).x, q;
    uint bits = 0, m = 0, m2 = 0;   /* m2: mask at the looser threshold (TGATE) */
    int sg = 0, Tmo = OUTER_HALF ? Tm >> 1 : Tm;   /* inner taps across an intensity edge; outer-tap threshold */
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (1), y + CRS * (-1))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (2), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (2), y + CRS * (2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-2), y + CRS * (2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-2), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-2), y + CRS * (-2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (2), y + CRS * (-2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (3), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (3), y + CRS * (3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-3), y + CRS * (3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-3), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-3), y + CRS * (-3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (3), y + CRS * (-3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (4), y + CRS * (4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-4), y + CRS * (4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-4), y + CRS * (-4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (4), y + CRS * (-4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    if (OUTER_HALF && OH_MIN > 0 && popcount(m) < OH_MIN) Tmo = Tm;   /* textured (few valid inner bits): keep the outer threshold */
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (8), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (8))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-8), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-8))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (16), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (16), y + CRS * (16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-16), y + CRS * (16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-16), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-16), y + CRS * (-16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    if (TG_MIN > 0 && T < -1 && popcount(m >> 11) < TG_MIN) m = m2;   /* TGATE (right view): strict threshold only where enough inner bits stay valid */
    if (ADAPT_K > 0 && sg >= ADAPT_K) m &= ~0x7ffu;   /* texture-adaptive footprint: edge pixel -> outer taps (low 11 bits) off */
    if (T < -1) { out[2 * (y * W + x)] = bits; out[2 * (y * W + x) + 1] = m; return; }   /* T = -2 - t: (bits, mask) pairs */
    out[y * W + x] = bits;
    if (T >= 0) mout[y * W + x] = m;
}

__kernel void blur_vi(__global const uint* tmp, __write_only image2d_t di, int W, int H) {   /* Phase 7 (p7b): blur_v into an image */
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    uint v = 0;   /* node: unsigned (255 x 4096^2 overflows int at BLR 6; as research track B) */
    for (int j = -BLR; j <= BLR; j++) v += (uint)BINW[j + BLR] * tmp[clamp(y + j, 0, H - 1) * W + x];
    write_imageui(di, (int2)(x, y), (uint4)((uint)((v + (1 << (4 * BLR - 1))) >> (4 * BLR)), 0, 0, 0));
}

__kernel void blur3n(__read_only image2d_t si, __write_only image2d_t di, int W, int H) {
    /* blur3ii without the buffer copy: every consumer of the blurred images reads the image */
    int x = get_global_id(0), y = get_global_id(1);
#define S_(u, v) (int)read_imageui(si, CSMP, (int2)(x + (u), y + (v))).x
#if BLR >= 2   /* Phase 7 (p7b): binomial (2 BLR + 1)^2 */
    uint v = 0;   /* node: unsigned (overflows int at BLR 6) */
    for (int j = -BLR; j <= BLR; j++) {
        int h = 0;
        for (int i = -BLR; i <= BLR; i++) h += BINW[i + BLR] * S_(i, j);
        v += (uint)BINW[j + BLR] * (uint)h;
    }
    write_imageui(di, (int2)(x, y), (uint4)((uint)((v + (1 << (4 * BLR - 1))) >> (4 * BLR)), 0, 0, 0));
#else
    int v = S_(-1, -1) + 2 * S_(0, -1) + S_(1, -1) + 2 * (S_(-1, 0) + 2 * S_(0, 0) + S_(1, 0))
          + S_(-1, 1) + 2 * S_(0, 1) + S_(1, 1);
    write_imageui(di, (int2)(x, y), (uint4)((uint)((v + 8) >> 4), 0, 0, 0));
#endif
#undef S_
}

__kernel void downsample2i(__read_only image2d_t si, __global uchar* dst, int W, int H) {
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
#define S_(u, v) (int)read_imageui(si, CSMP, (int2)(CELL * x + (u), CELL * y + (v))).x
    int s = 0;
    for (int j = 0; j < CELL; j++) for (int u = 0; u < CELL; u++) s += S_(u, j);
    dst[y * W + x] = (uchar)((s + CELL * CELL / 2) >> (CSH + 1));
#undef S_
}

__kernel void q_prepi(__read_only image2d_t li, __read_only image2d_t ri, __global uchar* q, int oq, int QW, int QH) {
    q += oq;
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= QW || y >= QH) return;   /* Phase 7: rounded-up launch */
    int sl = 0, sr = 0;
    for (int j = 0; j < 2 * CELL; j++)
        for (int i = 0; i < 2 * CELL; i++) { int2 p = (int2)(2 * CELL * x + i, 2 * CELL * y + j); sl += read_imageui(li, CSMP, p).x; sr += read_imageui(ri, CSMP, p).x; }
    q[y * QW + x] = (uchar)((sl + (1 << (QSH - 1))) >> QSH);
    q[QW * QH + y * QW + x] = (uchar)((sr + (1 << (QSH - 1))) >> QSH);
}

__kernel void census_ip(__read_only image2d_t im, __global uint* out, __global uint* mout, int W, int H, int T) {
    /* census_i writing (bits, mask) pairs for both views (the left one too: cost4mp reads one uint2) */
    int x = get_global_id(0), y = get_global_id(1);
    if (x >= W || y >= H) return;
    int Tm = T < -1 ? -2 - T : T;
    int c = (int)read_imageui(im, CSMP, (int2)(x, y)).x, q;
    uint bits = 0, m = 0, m2 = 0;   /* m2: mask at the looser threshold (TGATE) */
    int sg = 0, Tmo = OUTER_HALF ? Tm >> 1 : Tm;   /* inner taps across an intensity edge; outer-tap threshold */
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (1), y + CRS * (-1))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (2), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (2), y + CRS * (2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-2), y + CRS * (2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-2), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-2), y + CRS * (-2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (2), y + CRS * (-2))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (3), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (3), y + CRS * (3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-3), y + CRS * (3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-3), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-3), y + CRS * (-3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (3), y + CRS * (-3))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (4), y + CRS * (4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-4), y + CRS * (4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-4), y + CRS * (-4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (4), y + CRS * (-4))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tm && abs(q - c) >= CENSUS_DZ); sg += abs(q - c) > Tm; m2 = (m2 << 1) | (abs(q - c) <= Tm + TG_D && abs(q - c) >= CENSUS_DZ);
    if (OUTER_HALF && OH_MIN > 0 && popcount(m) < OH_MIN) Tmo = Tm;   /* textured (few valid inner bits): keep the outer threshold */
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (8), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (8))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-8), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-8))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (16), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (16), y + CRS * (16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-16), y + CRS * (16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-16), y + CRS * (0))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (-16), y + CRS * (-16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    q = (int)read_imageui(im, CSMP, (int2)(x + CRS * (0), y + CRS * (-16))).x; bits = (bits << 1) | (q < c); m = (m << 1) | (abs(q - c) <= Tmo && abs(q - c) >= CENSUS_DZ); m2 = (m2 << 1) | (abs(q - c) <= Tmo + TG_D && abs(q - c) >= CENSUS_DZ);
    if (TG_MIN > 0 && T < -1 && popcount(m >> 11) < TG_MIN) m = m2;   /* TGATE (right view): strict threshold only where enough inner bits stay valid */
    if (ADAPT_K > 0 && sg >= ADAPT_K) m &= ~0x7ffu;   /* texture-adaptive footprint: edge pixel -> outer taps (low 11 bits) off */
    out[2 * (y * W + x)] = bits; out[2 * (y * W + x) + 1] = m; return;
    out[y * W + x] = bits;
    if (T >= 0) mout[y * W + x] = m;
}

#define NPX 4

__kernel QSG_HALF void cost4mpi(__global const uint2* clm, __read_only image2d_t cri,
                     __global uchar8* C, int W, int nc, int odd, __global const int* deffp, int cmp) {
    /* Phase S: cmp (GPU-only, Adreno): for D_eff <= 64 the even volume is stored compact, 8 chunks (64 B) per pixel
       (the 8-lane wave kernels read it with that stride) */
    int ncs = (cmp && deffp[0] <= 64) ? 8 : nc;
    int t = get_global_id(0), x = NPX * get_global_id(1), y = get_global_id(2);
    if (8 * t >= deffp[0]) {   /* FRANGE: beyond the frame's disparity range (odd chunks < DS / 8 <= D_eff always run) */
#if FR_FILL
        for (int p = 0; p < NPX; p++) C[((size_t)y * W + x + p) * nc + t] = (uchar8)255;   /* the wave SGM reads its lanes' chunks */
#endif
        return;
    }
    int W2 = CELL * W, d0 = t * 8;
    ushort a[NPX][8];
    #pragma unroll
    for (int p = 0; p < NPX; p++)
        #pragma unroll
        for (int k = 0; k < 8; k++) a[p][k] = 0;
    for (int j = 0; j < CELL; j++)
        for (int ii = 0; ii < CELL; ii++) {
            int X = CELL * x + ii, row = (CELL * y + j) * W2;
            uint l[NPX], m[NPX];
            ushort nl[NPX];
            #pragma unroll
            for (int p = 0; p < NPX; p++) { uint2 lm = clm[row + X + CELL * p]; l[p] = lm.x; m[p] = lm.y; nl[p] = (ushort)popcount(m[p]); }
            #pragma unroll
            for (int k = 1 - NPX; k < 8; k++) {
                int xr = X - CELL * (d0 + k) - OFFH * odd;
                uint2 rm = read_imageui(cri, CSMP, (int2)(xr, CELL * y + j)).xy;   /* clamp-to-edge = clamp(xr) */
                uint r = rm.x, mq = rm.y;
                bool ok = xr >= 0 && xr < W2;
                #pragma unroll
                for (int p = 0; p < NPX; p++) {
                    int kk = k + p;
                    if (kk >= 0 && kk < 8) {
                        uint mm = m[p] & mq;
                        /* bits dropped by the right mask count half a mismatch (doubled scale) */
                        uint tt = (l[p] ^ r) & mm, dd = m[p] & ~mq;   /* 2 pop(t) + pop(d) = pop(t) + pop(t | d), one 64-bit popcount */
                        a[p][kk] += ok ? (ushort)popcount(as_ulong((uint2)(tt, tt | dd))) : (ushort)(2 * INV);
                    }
                }
            }
        }
    #pragma unroll
    for (int p = 0; p < NPX; p++) {
        ushort8 v = (ushort8)(a[p][0], a[p][1], a[p][2], a[p][3], a[p][4], a[p][5], a[p][6], a[p][7]);
        C[((size_t)y * W + x + p) * ncs + t] = convert_uchar8_sat((v + (ushort8)(1 << (CSH - 1))) >> (ushort8)CSH);
    }
}

)CLSRC";

const char* const kKernelOwn_rf = R"CLSRC(
/* Phase S: rfcol_t with the transposed row-pass result read 16 rows at a time (aligned vload16: one memory
   instruction per 16 steps of a column stream); the same recursion and stores as rfcol_t */
__kernel void rfcol_tv(__global const float* T, __global float* X, __global const uchar* img, int W, int H, float k1, float k2, int ot) {
    T += ot;
    int x = get_global_id(0), c = get_global_id(1);
    if (x >= W) return;
    __global const float* Tc = T + (size_t)c * W * H + (size_t)x * H;
    __global float* Xc = X + (size_t)c * W * H;
    float J = 0.0f;
    int lastI = img[x];
    for (int y0 = 0; y0 < H; y0 += 16) {
        float16 t = vload16(0, Tc + y0);
        { int i = (y0 + 0) * W + x, I = img[i]; if (y0 + 0 > 0) { float a = F_LUT[abs(I - lastI)], v = t.s0; J = v + a * (J - v); } else J = t.s0; Xc[i] = J; lastI = I; }
        { int i = (y0 + 1) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s1; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 2) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s2; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 3) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s3; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 4) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s4; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 5) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s5; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 6) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s6; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 7) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s7; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 8) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s8; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 9) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.s9; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 10) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.sa; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 11) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.sb; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 12) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.sc; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 13) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.sd; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 14) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.se; J = v + a * (J - v); Xc[i] = J; lastI = I; }
        { int i = (y0 + 15) * W + x, I = img[i]; float a = F_LUT[abs(I - lastI)], v = t.sf; J = v + a * (J - v); Xc[i] = J; lastI = I; }
    }
    lastI = img[(H - 1) * W + x];
    for (int y = H - 2; y >= 0; y--) {
        int i = y * W + x, I = img[i];
        float a = F_LUT[abs(I - lastI)], v = Xc[i];
        J = v + a * (J - v); Xc[i] = J;
        lastI = I;
    }
}
)CLSRC";

const char* const kKernelOwn_wi = R"CLSRC(
#define CIMG(xx, yy) as_uchar8(read_imageui(Ci, CSMPN, (int2)((xx) * cs + sub, (yy))).xy)   /* compact C via the texture path */
__constant sampler_t CSMPN = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_NONE | CLK_FILTER_NEAREST;
__kernel void seed_plane_v(__global const float* disp, __global const float* conf, __global const uchar* img,
                         __global float* dout, __global float2* nd, __global float* q, int W, int H, __read_only image2d_t spi) {
    int x = get_global_id(0), y = get_global_id(1), s = y * W + x;
    float d = disp[s];
    dout[s] = d;
    if (conf[s] < FILL_T || d < 1.0f) return;
    float I = img[s];
    float m0 = 0, m1 = 0, m2 = 0, m3 = 0, m4 = 0, m5 = 0, b0 = 0, b1 = 0, b2 = 0;
    for (int v = -SP_R; v <= SP_R; v += 2) {
        int yy = clamp(y + v, 0, H - 1);
        for (int u = -SP_R; u <= SP_R; u += 2) {
            int q = yy * W + clamp(x + u, 0, W - 1);
            float2 pq = read_imagef(spi, CSMPN, (int2)(clamp(x + u, 0, W - 1), yy)).xy;   /* (disp, guide) of a seed (conf >= FILL_T, d >= 1: halfconf), x = -1 otherwise */
            float dq = pq.x;
            if (dq < 0.0f) continue;
            float w = native_exp(-(float)(u * u + v * v) * (0.5f / (SP_SS * SP_SS)) - fabs(pq.y - I) * (1.0f / SP_SR));
            float fu = u, fv = v;
            m0 += w; m1 += w * fu; m2 += w * fv; m3 += w * fu * fu; m4 += w * fu * fv; m5 += w * fv * fv;
            b0 += w * dq; b1 += w * dq * fu; b2 += w * dq * fv;
        }
    }
    float iw = 1.0f / m0, mx = m1 * iw, my = m2 * iw, d0 = b0 * iw;
    float sxx = m3 * iw - mx * mx + SP_LAM, sxy = m4 * iw - mx * my, syy = m5 * iw - my * my + SP_LAM;
    float sxd = b1 * iw - mx * d0, syd = b2 * iw - my * d0, det = sxx * syy - sxy * sxy;
    float d1 = d0;
    if (det > 1e-9f) d1 = d0 - (syy * sxd - sxy * syd) / det * mx - (sxx * syd - sxy * sxd) / det * my;
    q[s] /= 1.0f + SP_QK * fabs(d1 - d);   /* misfit to the local plane: less precise */
    if (fabs(d1 - d) < SP_GATE) { dout[s] = d1; if (nd[s].y > 0.0f) nd[s] = (float2)(d1 * nd[s].y, nd[s].y); }
}
#define CIMG16(xx, yy) as_uchar8(read_imageui(Ci, CSMPN, (int2)((xx) * NT + sub, (yy))).xy)
__kernel __attribute__((reqd_work_group_size(WLS, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSG)))
void sgmA_wi(__read_only image2d_t Ci, __global const uchar* img, __global uchar8* Ld, __global uchar8* Sv, __global uchar8* Lr,
            int W, int H, int P1_, int P2_, __global uchar8* V, float k1, float k2, int fuse, __global const int* deffp, __global uchar* pp, int svs) {
    /* Phase S: Sv pixel stride svs (uchar8 units): 16 = plain (the CPU reads it), 32 = Sv and Lr interleaved per pixel */
    const int nd = deffp[0] >> 3;   /* chunks beyond the frame range read as cost 255 (no fill in cost4m) */
    if (nd <= 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int g = get_group_id(0), l = get_local_id(0), p = l / NL, sub = l %% NL;
    int8 L = 0;
    int mp = 0;
    float8 J = 0.0f;   /* fused vertical DT of the even volume (fuse = 1), exactly as vbody / dtv_even */
    if (g < W / PP16) {
        int x = g * PP16 + p, lastI = img[x];
        for (int y = 0; y < H; y++) {
            int i = y * W + x, I = img[i];
            uchar8 cu = (sub < nd ? CIMG16(x, y) : (uchar8)255);
            int8 c = convert_int8(cu >> (uchar)1);
            if (fuse) {
                float8 cf = convert_float8(cu) * (VS / 2);
                J = y == 0 ? cf : cf + A_LUT[abs(I - lastI)] * (J - cf);
                if (LOK) V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = y == 0 ? c : wst8(L, c, P1_, GPEN(i, i - W), mp, sub);
            mp = gmin16(hmin8(L), sub);
            if (LOK) Ld[(size_t)i * NT + sub] = convert_uchar8(L);
            lastI = I;
        }
        lastI = img[(H - 1) * W + x];
        for (int s = 0; s < H; s++) {
            int y = H - 1 - s, i = y * W + x, I = img[i];
            int8 c = convert_int8((sub < nd ? CIMG16(x, y) : (uchar8)255) >> (uchar)1);
            if (fuse) {
                float8 v = LOK ? convert_float8(V[(size_t)i * NT + sub]) : (float8)0.0f;
                J = s == 0 ? v : v + A_LUT[abs(I - lastI)] * (J - v);
                if (LOK) V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = s == 0 ? c : wst8(L, c, P1_, GPEN(i, i + W), mp, sub);
            mp = gmin16(hmin8(L), sub);
            if (LOK) Sv[(size_t)i * svs + sub] = convert_uchar8((L + convert_int8(Ld[(size_t)i * NT + sub]) + 1) >> 1);
            lastI = I;
        }
    } else {
        int row = ((g - W / PP16) * PP16 + p) * W, lastI = img[row];
        for (int x = 0; x < W; x++) {
            int i = row + x, I = img[i];
            int8 c = convert_int8((sub < nd ? CIMG16(x, row / W) : (uchar8)255) >> (uchar)1);
            L = x == 0 ? c : wst8(L, c, P1_, GPEN(i, i - 1), mp, sub);
            mp = gmin16(hmin8(L), sub);
            if (LOK) Sv[(size_t)i * svs + NT + sub] = convert_uchar8(L);   /* Lr after the pixel's Sv (svs 32) */
#if SGMF_ON   /* SGM-Forest (item 7): P1 = winner of the forward horizontal path (first minimum, lanes inside D_eff) */
            { int pk = gmin16(sub < nd ? hmin8((L << 8) | ((int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub)) : BIG, sub) & 255; if (sub == 0) pp[i] = (uchar)pk; }
#endif
            lastI = I;
        }
    }
}

/* sqw: S / 4 band as a 24-byte chunk window per pixel (chunks (d - FR) >> 3 .. + 2, see band_put) */
__kernel __attribute__((reqd_work_group_size(WLS, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSG)))
void sgmB_wi(__read_only image2d_t Ci, __global const uchar* img, __global const uchar8* Sv, __global const uchar8* Lr,
            __global float* disp, __global int* dright, __global uchar8* sqw, int W, int H, int P1_, int P2_, __global const int* deffp,
            __global const uchar* pp, __global const uchar* lut, int svs) {
    const int nd = deffp[0] >> 3;
    if (nd <= 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int l = get_local_id(0), p = l / NL, sub = l %% NL, row = (get_group_id(0) * PP16 + p) * W;
    int8 L = 0, M = BIG, dv = (int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub;
    int mp = 0, lastI = img[row + W - 1];
#if SGMF_ON
    int p1n = pp[row + W - 1];   /* P1 of the next pixel (prefetched one step ahead) */
#endif
    for (int s = 0; s < W; s++) {
        int x = W - 1 - s, i = row + x, I = img[i];
        size_t o = (size_t)i * NT + sub;
#if SGMF_ON
        int p1 = p1n; if (x > 0) p1n = pp[i - 1];
#endif
        int8 c = convert_int8((sub < nd ? CIMG16(x, row / W) : (uchar8)255) >> (uchar)1);
        L = s == 0 ? c : wst8(L, c, P1_, GPEN(i, i + 1), mp, sub);
        mp = gmin16(hmin8(L), sub);
        size_t os = (size_t)i * svs + (LOK ? sub : 0);
        int8 S = L + 2 * convert_int8(Sv[os]) + convert_int8(Sv[os + NT]);   /* Lr interleaved after Sv (sgmA_w) */
        int8 key = LOK ? (S << 8) | dv : (int8)BIG;
        int d = gmin16(hmin8(key), sub) & 255;
        int nxt = SH_DN(M.s0);
        if (sub == NT - 1) nxt = BIG;
        M = min(key, (int8)(M.s1, M.s2, M.s3, M.s4, M.s5, M.s6, M.s7, nxt));
#if SGMF_ON   /* SGM-Forest selector (P0 vs P1, tabulated forest): the chosen disparity and its band window */
        if (lut[d * 255 + clamp(p1 - d, -127, 127) + 127]) d = p1;
#endif
        int sl = sub - ((d - FR) >> 3);
        if (LOK && sl >= 0 && sl < 3) sqw[(size_t)i * 3 + sl] = convert_uchar8_sat((S + 2) >> 2);
        if (sub == 0) { disp[i] = (float)d; dright[i] = M.s0 & 255; }
        lastI = I;
    }
}

/* dthb reading V / Vo through image views (texel = one 8-byte chunk; x * nc + t, y) */
inline void dthbi_body(__read_only image2d_t Vi, __global const uchar* img, int W, float k1, float k2, int nc, int t, int y,
                       __global const float8* Je, __global const float* disp, __global uchar8* Vb) {
    int row = y * W, lastI = img[row + W - 1];
    float8 J = Je[y * nc + t];
    band_put(Vb + (size_t)(row + W - 1) * 3, as_uchar8(read_imageui(Vi, CSMPN, (int2)((W - 1) * nc + t, y)).xy), (int)disp[row + W - 1] - FR, t);
    for (int x = W - 2; x >= 0; x--) {
        int I = img[row + x];
        float8 c = convert_float8(as_uchar8(read_imageui(Vi, CSMPN, (int2)(x * nc + t, y)).xy));
        J = c + A_LUT[abs(I - lastI)] * (J - c);
        band_put(Vb + (size_t)(row + x) * 3, convert_uchar8_sat_rte(J), (int)disp[row + x] - FR, t);
        lastI = I;
    }
}
__kernel QSG_HALF void dthb_i(__read_only image2d_t Vi, __read_only image2d_t Voi, __global const uchar* img, int W, int H, float k1, float k2,
                     __global const float8* Je, __global const float8* Jo, __global const float* disp,
                     __global uchar8* Vb, __global uchar8* Vob, int ovb, int ovob, __global const int* deffp) {
    Vb += ovb; Vob += ovob;
    int g = get_group_id(1), ne = H / RG;
    if (g < ne) { if (8 * (int)get_local_id(0) >= deffp[0]) return; dthbi_body(Vi, img, W, k1, k2, NT, get_local_id(0), get_global_id(1), Je, disp, Vb); return; }
    int lin = get_local_id(1) * NT + get_local_id(0), y = (g - ne) * (RG * NT / (DS / 8)) + lin / (DS / 8);
    if (y < H) dthbi_body(Voi, img, W, k1, k2, DS / 8, lin %% (DS / 8), y, Jo, disp, Vob);
}
/* Phase S (SPLIT_POST): dthb_i on rows [y0, y0 + hh) only (hh a multiple of RG): the same per-row work */
__kernel void dthb_ir(__read_only image2d_t Vi, __read_only image2d_t Voi, __global const uchar* img, int W, int hh, float k1, float k2,
                     __global const float8* Je, __global const float8* Jo, __global const float* disp,
                     __global uchar8* Vb, __global uchar8* Vob, int ovb, int ovob, __global const int* deffp, int y0) {
    Vb += ovb; Vob += ovob;
    int g = get_group_id(1), ne = hh / RG;
    if (g < ne) { if (8 * (int)get_local_id(0) >= deffp[0]) return; dthbi_body(Vi, img, W, k1, k2, NT, get_local_id(0), y0 + get_global_id(1), Je, disp, Vb); return; }
    int lin = get_local_id(1) * NT + get_local_id(0), y = (g - ne) * (RG * NT / (DS / 8)) + lin / (DS / 8);
    if (y < hh) dthbi_body(Voi, img, W, k1, k2, DS / 8, lin %% (DS / 8), y0 + y, Jo, disp, Vob);
}
__kernel __attribute__((reqd_work_group_size(WLSA8, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSGA8)))
void sgmA_w8i(__read_only image2d_t Ci, __global const uchar* img, __global uchar8* Ld, __global uchar8* Sv, __global uchar8* Lr,
            int W, int H, int P1_, int P2_, __global uchar8* V, float k1, float k2, int fuse, __global const int* deffp, __global uchar* pp, int cs) {
    /* cs: C pixel stride (uchar8 units): 16, or 8 when cost4m stored the volume compact (GPU-only) */
    const int nd = deffp[0] >> 3;   /* chunks beyond the frame range read as cost 255 (no fill in cost4m) */
    if (nd > 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int g = get_group_id(0), l = get_local_id(0), p = l / 8, sub = l %% 8;
    int8 L = 0;
    int mp = 0;
    float8 J = 0.0f;   /* fused vertical DT of the even volume (fuse = 1), exactly as vbody / dtv_even */
    if (g < W / PP8A) {
        int x = g * PP8A + p, lastI = img[x];
        for (int y = 0; y < H; y++) {
            int i = y * W + x, I = img[i];
            uchar8 cu = (sub < nd ? CIMG(x, y) : (uchar8)255);
            int8 c = convert_int8(cu >> (uchar)1);
            if (fuse) {
                float8 cf = convert_float8(cu) * (VS / 2);
                J = y == 0 ? cf : cf + A_LUT[abs(I - lastI)] * (J - cf);
                V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = y == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i - W), mp, sub);
            mp = gmin8(hmin8(L), sub);
            LD8(i) = convert_uchar8(L);   /* Phase S: Ld in V's unused upper half (8 lanes: chunks >= 8 unused) */
            lastI = I;
        }
        lastI = img[(H - 1) * W + x];
        for (int s = 0; s < H; s++) {
            int y = H - 1 - s, i = y * W + x, I = img[i];
            int8 c = convert_int8((sub < nd ? CIMG(x, y) : (uchar8)255) >> (uchar)1);
            if (fuse) {
                float8 v = convert_float8(V[(size_t)i * NT + sub]);
                J = s == 0 ? v : v + A_LUT[abs(I - lastI)] * (J - v);
                V[(size_t)i * NT + sub] = convert_uchar8_sat_rte(J);
            }
            L = s == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i + W), mp, sub);
            mp = gmin8(hmin8(L), sub);
            Sv[(size_t)i * SV8S + sub] = convert_uchar8((L + convert_int8(LD8(i)) + 1) >> 1);
            lastI = I;
        }
    } else {
        int ry = (g - W / PP8A) * PP8A + p, rok = ry < H;   /* row guard (H %% PP8A != 0) */
        int row = min(ry, H - 1) * W, lastI = img[row];
        for (int x = 0; x < W; x++) {
            int i = row + x, I = img[i];
            int8 c = convert_int8((sub < nd ? CIMG(x, row / W) : (uchar8)255) >> (uchar)1);
            L = x == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i - 1), mp, sub);
            mp = gmin8(hmin8(L), sub);
            if (rok) Sv[(size_t)i * SV8S + 8 + sub] = convert_uchar8(L);   /* Phase S: Lr in the unused upper half of Sv (8 lanes) */
#if SGMF_ON   /* SGM-Forest (item 7): P1 = winner of the forward horizontal path (first minimum, lanes inside D_eff) */
            { int pk = gmin8(sub < nd ? hmin8((L << 8) | ((int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub)) : BIG, sub) & 255; if (sub == 0) pp[i] = (uchar)pk; }
#endif
            lastI = I;
        }
    }
}

/* sqw: S / 4 band as a 24-byte chunk window per pixel (chunks (d - FR) >> 3 .. + 2, see band_put) */
__kernel __attribute__((reqd_work_group_size(WLS, 1, 1))) __attribute__((qcom_reqd_sub_group_size(WSG)))
void sgmB_w8i(__read_only image2d_t Ci, __global const uchar* img, __read_only image2d_t Svi, __global const uchar8* Lr,
            __global float* disp, __global int* dright, __global uchar8* sqw, int W, int H, int P1_, int P2_, __global const int* deffp,
            __global const uchar* pp, __global const uchar* lut, int cs) {
    const int nd = deffp[0] >> 3;
    if (nd > 8) return;   /* lane class chosen on the device (no host sync): the other variant runs */
    int l = get_local_id(0), p = l / 8, sub = l %% 8, row = (get_group_id(0) * PP8 + p) * W;
    int8 L = 0, M = BIG, dv = (int8)(0, 1, 2, 3, 4, 5, 6, 7) + 8 * sub;
    int mp = 0, lastI = img[row + W - 1];
#if SGMF_ON
    int p1n = pp[row + W - 1];   /* P1 of the next pixel (prefetched one step ahead) */
#endif
    for (int s = 0; s < W; s++) {
        int x = W - 1 - s, i = row + x, I = img[i];
        size_t o = (size_t)i * NT + sub;
#if SGMF_ON
        int p1 = p1n; if (x > 0) p1n = pp[i - 1];
#endif
        int8 c = convert_int8((sub < nd ? CIMG(x, row / W) : (uchar8)255) >> (uchar)1);
        L = s == 0 ? c : wst8_8(L, c, P1_, GPEN(i, i + 1), mp, sub);
        mp = gmin8(hmin8(L), sub);
        int ys_ = row / W;   /* Sv + Lr block through an image view (texel x 16 + sub, + 8) */
        int8 S = L + 2 * convert_int8(as_uchar8(read_imageui(Svi, CSMPN, (int2)(x * SV8S + sub, ys_)).xy)) + convert_int8(as_uchar8(read_imageui(Svi, CSMPN, (int2)(x * SV8S + 8 + sub, ys_)).xy));
        int8 key = (S << 8) | dv;
        int d = gmin8(hmin8(key), sub) & 255;
        int nxt = SH_DN(M.s0);
        if (sub == 7) nxt = BIG;
        M = min(key, (int8)(M.s1, M.s2, M.s3, M.s4, M.s5, M.s6, M.s7, nxt));
#if SGMF_ON   /* SGM-Forest selector (P0 vs P1, tabulated forest): the chosen disparity and its band window */
        if (lut[d * 255 + clamp(p1 - d, -127, 127) + 127]) d = p1;
#endif
        int sl = sub - ((d - FR) >> 3);
        if (sl >= 0 && sl < 3) sqw[(size_t)i * 3 + sl] = convert_uchar8_sat((S + 2) >> 2);
        if (sub == 0) { disp[i] = (float)d; dright[i] = M.s0 & 255; }
        lastI = I;
    }
}
#endif
)CLSRC";

const char* const kKernelOwn_q = R"CLSRC(#define QTY %(QTY)d
#define QS %(QS)d
#define QER (5 * QTY + 8)
#define QNP ((QER * 40 + 32 * QTY - 1) / (32 * QTY))
__kernel __attribute__((reqd_work_group_size(32, QTY, 1))) void q_fused2(__global const uint* cen, int oc, __global int4* part, int opart, int QW, int QH) {
    /* q_fused for one half of the disparities (group z): the WTA state (b0, b1, bd) of each half into part; q_merge merges */
    /* tile 32 x 5 QTY (QTY thread rows x 5 pixel rows), chunks of 2 disparities, sliding 9-sums */
    cen += oc; part += opart;
    const int dh = get_group_id(2);
    __local uchar e[2 * QER * 40];
    __local ushort hl[2 * QER * 32];
    int tx = get_local_id(0), ty = get_local_id(1), tid = ty * 32 + tx, nth = 32 * QTY;
    int x0 = get_group_id(0) * 32, y0 = get_group_id(1) * 5 * QTY, x = x0 + tx;
    int b0[5], b1[5], bd[5];
    #pragma unroll
    for (int r = 0; r < 5; r++) { b0[r] = 1 << 30; b1[r] = 1 << 30; bd[r] = 0; }
    /* this thread's tile positions (fixed across the chunks): left census word, clamped x, right row offset */
    __global const uint* crb = cen + QW * QH;
    uint lw[QNP];
    int px[QNP], pv[QNP], pe[QNP];
    #pragma unroll
    for (int k = 0; k < QNP; k++) {
        int p = tid + k * nth, ey = p / 40, ex = p - 40 * ey;
        int xx = clamp(x0 - 4 + ex, 0, QW - 1), yy = clamp(y0 - 4 + ey, 0, QH - 1);
        bool ok = p < QER * 40;
        lw[k] = ok ? cen[yy * QW + xx] : 0u; px[k] = xx; pv[k] = ok ? yy * QW + xx : -1; pe[k] = p;
    }
    for (int d0 = dh * (QD / QS); d0 < (dh + 1) * (QD / QS); d0 += 2) {
        #pragma unroll
        for (int k = 0; k < QNP; k++) {
            if (k < QNP - 1 || pv[k] >= 0) {
                __global const uint* cr = crb + pv[k];
                int xx = px[k], eo = pe[k];
                #pragma unroll
                for (int dd = 0; dd < 2; dd++) {
                    int d = d0 + dd;
                    e[dd * QER * 40 + eo] = (uchar)(xx < d ? 24 : popcount(lw[k] ^ cr[-d]));
                }
            }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        for (int p = tid; p < 2 * QER * 4; p += nth) {   /* (dd, row, run of 8 columns) */
            int run = p & 3, r = p >> 2;   /* r = dd * QER + ey */
            __local const uchar* q = e + r * 40 + 8 * run;
            __local ushort* o = hl + r * 32 + 8 * run;
            int acc = 0;
            #pragma unroll
            for (int j = 0; j < 9; j++) acc += q[j];
            o[0] = (ushort)acc;
            #pragma unroll
            for (int c = 1; c < 8; c++) { acc += q[c + 8] - q[c - 1]; o[c] = (ushort)acc; }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        #pragma unroll
        for (int dd = 0; dd < 2; dd++) {
            __local const ushort* q = hl + (dd * QER + 5 * ty) * 32 + tx;
            int s = 0;
            #pragma unroll
            for (int k = 0; k < 9; k++) s += q[k * 32];
            #pragma unroll
            for (int r = 0; r < 5; r++) {
                if (r) s += q[(r + 8) * 32] - q[(r - 1) * 32];
                if (s < b0[r]) { b1[r] = b0[r]; b0[r] = s; bd[r] = d0 + dd; } else if (s < b1[r]) b1[r] = s;
            }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    #pragma unroll
    for (int r = 0; r < 5; r++) {
        int y = y0 + 5 * ty + r;
        if (x < QW && y < QH) part[dh * QW * QH + y * QW + x] = (int4)(b0[r], b1[r], bd[r], 0);   /* Phase 7: tiles past the grid */
    }
}


__constant sampler_t QSMP = CLK_NORMALIZED_COORDS_FALSE | CLK_ADDRESS_CLAMP_TO_EDGE | CLK_FILTER_NEAREST;
__kernel __attribute__((reqd_work_group_size(32, QTY, 1))) void q_fused2i(__read_only image2d_t ci, __global int4* part, int opart, int QW, int QH) {
    /* q_fused2 with the quarter census words through an image (rows 0..QH-1 left, QH..2QH-1 right) */
    /* q_fused for one half of the disparities (group z): the WTA state (b0, b1, bd) of each half into part; q_merge merges */
    /* tile 32 x 5 QTY (QTY thread rows x 5 pixel rows), chunks of 2 disparities, sliding 9-sums */
    part += opart;
    const int dh = get_group_id(2);
    __local uchar e[2 * QER * 40];
    __local ushort hl[2 * QER * 32];
    int tx = get_local_id(0), ty = get_local_id(1), tid = ty * 32 + tx, nth = 32 * QTY;
    int x0 = get_group_id(0) * 32, y0 = get_group_id(1) * 5 * QTY, x = x0 + tx;
    int b0[5], b1[5], bd[5];
    #pragma unroll
    for (int r = 0; r < 5; r++) { b0[r] = 1 << 30; b1[r] = 1 << 30; bd[r] = 0; }
    /* this thread's tile positions (fixed across the chunks): left census word, clamped x, right row offset */
    uint lw[QNP];
    int px[QNP], pv[QNP], pe[QNP];
    #pragma unroll
    for (int k = 0; k < QNP; k++) {
        int p = tid + k * nth, ey = p / 40, ex = p - 40 * ey;
        int xx = clamp(x0 - 4 + ex, 0, QW - 1), yy = clamp(y0 - 4 + ey, 0, QH - 1);
        bool ok = p < QER * 40;
        lw[k] = ok ? read_imageui(ci, QSMP, (int2)(xx, yy)).x : 0u; px[k] = xx; pv[k] = ok ? yy + QH : -1; pe[k] = p;
    }
    for (int d0 = dh * (QD / QS); d0 < (dh + 1) * (QD / QS); d0 += 2) {
        #pragma unroll
        for (int k = 0; k < QNP; k++) {
            if (k < QNP - 1 || pv[k] >= 0) {
                int xx = px[k], eo = pe[k];
                #pragma unroll
                for (int dd = 0; dd < 2; dd++) {
                    int d = d0 + dd;
                    e[dd * QER * 40 + eo] = (uchar)(xx < d ? 24 : popcount(lw[k] ^ read_imageui(ci, QSMP, (int2)(xx - d, pv[k])).x));
                }
            }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        for (int p = tid; p < 2 * QER * 4; p += nth) {   /* (dd, row, run of 8 columns) */
            int run = p & 3, r = p >> 2;   /* r = dd * QER + ey */
            __local const uchar* q = e + r * 40 + 8 * run;
            __local ushort* o = hl + r * 32 + 8 * run;
            int acc = 0;
            #pragma unroll
            for (int j = 0; j < 9; j++) acc += q[j];
            o[0] = (ushort)acc;
            #pragma unroll
            for (int c = 1; c < 8; c++) { acc += q[c + 8] - q[c - 1]; o[c] = (ushort)acc; }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        #pragma unroll
        for (int dd = 0; dd < 2; dd++) {
            __local const ushort* q = hl + (dd * QER + 5 * ty) * 32 + tx;
            int s = 0;
            #pragma unroll
            for (int k = 0; k < 9; k++) s += q[k * 32];
            #pragma unroll
            for (int r = 0; r < 5; r++) {
                if (r) s += q[(r + 8) * 32] - q[(r - 1) * 32];
                if (s < b0[r]) { b1[r] = b0[r]; b0[r] = s; bd[r] = d0 + dd; } else if (s < b1[r]) b1[r] = s;
            }
        }
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    #pragma unroll
    for (int r = 0; r < 5; r++) {
        int y = y0 + 5 * ty + r;
        if (x < QW && y < QH) part[dh * QW * QH + y * QW + x] = (int4)(b0[r], b1[r], bd[r], 0);   /* Phase 7: tiles past the grid */
    }
}

/* merge of the two halves' sequential WTA states (ascending d: the lower half first): b0 / bd = the smaller
   minimum (the lower half's on ties), b1 = the second smallest of the four values (duplicates count) */
__kernel void q_merge(__global const int4* part, int opart, __global int* hist, __global uchar* wq, int owq, int QW, int QH) {
    part += opart; wq += owq;
    int x = get_global_id(0), y = get_global_id(1), i = y * QW + x;
    if (x >= QW || y >= QH) return;   /* Phase 7: rounded-up launch */
    int4 a = part[i];
    int b0 = a.x, b1 = a.y, bd = a.z;
    #pragma unroll
    for (int k = 1; k < QS; k++) {   /* fold the slices in ascending d */
        int4 b = part[k * QW * QH + i];
        if (b.x < b0) { b1 = min(b0, b.y); b0 = b.x; bd = b.z; } else b1 = min(b1, b.x);
    }
    if (bd > 0 && x >= bd && 10 * b0 < 8 * b1) atomic_inc(hist + bd);
    wq[i] = (uchar)bd;
}
)CLSRC";

const char* const kKernelOwn_bw = R"CLSRC(#define NB (2 * FR + 1)
inline void bandwta_body(__global const uchar* Vp, __global const uchar* Sb, int e0, int i, int deff,
                         __global float* dout, __global float* conf, __global float* q) {
    /* band cost = 4 V + S / 4 (aggregated census cost + SGM path cost) at d = e0 + k */
    int c[NB];
    if (e0 >= 0 && e0 <= D - 16 && e0 + NB <= deff) {
        int16 g = 4 * convert_int16(vload16(0, Vp)) + convert_int16(vload16(0, Sb));
        c[0] = g.s0; c[1] = g.s1; c[2] = g.s2; c[3] = g.s3; c[4] = g.s4; c[5] = g.s5;
        c[6] = g.s6; c[7] = g.s7; c[8] = g.s8; c[9] = g.s9; c[10] = g.sa;
    } else {
        #pragma unroll
        for (int k = 0; k < NB; k++)
            c[k] = e0 + k >= 0 && e0 + k < deff ? 4 * Vp[k] + Sb[k] : BIG;
    }
    int b = c[0], bk = 0, cm = 0, cp = 0, sec = BIG;
    #pragma unroll
    for (int k = 1; k < NB; k++) if (c[k] < b) { b = c[k]; bk = k; }
    #pragma unroll
    for (int k = 0; k < NB; k++) {
        if (k == bk - 1) cm = c[k];
        if (k == bk + 1) cp = c[k];
        if (abs(k - bk) > 1) sec = min(sec, c[k]);
    }
    float sub = 0.0f;
    if (bk > 0 && bk < NB - 1 && cm < BIG && cp < BIG) {
        int m = max(cm, cp) - b;   /* exact integer fixed point (1/64): identical on every device */
        if (m > 0) sub = (float)((32 * (cm - cp)) / m) * (1.0f / 64.0f);
    }
    dout[i] = clamp(e0 + bk + sub, 0.0f, D - 1.0f);
    conf[i] = sec >= BIG ? 0.0f : (float)((4080 * (sec - b)) / (sec + 1)) * (1.0f / 16.0f);   /* 255 (sec - b) / (sec + 1), exact 1/16 */
    { float cv = max(cm + cp - 2 * b, 0); q[i] = (cv + CURV_FLOOR * CURV_K) / (cv + CURV_K); }  /* sharper minimum = more precise */
}
inline void bandwta_fine_body(__global const uchar* Ve, __global const uchar* Vop, __global const uchar* Sb, int dc, int i, int deff,
                              __global float* dout, __global float* conf, __global float* q) {
    int e0 = 2 * (dc - FR);
    ushort v[2 * NB], c[2 * NB];
    ushort ws = (ushort)FINE_SGM_W;
    if (dc - FR >= 0 && dc - FR <= DS - 16 && dc - FR + NB < deff) {
        ushort16 ev = convert_ushort16(vload16(0, Ve)), od = convert_ushort16(vload16(0, Vop)), sb = convert_ushort16(vload16(0, Sb));
        v[0]  = ev.s0; v[1]  = od.s0; v[2]  = ev.s1; v[3]  = od.s1; v[4]  = ev.s2; v[5]  = od.s2;
        v[6]  = ev.s3; v[7]  = od.s3; v[8]  = ev.s4; v[9]  = od.s4; v[10] = ev.s5; v[11] = od.s5;
        v[12] = ev.s6; v[13] = od.s6; v[14] = ev.s7; v[15] = od.s7; v[16] = ev.s8; v[17] = od.s8;
        v[18] = ev.s9; v[19] = od.s9; v[20] = ev.sa; v[21] = od.sa;
        c[0]  = (ushort)(4 * ev.s0 + ws * sb.s0); c[1]  = (ushort)(4 * od.s0 + ((ws * (sb.s0 + sb.s1)) >> 1));
        c[2]  = (ushort)(4 * ev.s1 + ws * sb.s1); c[3]  = (ushort)(4 * od.s1 + ((ws * (sb.s1 + sb.s2)) >> 1));
        c[4]  = (ushort)(4 * ev.s2 + ws * sb.s2); c[5]  = (ushort)(4 * od.s2 + ((ws * (sb.s2 + sb.s3)) >> 1));
        c[6]  = (ushort)(4 * ev.s3 + ws * sb.s3); c[7]  = (ushort)(4 * od.s3 + ((ws * (sb.s3 + sb.s4)) >> 1));
        c[8]  = (ushort)(4 * ev.s4 + ws * sb.s4); c[9]  = (ushort)(4 * od.s4 + ((ws * (sb.s4 + sb.s5)) >> 1));
        c[10] = (ushort)(4 * ev.s5 + ws * sb.s5); c[11] = (ushort)(4 * od.s5 + ((ws * (sb.s5 + sb.s6)) >> 1));
        c[12] = (ushort)(4 * ev.s6 + ws * sb.s6); c[13] = (ushort)(4 * od.s6 + ((ws * (sb.s6 + sb.s7)) >> 1));
        c[14] = (ushort)(4 * ev.s7 + ws * sb.s7); c[15] = (ushort)(4 * od.s7 + ((ws * (sb.s7 + sb.s8)) >> 1));
        c[16] = (ushort)(4 * ev.s8 + ws * sb.s8); c[17] = (ushort)(4 * od.s8 + ((ws * (sb.s8 + sb.s9)) >> 1));
        c[18] = (ushort)(4 * ev.s9 + ws * sb.s9); c[19] = (ushort)(4 * od.s9 + ((ws * (sb.s9 + sb.sa)) >> 1));
        c[20] = (ushort)(4 * ev.sa + ws * sb.sa); c[21] = (ushort)(4 * od.sa + ((ws * (sb.sa + sb.sb)) >> 1));
    } else {
        #pragma unroll
        for (int k = 0; k < 2 * NB; k++) {
            int e = e0 + k, d = e >> 1;
            if (e < 0 || d >= deff) { v[k] = 65535; c[k] = 65535; continue; }
            int idx = d - (dc - FR);
            int s0 = Sb[idx];
            if (e & 1) {
                int s1 = (d + 1 < deff && idx + 1 < NB) ? Sb[idx + 1] : s0;
                v[k] = Vop[idx];
                c[k] = (ushort)(4 * (int)v[k] + ((ws * (s0 + s1)) >> 1));
            } else {
                v[k] = Ve[idx];
                c[k] = (ushort)(4 * (int)v[k] + ws * s0);
            }
        }
    }
    ushort b = c[0];
    int bk = 0;
    #pragma unroll
    for (int k = 1; k < 2 * NB; k++) if (c[k] < b) { b = c[k]; bk = k; }
    /* Local 1-px refine + unbiased subpixel & confidence on pure Ve/Vop around bk */
    if (bk > 0 && v[bk - 1] < v[bk]) bk--;
    else if (bk < 2 * NB - 1 && v[bk + 1] < v[bk]) bk++;
    int vb = (int)v[bk], cm = 0, cp = 0, sec = 65535;
    #pragma unroll
    for (int k = 0; k < 2 * NB; k++) {
        if (k == bk - 1) cm = (int)v[k];
        if (k == bk + 1) cp = (int)v[k];
        if (abs(k - bk) > 2) sec = min(sec, (int)v[k]);
    }
    float sub = 0.0f;
    if (bk > 0 && bk < 2 * NB - 1 && cm < 65535 && cp < 65535) {
        int m = max(cm, cp) - vb;
        if (m > 0) sub = (float)((32 * (cm - cp)) / m) * (1.0f / 64.0f);
    }
    dout[i] = max(0.5f * (e0 + bk + sub), 0.0f);
    conf[i] = sec >= 65535 ? 0.0f : (float)((4080 * (sec - vb)) / (sec + 1)) * (1.0f / 16.0f);
    { float cv = max(cm + cp - 2 * vb, 0); q[i] = (cv + CURV_FLOOR * CURV_KF) / (cv + CURV_KF); }
}

/* bandwta_c + bandwta_fine_c in one pass: the fine WTA overwrites all three outputs where it applies, so only
   the surviving body runs per pixel */
__kernel QSG_HALF void bandwta_cf(__global const uchar* Vb, __global const uchar* Sqb, __global const uchar* Vob, __global const float* disp,
                         __global float* dout, __global float* conf, __global float* q, int W, int H, int ovb, int ovob, __global const int* deffp) {
    int i = get_global_id(1) * W + get_global_id(0), deff = deffp[0];
    int dc = (int)round(disp[i]);
    if (dc + FR < min(DS, deff)) {
        size_t o = (size_t)i * 24 + (dc - FR - 8 * ((dc - FR) >> 3));
        bandwta_fine_body(Vb + ovb + o, Vob + ovob + o, Sqb + o, dc, i, deff, dout, conf, q);
    } else {
        int e0 = dc - FR;
        size_t o = (size_t)i * 24 + (e0 - 8 * (e0 >> 3));
        bandwta_body(Vb + ovb + o, Sqb + o, e0, i, deff, dout, conf, q);
    }
}
)CLSRC";

const KernelProgram kKernelPrograms[] = {
    {"img", 2939, kKernelOwn_img},
    {"rf", 2939, kKernelOwn_rf},
    {"wi", 0, kKernelOwn_wi},
    {"q", 2939, kKernelOwn_q},
    {"bw", 2939, kKernelOwn_bw},
};
const int kKernelProgramCount = 5;

}  // namespace classical
