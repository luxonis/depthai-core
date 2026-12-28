// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use crate::interp::INTER_BITS;
use crate::mat3::Mat3;
use crate::num::cv_round;
use crate::remap::fixed_from_int;
use crate::simd;

pub(super) const SEG: usize = 256;

pub(super) const AB_BITS: u32 = 10;
pub(super) const AB_SCALE: f64 = (1 << AB_BITS) as f64;
const TAB: f64 = (1 << INTER_BITS) as f64;
pub(super) const ROUND_DELTA: i32 = 1 << (AB_BITS - INTER_BITS - 1);
pub(super) const SHIFT: u32 = AB_BITS - INTER_BITS;

#[derive(Clone, Debug)]
pub enum Warp {
    Affine([f64; 6], Vec<i32>, Vec<i32>),
    Perspective([f64; 9], usize),
}

pub(crate) fn affine_inverse(m: [f64; 6]) -> [f64; 6] {
    let mut m = m;
    let mut d = m[0] * m[4] - m[1] * m[3];
    d = if d != 0.0 { 1.0 / d } else { 0.0 };
    let (a11, a22) = (m[4] * d, m[0] * d);
    m[0] = a11;
    m[1] *= -d;
    m[3] *= -d;
    m[4] = a22;
    let b1 = -m[0] * m[2] - m[1] * m[5];
    let b2 = -m[3] * m[2] - m[4] * m[5];
    m[2] = b1;
    m[5] = b2;
    m
}

pub fn perspective_inverse(m: [f64; 9]) -> [f64; 9] {
    Mat3(m).inverse().map_or([0.0; 9], |i| i.0)
}

pub fn perspective_block(width: usize, height: usize) -> usize {
    let bh0 = 16.min(height);
    (1024 / bh0).min(width)
}

#[inline(always)]
fn clamp_int(v: f64) -> f64 {
    let (lo, hi) = (i32::MIN as f64, i32::MAX as f64);
    let m = if v < hi { v } else { hi };
    if lo < m {
        m
    } else {
        lo
    }
}

impl Warp {
    pub fn affine(m: [f64; 6], width: usize) -> Warp {
        let col = |k: usize| (0..width).map(|x| cv_round(m[k] * x as f64 * AB_SCALE)).collect();
        Warp::Affine(m, col(0), col(3))
    }

    #[inline(always)]
    pub fn row(&self, x: usize, y: usize, xy: &mut [i16], frac: &mut [u16]) {
        match self {
            Warp::Affine(m, ad, bd) => simd::dispatch(
                #[inline(always)]
                || affine_row(m, ad, bd, x, y, xy, frac),
            ),
            Warp::Perspective(m, bw0) => simd::dispatch_avx512(
                #[inline(always)]
                || perspective_row(m, *bw0, x, y, xy, frac),
            ),
        }
    }
}

#[inline(always)]
fn store(xs: &[i32], ys: &[i32], xy: &mut [i16], frac: &mut [u16]) {
    for (((p, a), &x), &y) in xy.chunks_exact_mut(2).zip(frac.iter_mut()).zip(xs).zip(ys) {
        let (q, f) = fixed_from_int(x, y);
        p.copy_from_slice(&q);
        *a = f;
    }
}

#[inline(always)]
pub(super) fn row_term(m: &[f64; 6], k: usize, y: usize) -> i32 {
    cv_round((m[k] * y as f64 + m[k + 1]) * AB_SCALE).wrapping_add(ROUND_DELTA)
}

#[allow(clippy::too_many_arguments, reason = "one row of the OpenCV block line")]
#[inline(always)]
fn affine_row(m: &[f64; 6], ad: &[i32], bd: &[i32], x0: usize, y: usize, xy: &mut [i16], frac: &mut [u16]) {
    let (ox, oy) = (row_term(m, 1, y), row_term(m, 4, y));
    let n = frac.len();
    let (ad, bd) = (&ad[x0..x0 + n], &bd[x0..x0 + n]);
    #[cfg(target_arch = "aarch64")]
    let done = affine_row_neon(ox, oy, ad, bd, xy, frac);
    #[cfg(not(target_arch = "aarch64"))]
    let done = 0;
    let (mut xs, mut ys) = ([0i32; SEG], [0i32; SEG]);
    let (xs, ys) = (&mut xs[..n - done], &mut ys[..n - done]);
    for i in 0..n - done {
        xs[i] = ox.wrapping_add(ad[done + i]) >> SHIFT;
        ys[i] = oy.wrapping_add(bd[done + i]) >> SHIFT;
    }
    store(xs, ys, &mut xy[2 * done..], &mut frac[done..]);
}

#[cfg(target_arch = "aarch64")]
fn affine_row_neon(ox: i32, oy: i32, ad: &[i32], bd: &[i32], xy: &mut [i16], frac: &mut [u16]) -> usize {
    use std::arch::aarch64::*;
    let n = frac.len();
    assert!(ad.len() >= n && bd.len() >= n && xy.len() >= 2 * n);
    let mut i = 0;
    while i + 8 <= n {
        unsafe {
            let sum = |d: &[i32], o: i32, k: usize| vaddq_s32(vld1q_s32(d.as_ptr().add(i + k)), vdupq_n_s32(o));
            let (x0, x1, y0, y1) = (sum(ad, ox, 0), sum(ad, ox, 4), sum(bd, oy, 0), sum(bd, oy, 4));
            let whole = |a: int32x4_t, b: int32x4_t| vcombine_s16(vqshrn_n_s32::<{ AB_BITS as i32 }>(a), vqshrn_n_s32::<{ AB_BITS as i32 }>(b));
            let part = |a: int32x4_t, b: int32x4_t| {
                let low = vcombine_s16(vshrn_n_s32::<{ SHIFT as i32 }>(a), vshrn_n_s32::<{ SHIFT as i32 }>(b));
                vandq_u16(vreinterpretq_u16_s16(low), vdupq_n_u16((1 << INTER_BITS) - 1))
            };
            vst2q_s16(xy.as_mut_ptr().add(2 * i), int16x8x2_t(whole(x0, x1), whole(y0, y1)));
            vst1q_u16(frac.as_mut_ptr().add(i), vorrq_u16(part(x0, x1), vshlq_n_u16::<{ INTER_BITS as i32 }>(part(y0, y1))));
        }
        i += 8;
    }
    i
}

#[inline(always)]
fn round_clamped(v: f64) -> i32 {
    let v = clamp_int(v);
    let c = 4503599627370496.0f64.copysign(v);
    unsafe { ((v + c) - c).to_int_unchecked::<i32>() }
}

#[inline(always)]
fn perspective_seg(c: [f64; 6], first: f64, xs: &mut [i32], ys: &mut [i32]) {
    let [gx, gy, gw, m0, m3, m6] = c;
    for (k, (ox, oy)) in xs.iter_mut().zip(ys.iter_mut()).enumerate() {
        let x1 = first + k as f64;
        let w = gw + m6 * x1;
        let inv = TAB / w;
        let w = if w != 0.0 { inv } else { 0.0 };
        *ox = round_clamped((gx + m0 * x1) * w);
        *oy = round_clamped((gy + m3 * x1) * w);
    }
}

#[inline(always)]
fn perspective_row(m: &[f64; 9], bw0: usize, x0: usize, y: usize, xy: &mut [i16], frac: &mut [u16]) {
    let n = xy.len() / 2;
    let yf = y as f64;
    let (mut xs, mut ys) = ([0i32; SEG], [0i32; SEG]);
    let mut i = 0;
    while i < n {
        let x = x0 + i;
        let block = x - x % bw0;
        let end = (block + bw0 - x).min(n - i);
        let bx = block as f64;
        let (gx, gy, gw) = (m[0] * bx + m[1] * yf + m[2], m[3] * bx + m[4] * yf + m[5], m[6] * bx + m[7] * yf + m[8]);
        perspective_seg([gx, gy, gw, m[0], m[3], m[6]], (x - block) as f64, &mut xs[..end], &mut ys[..end]);
        store(&xs[..end], &ys[..end], &mut xy[2 * i..2 * (i + end)], &mut frac[i..i + end]);
        i += end;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamp_as_cpp() {
        assert_eq!(clamp_int(f64::NAN), i32::MAX as f64);
        assert_eq!(clamp_int(-1e300), i32::MIN as f64);
        assert_eq!(clamp_int(3.5), 3.5);
        for v in [0.5, 1.5, 2.5, -0.5, -2.5, 2147483647.0, 2147483646.5, -2147483648.0, 1e300, -1e300, f64::NAN, 0.49999999999999994, -7.5] {
            assert_eq!(round_clamped(v), cv_round(clamp_int(v)), "{v}");
        }
        assert_eq!(perspective_block(1920, 1080), 64);
        assert_eq!(perspective_block(40, 3), 40);
    }
}
