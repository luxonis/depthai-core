// Ported from OpenCV 4.11.0 modules/imgproc/src/color_yuv.simd.hpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, values, DaiImage, Error};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

const SHIFT: u32 = 20;
const CRY: i32 = 269484;
const CGY: i32 = 528482;
const CBY: i32 = 102760;
const CRU: i32 = -155188;
const CGU: i32 = -305135;
const CBU: i32 = 460324;
const CGV: i32 = -385875;
const CBV: i32 = -74448;
const Y_BIAS: i32 = (1 << (SHIFT - 1)) + (16 << SHIFT);
const C_BIAS: i32 = (1 << (SHIFT - 1)) + (128 << SHIFT);

const BGR: u8 = 0;
const RGB: u8 = 1;
const PLANES: u8 = 2;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 0.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.35;

export! {
    fn dai_color_bgr_to_yuv420(src_imgs: *const DaiImage, n_src: i32, y: *const DaiImage, c0: *const DaiImage, c1: *const DaiImage, flags: i32) {
        let s = match n_src {
            1 => {
                let p = src::<u8>(src_imgs, 3)?;
                [p, p, p]
            }
            3 => {
                let v = values(src_imgs, 3)?;
                [src::<u8>(&v[0], 1)?, src::<u8>(&v[1], 1)?, src::<u8>(&v[2], 1)?]
            }
            _ => return Err(Error::Arg),
        };
        let (w, h) = (s[0].width(), s[0].height());
        require(s.iter().all(|p| p.width() == w && p.height() == h))?;
        let mut yp = dst::<u8>(y, 1)?;
        require(yp.width() == w && yp.height() == h)?;
        let planar = !c1.is_null();
        let mut ca = dst::<u8>(c0, if planar { 1 } else { 2 })?;
        let mut cb = if planar { Some(dst::<u8>(c1, 1)?) } else { None };
        let (cw_floor, cw_ceil) = (w / 2, w.div_ceil(2));
        let (ch_floor, ch_ceil) = (h / 2, h.div_ceil(2));
        require(
            (ca.width() == cw_floor || ca.width() == cw_ceil)
                && (ca.height() == ch_floor || ca.height() == ch_ceil)
                && cb.as_ref().is_none_or(|p| p.width() == ca.width() && p.height() == ca.height()),
        )?;
        let outs = [yp.byte_range(), ca.byte_range(), cb.as_ref().map_or((std::ptr::null(), std::ptr::null()), |p| p.byte_range())];
        no_overlap(&outs, &s.map(|p| p.byte_range()))?;
        let fmt = Fmt { planar, vu: flags & 1 != 0 };
        match (n_src, flags & 2 != 0) {
            (3, _) => convert::<PLANES>(s, &mut yp, &mut ca, cb.as_mut(), fmt),
            (_, true) => convert::<RGB>(s, &mut yp, &mut ca, cb.as_mut(), fmt),
            _ => convert::<BGR>(s, &mut yp, &mut ca, cb.as_mut(), fmt),
        }
        Ok(())
    }

    fn dai_color_bgr_to_yuyv(src_img: *const DaiImage, dst_img: *const DaiImage) {
        let s = src::<u8>(src_img, 3)?;
        let mut d = dst::<u8>(dst_img, 2)?;
        require(s.width() % 2 == 0 && d.width() == s.width() && d.height() == s.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let bytes = d.width() * d.height() * 5;
        let work = (d.width() * d.height()) as f64 * NS_PER_PX;
        par::rows_mem_mut(&mut d, 1, work, bytes, |mut band, r| {
            simd::dispatch_avx512(
                #[inline(always)]
                || {
                    for j in 0..band.height() {
                        yuyv_row(s.row(r.start + j), band.row_mut(j));
                    }
                },
            )
        });
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct Fmt {
    planar: bool,
    vu: bool,
}

#[inline(always)]
fn yuyv_row(s: &[u8], d: &mut [u8]) {
    for (p, q) in s.chunks_exact(6).zip(d.chunks_exact_mut(4)) {
        let (mut u, mut v) = (0i32, 0i32);
        for i in 0..2 {
            let (b, g, r) = (p[3 * i] as i32, p[3 * i + 1] as i32, p[3 * i + 2] as i32);
            q[2 * i] = (((66 * r + 129 * g + 25 * b + 128) >> 8) + 16) as u8;
            u += -38 * r - 74 * g + 112 * b;
            v += 112 * r - 94 * g - 18 * b;
        }
        q[1] = (((u / 2 + 128) >> 8) + 128) as u8;
        q[3] = (((v / 2 + 128) >> 8) + 128) as u8;
    }
}

#[inline(always)]
fn luma(r: u8, g: u8, b: u8) -> u8 {
    ((CRY * r as i32 + CGY * g as i32 + CBY * b as i32 + Y_BIAS) >> SHIFT) as u8
}

#[inline(always)]
fn chroma(r: u8, g: u8, b: u8) -> (u8, u8) {
    let (r, g, b) = (r as i32, g as i32, b as i32);
    let u = (CRU * r + CGU * g + CBU * b + C_BIAS) >> SHIFT;
    let v = (CBU * r + CGV * g + CBV * b + C_BIAS) >> SHIFT;
    (u as u8, v as u8)
}

#[inline(always)]
fn rows<'a, const IN: u8>(s: &[Plane<'a, u8>; 3], y: usize) -> [&'a [u8]; 3] {
    if IN == PLANES {
        [s[0].row(y), s[1].row(y), s[2].row(y)]
    } else {
        [s[0].row(y), &[], &[]]
    }
}

#[inline(always)]
fn pixel<const IN: u8>(s: &[&[u8]; 3], x: usize) -> (u8, u8, u8) {
    match IN {
        BGR => (s[0][3 * x + 2], s[0][3 * x + 1], s[0][3 * x]),
        RGB => (s[0][3 * x], s[0][3 * x + 1], s[0][3 * x + 2]),
        _ => (s[2][x], s[1][x], s[0][x]),
    }
}

fn convert<const IN: u8>(s: [Plane<u8>; 3], y: &mut PlaneMut<u8>, ca: &mut PlaneMut<u8>, cb: Option<&mut PlaneMut<u8>>, f: Fmt) {
    let (w, h) = (s[0].width(), s[0].height());
    let (ya, caa, cba) = (&*y, &*ca, cb.as_deref());
    let bytes = w * h * 4 + ca.width() * ca.height() * 2;
    par::rows_mem(h / 2, 1, (w * h) as f64 * NS_PER_PX, bytes, |r| {
        let (mut yb, mut cab, mut cbb) = unsafe { (ya.band(2 * r.start..2 * r.end), caa.band(r.clone()), cba.map(|p| p.band(r.clone()))) };
        simd::dispatch(
            #[inline(always)]
            || {
                for k in 0..r.len() {
                    let (s0, s1) = (rows::<IN>(&s, 2 * (r.start + k)), rows::<IN>(&s, 2 * (r.start + k) + 1));
                    let (y0, y1) = yb.rows2_mut(2 * k, 2 * k + 1);
                    let v = cbb.as_mut().map_or(&mut [][..], |p| p.row_mut(k));
                    row_pair::<IN>(s0, s1, y0, y1, cab.row_mut(k), v, f);
                }
            },
        )
    });
    if h % 2 == 1 {
        let s0 = rows::<IN>(&s, h - 1);
        for (x, d) in y.row_mut(h - 1).iter_mut().enumerate() {
            let (r, g, b) = pixel::<IN>(&s0, x);
            *d = luma(r, g, b);
        }
        if ca.height() > h / 2 {
            let cw = ca.width();
            let u = ca.row_mut(h / 2);
            let v = cb.map_or(&mut [][..], |p| p.row_mut(h / 2));
            for x in (0..w).step_by(2) {
                let i = x / 2;
                if i < cw {
                    let (r, g, b) = pixel::<IN>(&s0, x);
                    let (cu, cv) = chroma(r, g, b);
                    match (f.planar, f.vu) {
                        (true, _) => (u[i], v[i]) = (cu, cv),
                        (false, false) => (u[2 * i], u[2 * i + 1]) = (cu, cv),
                        (false, true) => (u[2 * i], u[2 * i + 1]) = (cv, cu),
                    }
                }
            }
        }
    }
}

#[inline(always)]
fn row_pair<const IN: u8>(s0: [&[u8]; 3], s1: [&[u8]; 3], y0: &mut [u8], y1: &mut [u8], u: &mut [u8], v: &mut [u8], f: Fmt) {
    let w = y0.len();
    let n = if IN == PLANES { w } else { 3 * w };
    let cw = if f.planar { u.len() } else { u.len() / 2 };
    assert!(
        s0.iter().zip(&s1).take(if IN == PLANES { 3 } else { 1 }).all(|(a, b)| a.len() == n && b.len() == n)
            && y1.len() == w
            && cw >= w / 2
            && v.len() >= if f.planar { cw } else { 0 }
    );
    let done = fast::<IN>(s0, s1, y0, y1, u, v, f);
    for x in done..w {
        let (p, q) = (pixel::<IN>(&s0, x), pixel::<IN>(&s1, x));
        y0[x] = luma(p.0, p.1, p.2);
        y1[x] = luma(q.0, q.1, q.2);
        if x % 2 == 0 && x / 2 < cw {
            let (cu, cv) = chroma(p.0, p.1, p.2);
            let i = x / 2;
            match (f.planar, f.vu) {
                (true, _) => (u[i], v[i]) = (cu, cv),
                (false, false) => (u[2 * i], u[2 * i + 1]) = (cu, cv),
                (false, true) => (u[2 * i], u[2 * i + 1]) = (cv, cu),
            }
        }
    }
}

#[inline(always)]
fn fast<const IN: u8>(s0: [&[u8]; 3], s1: [&[u8]; 3], y0: &mut [u8], y1: &mut [u8], u: &mut [u8], v: &mut [u8], f: Fmt) -> usize {
    #[cfg(target_arch = "x86_64")]
    if simd::level() >= simd::AVX2 {
        return unsafe { avx2::row_pair::<IN>(s0, s1, y0, y1, u, v, f) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::row_pair::<IN>(s0, s1, y0, y1, u, v, f) };
    }
    #[allow(unreachable_code)]
    0
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use super::*;
    use crate::color::x86::load3;
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    #[inline]
    fn part(x: __m256i, k: usize) -> __m256i {
        let h = if k < 2 { _mm256_castsi256_si128(x) } else { _mm256_extracti128_si256::<1>(x) };
        _mm256_cvtepu8_epi32(if k % 2 == 0 { h } else { _mm_unpackhi_epi64(h, h) })
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn dot(r: __m256i, g: __m256i, b: __m256i, k: [i32; 3], bias: i32) -> __m256i {
        let m = |x: __m256i, c: i32| _mm256_mullo_epi32(x, _mm256_set1_epi32(c));
        _mm256_srai_epi32::<20>(_mm256_add_epi32(_mm256_add_epi32(_mm256_add_epi32(m(r, k[0]), m(g, k[1])), m(b, k[2])), _mm256_set1_epi32(bias)))
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn luma32(r: __m256i, g: __m256i, b: __m256i) -> __m256i {
        let y: [__m256i; 4] = crate::simd::array(|k| dot(part(r, k), part(g, k), part(b, k), [CRY, CGY, CBY], Y_BIAS));
        let p = _mm256_packus_epi16(_mm256_packs_epi32(y[0], y[1]), _mm256_packs_epi32(y[2], y[3]));
        _mm256_permutevar8x32_epi32(p, _mm256_setr_epi32(0, 4, 1, 5, 2, 6, 3, 7))
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn chroma16(r: __m256i, g: __m256i, b: __m256i) -> __m256i {
        let even = _mm256_set1_epi64x(0x0e0c_0a08_0604_0200);
        let (r, g, b) = (_mm256_shuffle_epi8(r, even), _mm256_shuffle_epi8(g, even), _mm256_shuffle_epi8(b, even));
        let uv = |k: usize| {
            let (r, g, b) = (part(r, k), part(g, k), part(b, k));
            (dot(r, g, b, [CRU, CGU, CBU], C_BIAS), dot(r, g, b, [CBU, CGV, CBV], C_BIAS))
        };
        let ((u0, v0), (u1, v1)) = (uv(0), uv(2));
        let p = _mm256_packus_epi16(_mm256_packs_epi32(u0, v0), _mm256_packs_epi32(u1, v1));
        _mm256_permutevar8x32_epi32(p, _mm256_setr_epi32(0, 4, 2, 6, 1, 5, 3, 7))
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    unsafe fn rgb<const IN: u8>(s: &[&[u8]; 3], x: usize) -> (__m256i, __m256i, __m256i) {
        unsafe {
            let ld = |p: &[u8]| _mm256_loadu_si256(p.as_ptr().add(x) as *const __m256i);
            match IN {
                BGR => {
                    let [b, g, r] = load3(s[0].as_ptr().add(3 * x));
                    (r, g, b)
                }
                RGB => {
                    let [r, g, b] = load3(s[0].as_ptr().add(3 * x));
                    (r, g, b)
                }
                _ => (ld(s[2]), ld(s[1]), ld(s[0])),
            }
        }
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn row_pair<const IN: u8>(s0: [&[u8]; 3], s1: [&[u8]; 3], y0: &mut [u8], y1: &mut [u8], u: &mut [u8], v: &mut [u8], f: Fmt) -> usize {
        let n = y0.len() / 32 * 32;
        for x in (0..n).step_by(32) {
            unsafe {
                let (r, g, b) = rgb::<IN>(&s0, x);
                _mm256_storeu_si256(y0.as_mut_ptr().add(x) as *mut __m256i, luma32(r, g, b));
                let c = chroma16(r, g, b);
                let (cu, cv) = (_mm256_castsi256_si128(c), _mm256_extracti128_si256::<1>(c));
                if f.planar {
                    _mm_storeu_si128(u.as_mut_ptr().add(x / 2) as *mut __m128i, cu);
                    _mm_storeu_si128(v.as_mut_ptr().add(x / 2) as *mut __m128i, cv);
                } else {
                    let (a, b) = if f.vu { (cv, cu) } else { (cu, cv) };
                    _mm_storeu_si128(u.as_mut_ptr().add(x) as *mut __m128i, _mm_unpacklo_epi8(a, b));
                    _mm_storeu_si128(u.as_mut_ptr().add(x + 16) as *mut __m128i, _mm_unpackhi_epi8(a, b));
                }
                let (r, g, b) = rgb::<IN>(&s1, x);
                _mm256_storeu_si256(y1.as_mut_ptr().add(x) as *mut __m256i, luma32(r, g, b));
            }
        }
        n
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::*;
    use std::arch::aarch64::*;

    #[target_feature(enable = "neon")]
    fn luma_sum(r: uint16x8_t, g: uint16x8_t, b: uint16x8_t) -> (uint32x4_t, uint32x4_t) {
        let lo = |c: i32| (c & 0xffff) as u16;
        let hi = |c: i32| (c >> 16) as u16;
        let high = vmlaq_n_u16(vmlaq_n_u16(vmulq_n_u16(r, hi(CRY)), g, hi(CGY)), b, hi(CBY));
        let bias = vdupq_n_u32(Y_BIAS as u32);
        let s0 = vmlal_n_u16(vmlal_n_u16(vmlal_n_u16(bias, vget_low_u16(r), lo(CRY)), vget_low_u16(g), lo(CGY)), vget_low_u16(b), lo(CBY));
        let s1 = vmlal_high_n_u16(vmlal_high_n_u16(vmlal_high_n_u16(bias, r, lo(CRY)), g, lo(CGY)), b, lo(CBY));
        (vaddq_u32(s0, vshll_n_u16::<16>(vget_low_u16(high))), vaddq_u32(s1, vshll_high_n_u16::<16>(high)))
    }

    #[target_feature(enable = "neon")]
    fn luma16(r: uint8x16_t, g: uint8x16_t, b: uint8x16_t) -> uint8x16_t {
        let half = |f: fn(uint8x16_t) -> uint16x8_t| {
            let (s0, s1) = luma_sum(f(r), f(g), f(b));
            vqmovn_u16(vmovn_high_u32(vmovn_u32(vshrq_n_u32::<20>(s0)), vshrq_n_u32::<20>(s1)))
        };
        vcombine_u8(half(|x| vmovl_u8(vget_low_u8(x))), half(|x| vmovl_high_u8(x)))
    }

    #[target_feature(enable = "neon")]
    fn dot4(r: int32x4_t, g: int32x4_t, b: int32x4_t, k: [i32; 3]) -> uint16x4_t {
        let s = vmlaq_n_s32(vmlaq_n_s32(vmlaq_n_s32(vdupq_n_s32(C_BIAS), r, k[0]), g, k[1]), b, k[2]);
        vqshrun_n_s32::<16>(vshrq_n_s32::<4>(s))
    }

    #[target_feature(enable = "neon")]
    fn chroma16(r: uint8x16_t, g: uint8x16_t, b: uint8x16_t) -> (uint8x16_t, uint8x16_t) {
        let w = |x: uint8x16_t| {
            let (l, h) = (vmovl_u8(vget_low_u8(x)), vmovl_high_u8(x));
            [vget_low_u16(l), vget_high_u16(l), vget_low_u16(h), vget_high_u16(h)].map(|q| vreinterpretq_s32_u32(vmovl_u16(q)))
        };
        let (r, g, b) = (w(r), w(g), w(b));
        let ch = |k: [i32; 3]| {
            let p: [uint16x4_t; 4] = std::array::from_fn(|i| dot4(r[i], g[i], b[i], k));
            vcombine_u8(vqmovn_u16(vcombine_u16(p[0], p[1])), vqmovn_u16(vcombine_u16(p[2], p[3])))
        };
        (ch([CRU, CGU, CBU]), ch([CBU, CGV, CBV]))
    }

    #[target_feature(enable = "neon")]
    #[inline]
    unsafe fn rgb<const IN: u8>(s: &[&[u8]; 3], x: usize) -> (uint8x16_t, uint8x16_t, uint8x16_t) {
        unsafe {
            match IN {
                BGR => {
                    let q = vld3q_u8(s[0].as_ptr().add(3 * x));
                    (q.2, q.1, q.0)
                }
                RGB => {
                    let q = vld3q_u8(s[0].as_ptr().add(3 * x));
                    (q.0, q.1, q.2)
                }
                _ => (vld1q_u8(s[2].as_ptr().add(x)), vld1q_u8(s[1].as_ptr().add(x)), vld1q_u8(s[0].as_ptr().add(x))),
            }
        }
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn row_pair<const IN: u8>(s0: [&[u8]; 3], s1: [&[u8]; 3], y0: &mut [u8], y1: &mut [u8], u: &mut [u8], v: &mut [u8], f: Fmt) -> usize {
        let n = y0.len() / 32 * 32;
        for x in (0..n).step_by(32) {
            unsafe {
                let (ra, ga, ba) = rgb::<IN>(&s0, x);
                let (rb, gb, bb) = rgb::<IN>(&s0, x + 16);
                vst1q_u8(y0.as_mut_ptr().add(x), luma16(ra, ga, ba));
                vst1q_u8(y0.as_mut_ptr().add(x + 16), luma16(rb, gb, bb));
                let (cu, cv) = chroma16(vuzp1q_u8(ra, rb), vuzp1q_u8(ga, gb), vuzp1q_u8(ba, bb));
                if f.planar {
                    vst1q_u8(u.as_mut_ptr().add(x / 2), cu);
                    vst1q_u8(v.as_mut_ptr().add(x / 2), cv);
                } else {
                    let (a, b) = if f.vu { (cv, cu) } else { (cu, cv) };
                    vst2q_u8(u.as_mut_ptr().add(x), uint8x16x2_t(a, b));
                }
                for k in [0, 16] {
                    let (r, g, b) = rgb::<IN>(&s1, x + k);
                    vst1q_u8(y1.as_mut_ptr().add(x + k), luma16(r, g, b));
                }
            }
        }
        n
    }
}
