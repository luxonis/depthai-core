// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use super::src::{read_value_f32, BorderSpec, Source};
use crate::abi::{channels, dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Result};
use crate::border::{self, Border};
use crate::interp::{bilinear, INTER_REMAP_COEF_BITS, INTER_TAB_SIZE2};
#[cfg(target_arch = "aarch64")]
use crate::interp::{INTER_BITS, INTER_TAB_SIZE};
use crate::num::{cv_round_f32, saturate_cast, F16};
use crate::par;
use crate::plane::{Plane, PlaneMut};
#[cfg(target_arch = "x86_64")]
use crate::simd;

type ITab = [[i16; 4]; INTER_TAB_SIZE2];
type FTab = [[f32; 4]; INTER_TAB_SIZE2];

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: ([f64; 3], f64) = ([1.6, 2.1, 2.7], 2.0);
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: ([f64; 3], f64) = ([3.3, 3.7, 6.4], 3.0);

const HALF: i32 = 1 << (INTER_REMAP_COEF_BITS - 1);

#[inline(always)]
pub fn cast_u8(v: i32) -> u8 {
    ((v + HALF) >> INTER_REMAP_COEF_BITS).clamp(0, 255) as u8
}

pub trait FloatPx: Copy + Send + Sync + 'static {
    fn load(self) -> f32;
    fn store(v: f32) -> Self;
}
impl FloatPx for u16 {
    #[inline(always)]
    fn load(self) -> f32 {
        self as f32
    }
    #[inline(always)]
    fn store(v: f32) -> Self {
        saturate_cast(cv_round_f32(v))
    }
}
impl FloatPx for f32 {
    #[inline(always)]
    fn load(self) -> f32 {
        self
    }
    #[inline(always)]
    fn store(v: f32) -> Self {
        v
    }
}
impl FloatPx for F16 {
    #[inline(always)]
    fn load(self) -> f32 {
        self.to_f32()
    }
    #[inline(always)]
    fn store(v: f32) -> Self {
        F16::from_f32(v)
    }
}

#[inline(always)]
fn border_taps(s: &Source<impl Copy>, sx: i32, sy: i32, kind: Border) -> Option<[i32; 4]> {
    let (w, h) = (s.width as i32, s.height as i32);
    if kind == Border::Constant && (sx >= w || sx + 1 < 0 || sy >= h || sy + 1 < 0) {
        return None;
    }
    let at = |p, len| border::interpolate(p, len, kind);
    Some([at(sx, w), at(sx + 1, w), at(sy, h), at(sy + 1, h)])
}

#[inline(always)]
fn inside(s: &Source<impl Copy>, sx: i32, sy: i32) -> bool {
    (sx as u32) < (s.width as u32).saturating_sub(1) && (sy as u32) < (s.height as u32).saturating_sub(1)
}

#[inline(always)]
fn pixel_u8<const CN: usize>(s: &Source<u8>, sx: i32, sy: i32, w: &[i16; 4], d: &mut [u8], b: &BorderSpec<u8>) {
    let w = crate::simd::array::<i32, 4>(|n| w[n] as i32);
    if inside(s, sx, sy) {
        let o = sy as usize * s.stride + sx as usize * CN;
        let (r0, r1) = (&s.data[o..o + 2 * CN], &s.data[o + s.stride..o + s.stride + 2 * CN]);
        for (k, o) in d[..CN].iter_mut().enumerate() {
            *o = cast_u8(r0[k] as i32 * w[0] + r0[k + CN] as i32 * w[1] + r1[k] as i32 * w[2] + r1[k + CN] as i32 * w[3]);
        }
        return;
    }
    match border_taps(s, sx, sy, b.kind) {
        None => d[..CN].copy_from_slice(&b.value[..CN]),
        Some([x0, x1, y0, y1]) => {
            let at = |x: i32, y: i32, k: usize| (if x < 0 || y < 0 { b.value[k] } else { s.data[y as usize * s.stride + x as usize * CN + k] }) as i32;
            for (k, o) in d[..CN].iter_mut().enumerate() {
                *o = cast_u8(at(x0, y0, k) * w[0] + at(x1, y0, k) * w[1] + at(x0, y1, k) * w[2] + at(x1, y1, k) * w[3]);
            }
        }
    }
}

#[inline(always)]
fn pixel_f<T: FloatPx>(s: &Source<T>, sx: i32, sy: i32, w: &[f32; 4], d: &mut T, b: &BorderSpec<f32>) {
    if inside(s, sx, sy) {
        let o = sy as usize * s.stride + sx as usize;
        let (r0, r1) = (&s.data[o..o + 2], &s.data[o + s.stride..o + s.stride + 2]);
        *d = T::store(r0[0].load() * w[0] + r0[1].load() * w[1] + r1[0].load() * w[2] + r1[1].load() * w[3]);
        return;
    }
    let at = |x: i32, y: i32| if x < 0 || y < 0 { b.value[0] } else { s.data[y as usize * s.stride + x as usize].load() };
    *d = match border_taps(s, sx, sy, b.kind) {
        None => T::store(b.value[0]),
        Some([x0, x1, y0, y1]) => T::store(at(x0, y0) * w[0] + at(x1, y0) * w[1] + at(x0, y1) * w[2] + at(x1, y1) * w[3]),
    };
}

#[inline(always)]
pub fn linear_row_u8<const CN: usize>(s: &Source<u8>, xy: &[i16], frac: &[u16], d: &mut [u8], b: &BorderSpec<u8>) {
    let tab: &ITab = &bilinear().i;
    #[cfg(target_arch = "x86_64")]
    let x = if simd::level() >= simd::AVX2 { unsafe { avx2::row_u8::<CN>(s, xy, frac, d, tab, b) } } else { 0 };
    #[cfg(target_arch = "aarch64")]
    let x = unsafe { neon::row_u8::<CN>(s, xy, frac, d, tab, b) };
    #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
    let x = 0;
    for i in x..frac.len() {
        pixel_u8::<CN>(s, xy[2 * i] as i32, xy[2 * i + 1] as i32, &tab[(frac[i] as usize) & (INTER_TAB_SIZE2 - 1)], &mut d[i * CN..], b);
    }
}

#[inline(always)]
pub fn linear_row_f<T: FloatPx>(s: &Source<T>, xy: &[i16], frac: &[u16], d: &mut [T], b: &BorderSpec<f32>) {
    let tab: &FTab = &bilinear().f;
    #[cfg(target_arch = "x86_64")]
    let x = if simd::level() >= simd::AVX2 { unsafe { avx2::row_f(s, xy, frac, d, tab, b) } } else { 0 };
    #[cfg(target_arch = "aarch64")]
    let x = unsafe { neon::row_f(s, xy, frac, d, tab, b) };
    #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
    let x = 0;
    for i in x..frac.len() {
        pixel_f(s, xy[2 * i] as i32, xy[2 * i + 1] as i32, &tab[(frac[i] as usize) & (INTER_TAB_SIZE2 - 1)], &mut d[i], b);
    }
}

pub fn map_views<'a>(xy: *const DaiImage, frac: *const DaiImage, w: usize, h: usize) -> Result<(Plane<'a, i16>, Plane<'a, u16>)> {
    let (m, a) = (src::<i16>(xy, 2)?, src::<u16>(frac, 1)?);
    require(m.width() == w && m.height() == h && a.width() == w && a.height() == h)?;
    Ok((m, a))
}

fn run_u8<const CN: usize>(s: Plane<u8>, d: &mut PlaneMut<u8>, m: Plane<i16>, a: Plane<u16>, b: &BorderSpec<u8>) -> Result {
    let s = Source::new(&s)?;
    par::rows_mut(d, 1, (d.width() * d.height()) as f64 * NS_PER_PX.0[CN - 1], |mut band, r| {
        for (j, y) in r.enumerate() {
            linear_row_u8::<CN>(&s, m.row(y), a.row(y), band.row_mut(j), b);
        }
    });
    Ok(())
}

fn run_f<T: FloatPx>(s: Plane<T>, d: &mut PlaneMut<T>, m: Plane<i16>, a: Plane<u16>, b: &BorderSpec<f32>) -> Result {
    let s = Source::new(&s)?;
    par::rows_mut(d, 1, (d.width() * d.height()) as f64 * NS_PER_PX.1, |mut band, r| {
        for (j, y) in r.enumerate() {
            linear_row_f(&s, m.row(y), a.row(y), band.row_mut(j), b);
        }
    });
    Ok(())
}

export! {
    fn dai_remap_linear(src_img: *const DaiImage, dst_img: *const DaiImage, xy: *const DaiImage, frac: *const DaiImage, border: i32, value: *const f64) {
        let (e, cn) = (elem(src_img)?, channels(src_img)?);
        match (e, cn) {
            (Elem::U8, 1..=3) => {
                let (s, mut d) = (src::<u8>(src_img, cn)?, dst::<u8>(dst_img, cn)?);
                let (m, a) = map_views(xy, frac, d.width(), d.height())?;
                no_overlap(&[d.byte_range()], &[s.byte_range(), m.byte_range(), a.byte_range()])?;
                let b = BorderSpec::<u8>::from_c(border, value)?;
                match cn {
                    1 => run_u8::<1>(s, &mut d, m, a, &b),
                    2 => run_u8::<2>(s, &mut d, m, a, &b),
                    _ => run_u8::<3>(s, &mut d, m, a, &b),
                }
            }
            (Elem::U16, 1) => float_kind::<u16>(src_img, dst_img, xy, frac, border, value),
            (Elem::F32, 1) => float_kind::<f32>(src_img, dst_img, xy, frac, border, value),
            (Elem::F16, 1) => float_kind::<F16>(src_img, dst_img, xy, frac, border, value),
            _ => Err(Error::Type),
        }
    }
}

fn float_kind<T: FloatPx + crate::abi::Pixel>(
    src_img: *const DaiImage,
    dst_img: *const DaiImage,
    xy: *const DaiImage,
    frac: *const DaiImage,
    border: i32,
    value: *const f64,
) -> Result {
    let (s, mut d) = (src::<T>(src_img, 1)?, dst::<T>(dst_img, 1)?);
    let (m, a) = map_views(xy, frac, d.width(), d.height())?;
    no_overlap(&[d.byte_range()], &[s.byte_range(), m.byte_range(), a.byte_range()])?;
    let mut b = BorderSpec { kind: Border::from_c(border).ok_or(Error::Arg)?, value: read_value_f32(value)? };
    if std::any::TypeId::of::<T>() == std::any::TypeId::of::<u16>() {
        b.value = b.value.map(|v| saturate_cast::<u16, _>(v as f64) as f32);
    }
    run_f(s, &mut d, m, a, &b)
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use super::*;
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    #[inline]
    fn offsets(vxy: __m256i, xlim: __m256i, ylim: __m256i, mul: __m256i, big: bool, stride: __m256i) -> Option<__m256i> {
        let vx = _mm256_srai_epi32::<16>(_mm256_slli_epi32::<16>(vxy));
        let vy = _mm256_srai_epi32::<16>(vxy);
        let neg = _mm256_set1_epi32(-1);
        let ok = _mm256_and_si256(
            _mm256_and_si256(_mm256_cmpgt_epi32(xlim, vx), _mm256_cmpgt_epi32(vx, neg)),
            _mm256_and_si256(_mm256_cmpgt_epi32(ylim, vy), _mm256_cmpgt_epi32(vy, neg)),
        );
        if _mm256_movemask_epi8(ok) != -1 {
            return None;
        }
        Some(if big { _mm256_add_epi32(_mm256_mullo_epi32(vy, stride), _mm256_mullo_epi32(vx, mul)) } else { _mm256_madd_epi16(vxy, mul) })
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn blend(p0: __m256i, p1: __m256i, w01: __m256i, w23: __m256i) -> __m256i {
        let s = _mm256_add_epi32(_mm256_madd_epi16(p0, w01), _mm256_madd_epi16(p1, w23));
        _mm256_srai_epi32::<15>(_mm256_add_epi32(s, _mm256_set1_epi32(HALF)))
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn rep(b: [i8; 4]) -> __m256i {
        let mut t = [0i8; 16];
        for (i, v) in t.iter_mut().enumerate() {
            let k = b[i % 4];
            *v = if k < 0 { k } else { k + 4 * (i / 4) as i8 };
        }
        _mm256_broadcastsi128_si256(unsafe { _mm_loadu_si128(t.as_ptr() as *const __m128i) })
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn row_u8<const CN: usize>(s: &Source<u8>, xy: &[i16], frac: &[u16], d: &mut [u8], tab: &ITab, b: &BorderSpec<u8>) -> usize {
        let n = frac.len();
        assert!(xy.len() >= 2 * n && d.len() >= CN * n);
        let (w, h) = (s.width as i32, s.height as i32);
        let xlim = if CN == 1 { w - 3 } else { w - 1 };
        if s.data.len() > i32::MAX as usize - 8 {
            return 0;
        }
        let big = s.stride > 32767;
        let stride = _mm256_set1_epi32(s.stride as i32);
        let mul = if big { _mm256_set1_epi32(CN as i32) } else { _mm256_set1_epi32(CN as i32 | ((s.stride as i32) << 16)) };
        let (xl, yl) = (_mm256_set1_epi32(xlim), _mm256_set1_epi32(h - 1));
        let base0 = s.data.as_ptr() as *const i32;
        let base1 = unsafe { s.data.as_ptr().add(s.stride) } as *const i32;
        let tp = tab.as_ptr() as *const i32;
        let mut x = 0;
        while x + 8 <= n {
            let vxy = unsafe { _mm256_loadu_si256(xy.as_ptr().add(2 * x) as *const __m256i) };
            let Some(o) = offsets(vxy, xl, yl, mul, big, stride) else {
                for i in x..x + 8 {
                    let wt = &tab[(frac[i] as usize) & (INTER_TAB_SIZE2 - 1)];
                    pixel_u8::<CN>(s, xy[2 * i] as i32, xy[2 * i + 1] as i32, wt, &mut d[i * CN..], b);
                }
                x += 8;
                continue;
            };
            let (w01, w23) = unsafe {
                let idx = _mm256_and_si256(_mm256_cvtepu16_epi32(_mm_loadu_si128(frac.as_ptr().add(x) as *const __m128i)), _mm256_set1_epi32(1023));
                (_mm256_i32gather_epi32::<8>(tp, idx), _mm256_i32gather_epi32::<8>(tp.add(1), idx))
            };
            let (g0, g1) = unsafe { (_mm256_i32gather_epi32::<1>(base0, o), _mm256_i32gather_epi32::<1>(base1, o)) };
            match CN {
                1 => {
                    let sh = rep([0, -128, 1, -128]);
                    let r = blend(_mm256_shuffle_epi8(g0, sh), _mm256_shuffle_epi8(g1, sh), w01, w23);
                    let p = _mm256_packus_epi16(_mm256_packus_epi32(r, r), _mm256_setzero_si256());
                    let p = _mm256_permutevar8x32_epi32(p, _mm256_setr_epi32(0, 4, 0, 0, 0, 0, 0, 0));
                    unsafe { _mm_storel_epi64(d.as_mut_ptr().add(x) as *mut __m128i, _mm256_castsi256_si128(p)) };
                }
                2 => {
                    let (s0, s1) = (rep([0, -128, 2, -128]), rep([1, -128, 3, -128]));
                    let r0 = blend(_mm256_shuffle_epi8(g0, s0), _mm256_shuffle_epi8(g1, s0), w01, w23);
                    let r1 = blend(_mm256_shuffle_epi8(g0, s1), _mm256_shuffle_epi8(g1, s1), w01, w23);
                    let c = _mm256_or_si256(r0, _mm256_slli_epi32::<8>(r1));
                    let p = _mm256_permute4x64_epi64::<0b1000>(_mm256_packus_epi32(c, c));
                    unsafe { _mm_storeu_si128(d.as_mut_ptr().add(2 * x) as *mut __m128i, _mm256_castsi256_si128(p)) };
                }
                _ => {
                    let (h0, h1) = unsafe {
                        let o2 = _mm256_add_epi32(o, _mm256_set1_epi32(2));
                        (_mm256_i32gather_epi32::<1>(base0, o2), _mm256_i32gather_epi32::<1>(base1, o2))
                    };
                    let mut c = _mm256_setzero_si256();
                    for k in 0..3i8 {
                        let (sa, sb) = (rep([k, -128, -128, -128]), rep([-128, -128, k + 1, -128]));
                        let p0 = _mm256_or_si256(_mm256_shuffle_epi8(g0, sa), _mm256_shuffle_epi8(h0, sb));
                        let p1 = _mm256_or_si256(_mm256_shuffle_epi8(g1, sa), _mm256_shuffle_epi8(h1, sb));
                        let r = blend(p0, p1, w01, w23);
                        c = _mm256_or_si256(c, _mm256_sllv_epi32(r, _mm256_set1_epi32(8 * k as i32)));
                    }
                    let sq = _mm256_setr_epi8(
                        0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, -128, -128, -128, -128, 0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, -128, -128, -128, -128,
                    );
                    let p = _mm256_permutevar8x32_epi32(_mm256_shuffle_epi8(c, sq), _mm256_setr_epi32(0, 1, 2, 4, 5, 6, 3, 7));
                    unsafe {
                        let q = d.as_mut_ptr().add(3 * x);
                        _mm_storeu_si128(q as *mut __m128i, _mm256_castsi256_si128(p));
                        _mm_storel_epi64(q.add(16) as *mut __m128i, _mm256_extracti128_si256::<1>(p));
                    }
                }
            }
            x += 8;
        }
        x
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn weights_f(tab: &FTab, f: &[u16]) -> [__m256; 4] {
        let e = |i: usize| unsafe { _mm_loadu_ps(tab[(f[i] as usize) & (INTER_TAB_SIZE2 - 1)].as_ptr()) };
        let v = |i: usize| _mm256_set_m128(e(i + 4), e(i));
        let (v0, v1, v2, v3) = (v(0), v(1), v(2), v(3));
        let (t0, t1) = (_mm256_unpacklo_ps(v0, v1), _mm256_unpackhi_ps(v0, v1));
        let (t2, t3) = (_mm256_unpacklo_ps(v2, v3), _mm256_unpackhi_ps(v2, v3));
        [_mm256_shuffle_ps::<0x44>(t0, t2), _mm256_shuffle_ps::<0xee>(t0, t2), _mm256_shuffle_ps::<0x44>(t1, t3), _mm256_shuffle_ps::<0xee>(t1, t3)]
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn row_f<T: FloatPx>(s: &Source<T>, xy: &[i16], frac: &[u16], d: &mut [T], tab: &FTab, b: &BorderSpec<f32>) -> usize {
        if std::any::TypeId::of::<T>() != std::any::TypeId::of::<u16>() {
            return 0;
        }
        let n = frac.len();
        assert!(xy.len() >= 2 * n && d.len() >= n);
        let (w, h) = (s.width as i32, s.height as i32);
        if s.data.len() > (i32::MAX as usize - 8) / 2 {
            return 0;
        }
        let big = s.stride > 32767;
        let stride = _mm256_set1_epi32(s.stride as i32);
        let mul = if big { _mm256_set1_epi32(1) } else { _mm256_set1_epi32(1 | ((s.stride as i32) << 16)) };
        let (xl, yl) = (_mm256_set1_epi32(w - 1), _mm256_set1_epi32(h - 1));
        let base0 = s.data.as_ptr();
        let base1 = unsafe { base0.add(s.stride) };
        let mut x = 0;
        while x + 8 <= n {
            let vxy = unsafe { _mm256_loadu_si256(xy.as_ptr().add(2 * x) as *const __m256i) };
            let Some(o) = offsets(vxy, xl, yl, mul, big, stride) else {
                for i in x..x + 8 {
                    pixel_f(s, xy[2 * i] as i32, xy[2 * i + 1] as i32, &tab[(frac[i] as usize) & (INTER_TAB_SIZE2 - 1)], &mut d[i], b);
                }
                x += 8;
                continue;
            };
            let sum = unsafe {
                let wv = weights_f(tab, &frac[x..x + 8]);
                let (g0, g1) = (_mm256_i32gather_epi32::<2>(base0 as *const i32, o), _mm256_i32gather_epi32::<2>(base1 as *const i32, o));
                let lo = |g| _mm256_cvtepi32_ps(_mm256_and_si256(g, _mm256_set1_epi32(0xffff)));
                let hi = |g| _mm256_cvtepi32_ps(_mm256_srli_epi32::<16>(g));
                let (a0, a1, a2, a3) = (lo(g0), hi(g0), lo(g1), hi(g1));
                let m = |a, k: usize| _mm256_mul_ps(a, wv[k]);
                _mm256_add_ps(_mm256_add_ps(_mm256_add_ps(m(a0, 0), m(a1, 1)), m(a2, 2)), m(a3, 3))
            };
            unsafe {
                let p = _mm256_permute4x64_epi64::<0b1000>(_mm256_packus_epi32(_mm256_cvtps_epi32(sum), _mm256_setzero_si256()));
                _mm_storeu_si128(d.as_mut_ptr().add(x) as *mut __m128i, _mm256_castsi256_si128(p));
            }
            x += 8;
        }
        x
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::*;
    use std::arch::aarch64::*;
    use std::ptr::read_unaligned as rd;

    #[target_feature(enable = "neon")]
    #[inline]
    fn rows2(tab: &ITab, a: u16, b: u16) -> int16x8_t {
        let e = |f: u16| u64::from_le_bytes(bytemuck(&tab[(f as usize) & (INTER_TAB_SIZE2 - 1)]));
        vreinterpretq_s16_u64(vcombine_u64(vcreate_u64(e(a)), vcreate_u64(e(b))))
    }

    fn bytemuck(r: &[i16; 4]) -> [u8; 8] {
        let mut o = [0u8; 8];
        for (k, v) in r.iter().enumerate() {
            o[2 * k..2 * k + 2].copy_from_slice(&v.to_le_bytes());
        }
        o
    }

    #[target_feature(enable = "neon")]
    #[inline]
    fn weights(tab: &ITab, f: &[u16]) -> [int16x8_t; 4] {
        let (q0, q1, q2, q3) = (rows2(tab, f[0], f[1]), rows2(tab, f[2], f[3]), rows2(tab, f[4], f[5]), rows2(tab, f[6], f[7]));
        let (e01, o01) = (vuzp1q_s16(q0, q1), vuzp2q_s16(q0, q1));
        let (e23, o23) = (vuzp1q_s16(q2, q3), vuzp2q_s16(q2, q3));
        [vuzp1q_s16(e01, e23), vuzp1q_s16(o01, o23), vuzp2q_s16(e01, e23), vuzp2q_s16(o01, o23)]
    }

    #[target_feature(enable = "neon")]
    #[inline]
    fn blend(p: [int16x8_t; 4], w: &[int16x8_t; 4]) -> uint8x8_t {
        let mut lo = vmull_s16(vget_low_s16(p[0]), vget_low_s16(w[0]));
        let mut hi = vmull_high_s16(p[0], w[0]);
        for k in 1..4 {
            lo = vmlal_s16(lo, vget_low_s16(p[k]), vget_low_s16(w[k]));
            hi = vmlal_high_s16(hi, p[k], w[k]);
        }
        vqmovun_s16(vcombine_s16(vrshrn_n_s32::<15>(lo), vrshrn_n_s32::<15>(hi)))
    }

    #[target_feature(enable = "neon")]
    #[inline]
    fn blend1(top: uint16x8_t, bottom: uint16x8_t, f: uint16x8_t) -> uint8x8_t {
        let (full, mask) = (vdupq_n_u16(INTER_TAB_SIZE as u16), vdupq_n_u16(INTER_TAB_SIZE as u16 - 1));
        let (fx, fy) = (vandq_u16(f, mask), vandq_u16(vshrq_n_u16::<{ INTER_BITS as i32 }>(f), mask));
        let wx = vreinterpretq_u8_u16(vorrq_u16(vsubq_u16(full, fx), vshlq_n_u16::<8>(fx)));
        let across = |p: uint16x8_t| {
            let p = vreinterpretq_u8_u16(p);
            vpaddq_u16(vmull_u8(vget_low_u8(p), vget_low_u8(wx)), vmull_high_u8(p, wx))
        };
        let (t, b, wy) = (across(top), across(bottom), vsubq_u16(full, fy));
        let lo = vmlal_u16(vmull_u16(vget_low_u16(t), vget_low_u16(wy)), vget_low_u16(b), vget_low_u16(fy));
        let hi = vmlal_high_u16(vmull_high_u16(t, wy), b, fy);
        vmovn_u16(vcombine_u16(vrshrn_n_u32::<{ 2 * INTER_BITS as i32 }>(lo), vrshrn_n_u32::<{ 2 * INTER_BITS as i32 }>(hi)))
    }

    #[target_feature(enable = "neon")]
    #[inline]
    fn bytes(v: uint16x8_t) -> (int16x8_t, int16x8_t) {
        (vreinterpretq_s16_u16(vandq_u16(v, vdupq_n_u16(0xff))), vreinterpretq_s16_u16(vshrq_n_u16::<8>(v)))
    }

    #[target_feature(enable = "neon")]
    #[inline]
    unsafe fn taps16(r: *const u8, o: &[u32; 8]) -> uint16x8_t {
        let t = |i: usize| unsafe { rd(r.add(o[i] as usize) as *const u16) };
        let mut v = vdupq_n_u16(t(0));
        v = vsetq_lane_u16::<1>(t(1), v);
        v = vsetq_lane_u16::<2>(t(2), v);
        v = vsetq_lane_u16::<3>(t(3), v);
        v = vsetq_lane_u16::<4>(t(4), v);
        v = vsetq_lane_u16::<5>(t(5), v);
        v = vsetq_lane_u16::<6>(t(6), v);
        vsetq_lane_u16::<7>(t(7), v)
    }

    #[target_feature(enable = "neon")]
    #[inline]
    unsafe fn taps32(r: *const u8, o: &[u32; 8], a: usize) -> uint32x4_t {
        let t = |i: usize| unsafe { rd(r.add(o[a + i] as usize) as *const u32) };
        let mut v = vdupq_n_u32(t(0));
        v = vsetq_lane_u32::<1>(t(1), v);
        v = vsetq_lane_u32::<2>(t(2), v);
        vsetq_lane_u32::<3>(t(3), v)
    }

    #[target_feature(enable = "neon")]
    #[inline]
    unsafe fn taps64(r: *const u8, o: &[u32; 8]) -> uint8x16x4_t {
        let t = |i: usize| unsafe { vcreate_u64(rd(r.add(o[i] as usize) as *const u64)) };
        let q = |i: usize| vreinterpretq_u8_u64(vcombine_u64(t(i), t(i + 1)));
        uint8x16x4_t(q(0), q(2), q(4), q(6))
    }

    #[target_feature(enable = "neon")]
    #[inline]
    fn pick(t: uint8x16x4_t, k: u8) -> int16x8_t {
        let mut idx = [255u8; 16];
        for (i, v) in idx.iter_mut().step_by(2).enumerate() {
            *v = 8 * i as u8 + k;
        }
        vreinterpretq_s16_u8(vqtbl4q_u8(t, unsafe { vld1q_u8(idx.as_ptr()) }))
    }

    #[target_feature(enable = "neon")]
    #[inline]
    unsafe fn row2(r: *const u8, o: &[u32; 8]) -> ((int16x8_t, int16x8_t), (int16x8_t, int16x8_t)) {
        let (p, q) = unsafe { (vreinterpretq_u16_u32(taps32(r, o, 0)), vreinterpretq_u16_u32(taps32(r, o, 4))) };
        (bytes(vuzp1q_u16(p, q)), bytes(vuzp2q_u16(p, q)))
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn row_f<T: FloatPx>(s: &Source<T>, xy: &[i16], frac: &[u16], d: &mut [T], tab: &FTab, b: &BorderSpec<f32>) -> usize {
        let is_u16 = std::any::TypeId::of::<T>() == std::any::TypeId::of::<u16>();
        if !is_u16 && std::any::TypeId::of::<T>() != std::any::TypeId::of::<f32>() {
            return 0;
        }
        let n = frac.len();
        assert!(xy.len() >= 2 * n && d.len() >= n);
        let (w, h) = (s.width as i32, s.height as i32);
        let es = std::mem::size_of::<T>();
        if w < 2 || h < 2 || w > u16::MAX as i32 || h > u16::MAX as i32 || std::mem::size_of_val(s.data) > u32::MAX as usize {
            return 0;
        }
        let (xl, yl) = (vdup_n_u16((w - 1) as u16), vdup_n_u16((h - 1) as u16));
        let base0 = s.data.as_ptr() as *const u8;
        let base1 = base0.wrapping_add(s.stride * es);
        let mut offs = [0u32; 4];
        let mut x = 0;
        while x + 4 <= n {
            let v = unsafe { vld2_s16(xy.as_ptr().add(2 * x)) };
            let (vx, vy) = (vreinterpret_u16_s16(v.0), vreinterpret_u16_s16(v.1));
            if vminv_u16(vand_u16(vclt_u16(vx, xl), vclt_u16(vy, yl))) != 0xffff {
                for i in x..x + 4 {
                    pixel_f(s, xy[2 * i] as i32, xy[2 * i + 1] as i32, &tab[(frac[i] as usize) & (INTER_TAB_SIZE2 - 1)], &mut d[i], b);
                }
                x += 4;
                continue;
            }
            let o = vmulq_n_u32(vmlaq_n_u32(vmovl_u16(vx), vmovl_u16(vy), s.stride as u32), es as u32);
            unsafe { vst1q_u32(offs.as_mut_ptr(), o) };
            let wt = |i: usize| unsafe { vld1q_f32(tab[(frac[x + i] as usize) & (INTER_TAB_SIZE2 - 1)].as_ptr()) };
            let (t0, t1) = (vtrn1q_f32(wt(0), wt(1)), vtrn2q_f32(wt(0), wt(1)));
            let (t2, t3) = (vtrn1q_f32(wt(2), wt(3)), vtrn2q_f32(wt(2), wt(3)));
            let f64s = vreinterpretq_f64_f32;
            let w0 = vreinterpretq_f32_f64(vtrn1q_f64(f64s(t0), f64s(t2)));
            let w2 = vreinterpretq_f32_f64(vtrn2q_f64(f64s(t0), f64s(t2)));
            let w1 = vreinterpretq_f32_f64(vtrn1q_f64(f64s(t1), f64s(t3)));
            let w3 = vreinterpretq_f32_f64(vtrn2q_f64(f64s(t1), f64s(t3)));
            let ((p00, p01), (p10, p11)) = unsafe { (taps_f(base0, &offs, is_u16), taps_f(base1, &offs, is_u16)) };
            let sum = vaddq_f32(vaddq_f32(vaddq_f32(vmulq_f32(p00, w0), vmulq_f32(p01, w1)), vmulq_f32(p10, w2)), vmulq_f32(p11, w3));
            let out = d.as_mut_ptr().wrapping_add(x) as *mut u8;
            unsafe {
                if is_u16 {
                    vst1_u16(out as *mut u16, vqmovn_u32(vcvtnq_u32_f32(sum)));
                } else {
                    vst1q_f32(out as *mut f32, sum);
                }
            }
            x += 4;
        }
        x
    }

    #[target_feature(enable = "neon")]
    #[inline]
    unsafe fn taps_f(r: *const u8, o: &[u32; 4], is_u16: bool) -> (float32x4_t, float32x4_t) {
        if is_u16 {
            let t = |i: usize| unsafe { rd(r.add(o[i] as usize) as *const u32) };
            let mut v = vdupq_n_u32(t(0));
            v = vsetq_lane_u32::<1>(t(1), v);
            v = vsetq_lane_u32::<2>(t(2), v);
            v = vsetq_lane_u32::<3>(t(3), v);
            (vcvtq_f32_u32(vandq_u32(v, vdupq_n_u32(0xffff))), vcvtq_f32_u32(vshrq_n_u32::<16>(v)))
        } else {
            let t = |i: usize| unsafe { vcreate_f32(rd(r.add(o[i] as usize) as *const u64)) };
            let (a, b) = (vcombine_f32(t(0), t(1)), vcombine_f32(t(2), t(3)));
            (vuzp1q_f32(a, b), vuzp2q_f32(a, b))
        }
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn row_u8<const CN: usize>(s: &Source<u8>, xy: &[i16], frac: &[u16], d: &mut [u8], tab: &ITab, b: &BorderSpec<u8>) -> usize {
        let n = frac.len();
        assert!(xy.len() >= 2 * n && d.len() >= CN * n);
        let (w, h) = (s.width as i32, s.height as i32);
        let xlim = if CN == 3 { w - 2 } else { w - 1 };
        if xlim <= 0 || h < 2 || w > u16::MAX as i32 || h > u16::MAX as i32 || s.data.len() > u32::MAX as usize {
            return 0;
        }
        let (xl, yl) = (vdupq_n_u16(xlim as u16), vdupq_n_u16((h - 1) as u16));
        let stride = s.stride as u32;
        let base0 = s.data.as_ptr();
        let base1 = base0.wrapping_add(s.stride);
        let mut offs = [0u32; 8];
        let mut x = 0;
        while x + 8 <= n {
            let v = unsafe { vld2q_s16(xy.as_ptr().add(2 * x)) };
            let (vx, vy) = (vreinterpretq_u16_s16(v.0), vreinterpretq_u16_s16(v.1));
            if vminvq_u16(vandq_u16(vcltq_u16(vx, xl), vcltq_u16(vy, yl))) != 0xffff {
                for i in x..x + 8 {
                    let wt = &tab[(frac[i] as usize) & (INTER_TAB_SIZE2 - 1)];
                    pixel_u8::<CN>(s, xy[2 * i] as i32, xy[2 * i + 1] as i32, wt, &mut d[i * CN..], b);
                }
                x += 8;
                continue;
            }
            let o_lo = vmlaq_n_u32(vmulq_n_u32(vmovl_u16(vget_low_u16(vx)), CN as u32), vmovl_u16(vget_low_u16(vy)), stride);
            let o_hi = vmlaq_n_u32(vmulq_n_u32(vmovl_high_u16(vx), CN as u32), vmovl_high_u16(vy), stride);
            unsafe {
                vst1q_u32(offs.as_mut_ptr(), o_lo);
                vst1q_u32(offs.as_mut_ptr().add(4), o_hi);
            }
            let out = &mut d[x * CN..(x + 8) * CN];
            unsafe {
                if CN == 1 {
                    vst1_u8(out.as_mut_ptr(), blend1(taps16(base0, &offs), taps16(base1, &offs), vld1q_u16(frac.as_ptr().add(x))));
                    x += 8;
                    continue;
                }
                let wv = weights(tab, &frac[x..x + 8]);
                match CN {
                    2 => {
                        let ((l0c0, l0c1), (r0c0, r0c1)) = row2(base0, &offs);
                        let ((l1c0, l1c1), (r1c0, r1c1)) = row2(base1, &offs);
                        let c0 = blend([l0c0, r0c0, l1c0, r1c0], &wv);
                        let c1 = blend([l0c1, r0c1, l1c1, r1c1], &wv);
                        vst2_u8(out.as_mut_ptr(), uint8x8x2_t(c0, c1));
                    }
                    _ => {
                        let (t0, t1) = (taps64(base0, &offs), taps64(base1, &offs));
                        let c0 = blend([pick(t0, 0), pick(t0, 3), pick(t1, 0), pick(t1, 3)], &wv);
                        let c1 = blend([pick(t0, 1), pick(t0, 4), pick(t1, 1), pick(t1, 4)], &wv);
                        let c2 = blend([pick(t0, 2), pick(t0, 5), pick(t1, 2), pick(t1, 5)], &wv);
                        vst3_u8(out.as_mut_ptr(), uint8x8x3_t(c0, c1, c2));
                    }
                }
            }
            x += 8;
        }
        x
    }
}
