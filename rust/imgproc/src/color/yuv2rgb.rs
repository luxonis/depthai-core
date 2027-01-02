// Ported from OpenCV 4.11.0 modules/imgproc/src/color_yuv.simd.hpp, modules/imgproc/src/color_rgb.simd.hpp, modules/core/include/opencv2/core/hal/intrin_avx.hpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, values, DaiImage, Error, Result};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

pub(crate) const CY: i32 = 1220542;
pub(crate) const CUB: i32 = 2116026;
pub(crate) const CUG: i32 = -409993;
pub(crate) const CVG: i32 = -852492;
pub(crate) const CVR: i32 = 1673527;
pub(crate) const SHIFT: u32 = 20;
const HALF: i32 = 1 << (SHIFT - 1);

pub const RY: u32 = 9798;
pub const GY: u32 = 19235;
pub const BY: u32 = 3735;
pub const GRAY_SHIFT: u32 = 15;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 0.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.25;

const NV12: u8 = 0;
const NV21: u8 = 1;
const PLANAR: u8 = 2;
const YUYV: u8 = 3;
const BGR: u8 = 0;
const RGB: u8 = 1;
const PLANES: u8 = 2;
const GRAY: u8 = 3;

export! {
    fn dai_color_yuv420_to_bgr(y: *const DaiImage, c0: *const DaiImage, c1: *const DaiImage, dst_imgs: *const DaiImage, n_dst: i32, flags: i32) {
        let yp = src::<u8>(y, 1)?;
        let (w, h) = (yp.width(), yp.height());
        let (fmt, ca, cb) = if c1.is_null() {
            (if flags & 1 != 0 { NV21 } else { NV12 }, src::<u8>(c0, 2)?, None)
        } else {
            (PLANAR, src::<u8>(c0, 1)?, Some(src::<u8>(c1, 1)?))
        };
        require(ca.width() == w / 2 && ca.height() == h / 2 && cb.is_none_or(|p| p.width() == ca.width() && p.height() == ca.height()))?;
        let ins = [yp.byte_range(), ca.byte_range(), cb.unwrap_or(ca).byte_range()];
        let out = Outputs::new(dst_imgs, n_dst, flags, w, h, &ins)?;
        let input = Input { y: yp, a: ca, b: cb.unwrap_or(ca) };
        match fmt {
            NV12 => out.run::<NV12>(input),
            NV21 => out.run::<NV21>(input),
            _ => out.run::<PLANAR>(input),
        }
        Ok(())
    }

    fn dai_color_yuyv_to_bgr(src_img: *const DaiImage, dst_imgs: *const DaiImage, n_dst: i32, flags: i32) {
        let s = src::<u8>(src_img, 2)?;
        require(s.width() % 2 == 0)?;
        let out = Outputs::new(dst_imgs, n_dst, flags & 2, s.width(), s.height(), &[s.byte_range()])?;
        out.run::<YUYV>(Input { y: s, a: s, b: s });
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct Input<'a> {
    y: Plane<'a, u8>,
    a: Plane<'a, u8>,
    b: Plane<'a, u8>,
}

struct Outputs<'a> {
    kind: u8,
    planes: [Option<PlaneMut<'a, u8>>; 3],
}

impl<'a> Outputs<'a> {
    fn new(p: *const DaiImage, n: i32, flags: i32, w: usize, h: usize, ins: &[(*const u8, *const u8)]) -> Result<Self> {
        if n != 1 && n != 3 {
            return Err(Error::Arg);
        }
        let views = values(p, n as usize)?;
        let (kind, n) = match (n, crate::abi::channels(&views[0])?) {
            (1, 3) => (if flags & 2 != 0 { RGB } else { BGR }, 1),
            (1, 1) => (GRAY, 1),
            (3, 1) => (PLANES, 3),
            _ => return Err(Error::Type),
        };
        let mut planes = [None, None, None];
        for (i, slot) in planes.iter_mut().enumerate().take(n) {
            let d = dst::<u8>(&views[i], if kind <= RGB { 3 } else { 1 })?;
            require(d.width() == w && d.height() == h)?;
            *slot = Some(d);
        }
        let none = (std::ptr::null(), std::ptr::null());
        no_overlap(&planes.each_ref().map(|d| d.as_ref().map_or(none, |d| d.byte_range())), ins)?;
        Ok(Outputs { kind, planes })
    }

    fn run<const FMT: u8>(&self, input: Input) {
        match self.kind {
            BGR => self.bands::<FMT, BGR>(input),
            RGB => self.bands::<FMT, RGB>(input),
            PLANES => self.bands::<FMT, PLANES>(input),
            _ => self.bands::<FMT, GRAY>(input),
        }
    }

    fn bands<const FMT: u8, const OUT: u8>(&self, input: Input) {
        let first = self.planes[0].as_ref().expect("an output");
        let (w, h) = (first.width(), first.height());
        let unit = if FMT == YUYV { 1 } else { 2 };
        let in_bytes = if FMT == YUYV { w * h * 2 } else { w * h + (w / 2) * (h / 2) * 2 };
        let out_bytes = w * h * if OUT == GRAY { 1 } else { 3 };
        par::rows_mem(h, unit, (w * h) as f64 * NS_PER_PX, in_bytes + out_bytes, |r| {
            let mut o: [Option<PlaneMut<u8>>; 3] = std::array::from_fn(|k| self.planes[k].as_ref().map(|p| unsafe { p.band(r.clone()) }));
            simd::dispatch(
                #[inline(always)]
                || band::<FMT, OUT>(input, r.start, &mut o),
            );
        });
    }
}

struct Rows<'a> {
    p: [&'a mut [u8]; 3],
}

#[inline(always)]
fn rows<'a>(o: &'a mut [Option<PlaneMut<'_, u8>>; 3], y: usize) -> Rows<'a> {
    let mut it = o.iter_mut();
    Rows { p: simd::array(|_| it.next().and_then(|p| p.as_mut()).map_or(&mut [][..], |q| q.row_mut(y))) }
}

#[inline(always)]
fn band<const FMT: u8, const OUT: u8>(input: Input, start: usize, o: &mut [Option<PlaneMut<u8>>; 3]) {
    let h = o[0].as_ref().expect("an output").height();
    if FMT == YUYV {
        for j in 0..h {
            let row = input.y.row(start + j);
            let mut out = rows(o, j);
            let done = simd_yuyv::<OUT>(row, &mut out);
            for x in (done..row.len() / 2).step_by(2) {
                let q = &row[2 * x..2 * x + 4];
                let t = Terms::new(q[1], q[3]);
                put::<OUT>(&mut out, x, t.rgb(q[0]));
                put::<OUT>(&mut out, x + 1, t.rgb(q[2]));
            }
        }
        return;
    }
    let (w, cw, ch) = (input.y.width(), input.a.width(), input.a.height());
    let terms = |a: &[u8], b: &[u8], c: usize| match FMT {
        NV12 => Terms::new(a[2 * c], a[2 * c + 1]),
        NV21 => Terms::new(a[2 * c + 1], a[2 * c]),
        _ => Terms::new(a[c], b[c]),
    };
    for j in (0..h & !1).step_by(2) {
        let row = start + j;
        let (y0, y1) = (input.y.row(row), input.y.row(row + 1));
        let (a, b) = (input.a.row(row / 2), input.b.row(row / 2));
        let (o0, o1) = two(o, j);
        let (mut r0, mut r1) = (Rows { p: o0 }, Rows { p: o1 });
        let done = simd_pair::<FMT, OUT>(y0, y1, a, b, &mut r0, &mut r1);
        for x in (done..w & !1).step_by(2) {
            let t = terms(a, b, x / 2);
            put::<OUT>(&mut r0, x, t.rgb(y0[x]));
            put::<OUT>(&mut r0, x + 1, t.rgb(y0[x + 1]));
            put::<OUT>(&mut r1, x, t.rgb(y1[x]));
            put::<OUT>(&mut r1, x + 1, t.rgb(y1[x + 1]));
        }
        if w % 2 == 1 {
            let t = terms(a, b, cw - 1);
            put::<OUT>(&mut r0, w - 1, t.rgb(y0[w - 1]));
            put::<OUT>(&mut r1, w - 1, t.rgb(y1[w - 1]));
        }
    }
    if h % 2 == 1 {
        let (y0, a, b) = (input.y.row(start + h - 1), input.a.row(ch - 1), input.b.row(ch - 1));
        let mut r = rows(o, h - 1);
        for (x, &l) in y0.iter().enumerate() {
            put::<OUT>(&mut r, x, terms(a, b, (x / 2).min(cw - 1)).rgb(l));
        }
    }
}

#[inline(always)]
fn two<'a>(o: &'a mut [Option<PlaneMut<'_, u8>>; 3], j: usize) -> ([&'a mut [u8]; 3], [&'a mut [u8]; 3]) {
    let mut a: [&mut [u8]; 3] = [&mut [], &mut [], &mut []];
    let mut b: [&mut [u8]; 3] = [&mut [], &mut [], &mut []];
    for (k, p) in o.iter_mut().enumerate() {
        if let Some(p) = p {
            (a[k], b[k]) = p.rows2_mut(j, j + 1);
        }
    }
    (a, b)
}

#[derive(Clone, Copy)]
struct Terms {
    r: i32,
    g: i32,
    b: i32,
}

impl Terms {
    #[inline(always)]
    fn new(u: u8, v: u8) -> Self {
        let (u, v) = (u as i32 - 128, v as i32 - 128);
        Terms { r: HALF + CVR * v, g: HALF + CVG * v + CUG * u, b: HALF + CUB * u }
    }

    #[inline(always)]
    fn rgb(&self, y: u8) -> [u8; 3] {
        let y = (y as i32 - 16).max(0) * CY;
        let s = |t: i32| ((y + t) >> SHIFT).clamp(0, 255) as u8;
        [s(self.r), s(self.g), s(self.b)]
    }
}

#[inline(always)]
pub fn gray(r: u8, g: u8, b: u8) -> u8 {
    ((b as u32 * BY + g as u32 * GY + r as u32 * RY + (1 << (GRAY_SHIFT - 1))) >> GRAY_SHIFT) as u8
}

#[inline(always)]
fn put<const OUT: u8>(o: &mut Rows, x: usize, [r, g, b]: [u8; 3]) {
    match OUT {
        BGR => o.p[0][3 * x..3 * x + 3].copy_from_slice(&[b, g, r]),
        RGB => o.p[0][3 * x..3 * x + 3].copy_from_slice(&[r, g, b]),
        PLANES => (o.p[0][x], o.p[1][x], o.p[2][x]) = (b, g, r),
        _ => o.p[0][x] = gray(r, g, b),
    }
}

#[inline(always)]
fn simd_pair<const FMT: u8, const OUT: u8>(y0: &[u8], y1: &[u8], a: &[u8], b: &[u8], r0: &mut Rows, r1: &mut Rows) -> usize {
    let n = y0.len();
    assert!(y1.len() == n && a.len() >= if FMT == PLANAR { n / 2 } else { n / 2 * 2 } && b.len() >= a.len().min(n / 2));
    check_rows::<OUT>(r0, n);
    check_rows::<OUT>(r1, n);
    #[cfg(target_arch = "x86_64")]
    if simd::level() >= simd::AVX2 {
        return unsafe { avx2::pair::<FMT, OUT>(y0, y1, a, b, r0, r1) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::pair::<FMT, OUT>(y0, y1, a, b, r0, r1) };
    }
    #[allow(unreachable_code)]
    0
}

#[inline(always)]
fn simd_yuyv<const OUT: u8>(row: &[u8], o: &mut Rows) -> usize {
    let n = row.len() / 2;
    check_rows::<OUT>(o, n);
    #[cfg(target_arch = "x86_64")]
    if simd::level() >= simd::AVX2 {
        return unsafe { avx2::yuyv::<OUT>(row, o) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::yuyv::<OUT>(row, o) };
    }
    #[allow(unreachable_code)]
    0
}

fn check_rows<const OUT: u8>(o: &Rows, n: usize) {
    match OUT {
        BGR | RGB => assert!(o.p[0].len() >= 3 * n),
        PLANES => assert!(o.p.iter().all(|r| r.len() >= n)),
        _ => assert!(o.p[0].len() >= n),
    }
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use super::*;
    use crate::color::x86;
    use std::arch::x86_64::*;

    const SPLIT: [i8; 16] = [0, 2, 4, 6, 8, 10, 12, 14, 1, 3, 5, 7, 9, 11, 13, 15];
    const PIX: [i8; 16] = [0, 4, 1, 5, 2, 6, 3, 7, 8, 12, 9, 13, 10, 14, 11, 15];

    #[target_feature(enable = "avx2")]
    #[inline]
    fn lanes(b: [i8; 16]) -> __m256i {
        _mm256_broadcastsi128_si256(unsafe { _mm_loadu_si128(b.as_ptr() as *const __m128i) })
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn pixel_order() -> __m256i {
        lanes(PIX)
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn widen(x: __m128i, hi: bool) -> __m256i {
        _mm256_cvtepu8_epi32(if hi { _mm_unpackhi_epi64(x, x) } else { x })
    }

    struct T {
        r: [__m256i; 2],
        g: [__m256i; 2],
        b: [__m256i; 2],
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn terms(c: [__m128i; 2]) -> T {
        let (c128, half) = (_mm256_set1_epi32(128), _mm256_set1_epi32(HALF));
        let (cvr, cvg, cug, cub) = (_mm256_set1_epi32(CVR), _mm256_set1_epi32(CVG), _mm256_set1_epi32(CUG), _mm256_set1_epi32(CUB));
        let u: [__m256i; 2] = simd::array(|k| _mm256_sub_epi32(widen(c[k], false), c128));
        let v: [__m256i; 2] = simd::array(|k| _mm256_sub_epi32(widen(c[k], true), c128));
        let mul = |k: __m256i, x: __m256i| _mm256_mullo_epi32(k, x);
        T {
            r: simd::array(|k| _mm256_add_epi32(mul(cvr, v[k]), half)),
            g: simd::array(|k| _mm256_add_epi32(_mm256_add_epi32(mul(cvg, v[k]), mul(cug, u[k])), half)),
            b: simd::array(|k| _mm256_add_epi32(mul(cub, u[k]), half)),
        }
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn shift_sum(y: __m256i, t: __m256i) -> __m256i {
        _mm256_srai_epi32::<20>(_mm256_add_epi32(y, t))
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn channel(ye: [__m256i; 2], yo: [__m256i; 2], t: [__m256i; 2]) -> __m256i {
        let lo = _mm256_packs_epi32(shift_sum(ye[0], t[0]), shift_sum(yo[0], t[0]));
        let hi = _mm256_packs_epi32(shift_sum(ye[1], t[1]), shift_sum(yo[1], t[1]));
        _mm256_permute4x64_epi64::<0xD8>(_mm256_packus_epi16(lo, hi))
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    fn rgb(l: [__m128i; 2], t: &T) -> [__m256i; 3] {
        let (c16, cy) = (_mm_set1_epi8(16), _mm256_set1_epi32(CY));
        let l: [__m128i; 2] = simd::array(|k| _mm_subs_epu8(l[k], c16));
        let ye: [__m256i; 2] = simd::array(|k| _mm256_mullo_epi32(widen(l[k], false), cy));
        let yo: [__m256i; 2] = simd::array(|k| _mm256_mullo_epi32(widen(l[k], true), cy));
        [channel(ye, yo, t.r), channel(ye, yo, t.g), channel(ye, yo, t.b)]
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    unsafe fn luma(p: *const u8) -> [__m128i; 2] {
        let v = _mm256_shuffle_epi8(unsafe { _mm256_loadu_si256(p as *const __m256i) }, lanes(SPLIT));
        [_mm256_castsi256_si128(v), _mm256_extracti128_si256::<1>(v)]
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    unsafe fn chroma<const FMT: u8>(a: &[u8], b: &[u8], i: usize) -> [__m128i; 2] {
        unsafe {
            if FMT == PLANAR {
                let (u, v) = (_mm_loadu_si128(a.as_ptr().add(i) as *const __m128i), _mm_loadu_si128(b.as_ptr().add(i) as *const __m128i));
                return [_mm_unpacklo_epi64(u, v), _mm_unpackhi_epi64(u, v)];
            }
            let c = _mm256_shuffle_epi8(_mm256_loadu_si256(a.as_ptr().add(2 * i) as *const __m256i), lanes(SPLIT));
            let (c0, c1) = (_mm256_castsi256_si128(c), _mm256_extracti128_si256::<1>(c));
            if FMT == NV21 {
                [_mm_shuffle_epi32::<0x4E>(c0), _mm_shuffle_epi32::<0x4E>(c1)]
            } else {
                [c0, c1]
            }
        }
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    unsafe fn store<const OUT: u8>(o: &mut Rows, x: usize, [r, g, b]: [__m256i; 3]) {
        unsafe {
            match OUT {
                BGR | RGB => {
                    let (a0, a2) = if OUT == BGR { (b, r) } else { (r, b) };
                    let order = pixel_order();
                    let [s0, s1, s2] = [a0, g, a2].map(|v| _mm256_shuffle_epi8(v, order));
                    x86::store3(o.p[0].as_mut_ptr().add(3 * x), s0, s1, s2);
                }
                PLANES => {
                    let order = pixel_order();
                    for (row, v) in o.p.iter_mut().zip([b, g, r]) {
                        _mm256_storeu_si256(row.as_mut_ptr().add(x) as *mut __m256i, _mm256_shuffle_epi8(v, order));
                    }
                }
                _ => {
                    let order = pixel_order();
                    let (r, g, b) = (_mm256_shuffle_epi8(r, order), _mm256_shuffle_epi8(g, order), _mm256_shuffle_epi8(b, order));
                    _mm256_storeu_si256(o.p[0].as_mut_ptr().add(x) as *mut __m256i, x86::gray(r, g, b));
                }
            }
        }
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn pair<const FMT: u8, const OUT: u8>(y0: &[u8], y1: &[u8], a: &[u8], b: &[u8], r0: &mut Rows, r1: &mut Rows) -> usize {
        let n = y0.len();
        let mut x = 0;
        while x + 32 <= n {
            unsafe {
                let t = terms(chroma::<FMT>(a, b, x / 2));
                store::<OUT>(r0, x, rgb(luma(y0.as_ptr().add(x)), &t));
                store::<OUT>(r1, x, rgb(luma(y1.as_ptr().add(x)), &t));
            }
            x += 32;
        }
        x
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn yuyv<const OUT: u8>(row: &[u8], o: &mut Rows) -> usize {
        let n = row.len() / 2;
        let group = lanes([0, 4, 8, 12, 2, 6, 10, 14, 1, 5, 9, 13, 3, 7, 11, 15]);
        let spread = _mm256_setr_epi32(0, 4, 1, 5, 2, 6, 3, 7);
        let mut x = 0;
        while x + 32 <= n {
            unsafe {
                let p = row.as_ptr().add(2 * x);
                let q: [__m256i; 2] =
                    simd::array(|k| _mm256_permutevar8x32_epi32(_mm256_shuffle_epi8(_mm256_loadu_si256(p.add(32 * k) as *const __m256i), group), spread));
                let (lo, hi) = (_mm256_unpacklo_epi64(q[0], q[1]), _mm256_unpackhi_epi64(q[0], q[1]));
                let (ye, u) = (_mm256_castsi256_si128(lo), _mm256_extracti128_si256::<1>(lo));
                let (yo, v) = (_mm256_castsi256_si128(hi), _mm256_extracti128_si256::<1>(hi));
                let t = terms([_mm_unpacklo_epi64(u, v), _mm_unpackhi_epi64(u, v)]);
                store::<OUT>(o, x, rgb([_mm_unpacklo_epi64(ye, yo), _mm_unpackhi_epi64(ye, yo)], &t));
            }
            x += 32;
        }
        x
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::*;
    use crate::color::neon::gray16;
    use std::arch::aarch64::*;

    #[target_feature(enable = "neon")]
    fn widen(x: uint8x16_t, sub: i32) -> [int32x4_t; 4] {
        let (lo, hi) = (vmovl_u8(vget_low_u8(x)), vmovl_high_u8(x));
        let s = vdupq_n_s32(sub);
        [
            vsubq_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(lo))), s),
            vsubq_s32(vreinterpretq_s32_u32(vmovl_high_u16(lo)), s),
            vsubq_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(hi))), s),
            vsubq_s32(vreinterpretq_s32_u32(vmovl_high_u16(hi)), s),
        ]
    }

    #[target_feature(enable = "neon")]
    fn pack(y: &[int32x4_t; 4], t: &[int32x4_t; 4]) -> uint8x16_t {
        let a = vqshrn_high_n_s32::<16>(vqshrn_n_s32::<16>(vaddq_s32(y[0], t[0])), vaddq_s32(y[1], t[1]));
        let b = vqshrn_high_n_s32::<16>(vqshrn_n_s32::<16>(vaddq_s32(y[2], t[2])), vaddq_s32(y[3], t[3]));
        vqshrun_high_n_s16::<4>(vqshrun_n_s16::<4>(a), b)
    }

    #[target_feature(enable = "neon")]
    fn channel(ye: &[int32x4_t; 4], yo: &[int32x4_t; 4], t: &[int32x4_t; 4]) -> uint8x16x2_t {
        vzipq_u8(pack(ye, t), pack(yo, t))
    }

    #[target_feature(enable = "neon")]
    fn luma(y: uint8x16_t) -> [int32x4_t; 4] {
        let w = widen(vqsubq_u8(y, vdupq_n_u8(16)), 0);
        [vmulq_n_s32(w[0], CY), vmulq_n_s32(w[1], CY), vmulq_n_s32(w[2], CY), vmulq_n_s32(w[3], CY)]
    }

    struct T {
        r: [int32x4_t; 4],
        g: [int32x4_t; 4],
        b: [int32x4_t; 4],
    }

    #[target_feature(enable = "neon")]
    fn terms(u: uint8x16_t, v: uint8x16_t) -> T {
        let (u, v) = (widen(u, 128), widen(v, 128));
        let half = vdupq_n_s32(HALF);
        T {
            r: [0, 1, 2, 3].map(|k| vmlaq_n_s32(half, v[k], CVR)),
            g: [0, 1, 2, 3].map(|k| vmlaq_n_s32(vmlaq_n_s32(half, v[k], CVG), u[k], CUG)),
            b: [0, 1, 2, 3].map(|k| vmlaq_n_s32(half, u[k], CUB)),
        }
    }

    #[target_feature(enable = "neon")]
    fn rgb(ye: uint8x16_t, yo: uint8x16_t, t: &T) -> [uint8x16x2_t; 3] {
        let (ye, yo) = (luma(ye), luma(yo));
        [channel(&ye, &yo, &t.r), channel(&ye, &yo, &t.g), channel(&ye, &yo, &t.b)]
    }

    #[target_feature(enable = "neon")]
    unsafe fn store<const OUT: u8>(o: &mut Rows, x: usize, [r, g, b]: [uint8x16x2_t; 3]) {
        unsafe {
            match OUT {
                BGR | RGB => {
                    let (c0, c2) = if OUT == BGR { (b, r) } else { (r, b) };
                    let d = o.p[0].as_mut_ptr().add(3 * x);
                    vst3q_u8(d, uint8x16x3_t(c0.0, g.0, c2.0));
                    vst3q_u8(d.add(48), uint8x16x3_t(c0.1, g.1, c2.1));
                }
                PLANES => {
                    for (row, v) in o.p.iter_mut().zip([b, g, r]) {
                        vst1q_u8_x2(row.as_mut_ptr().add(x), v);
                    }
                }
                _ => {
                    let d = o.p[0].as_mut_ptr().add(x);
                    vst1q_u8(d, gray16(r.0, g.0, b.0));
                    vst1q_u8(d.add(16), gray16(r.1, g.1, b.1));
                }
            }
        }
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn pair<const FMT: u8, const OUT: u8>(y0: &[u8], y1: &[u8], a: &[u8], b: &[u8], r0: &mut Rows, r1: &mut Rows) -> usize {
        let n = y0.len();
        let mut x = 0;
        while x + 32 <= n {
            unsafe {
                let (u, v) = match FMT {
                    PLANAR => (vld1q_u8(a.as_ptr().add(x / 2)), vld1q_u8(b.as_ptr().add(x / 2))),
                    NV21 => {
                        let c = vld2q_u8(a.as_ptr().add(x));
                        (c.1, c.0)
                    }
                    _ => {
                        let c = vld2q_u8(a.as_ptr().add(x));
                        (c.0, c.1)
                    }
                };
                let t = terms(u, v);
                let (v0, v1) = (vld2q_u8(y0.as_ptr().add(x)), vld2q_u8(y1.as_ptr().add(x)));
                store::<OUT>(r0, x, rgb(v0.0, v0.1, &t));
                store::<OUT>(r1, x, rgb(v1.0, v1.1, &t));
            }
            x += 32;
        }
        x
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn yuyv<const OUT: u8>(row: &[u8], o: &mut Rows) -> usize {
        let n = row.len() / 2;
        let mut x = 0;
        while x + 32 <= n {
            unsafe {
                let q = vld4q_u8(row.as_ptr().add(2 * x));
                store::<OUT>(o, x, rgb(q.0, q.2, &terms(q.1, q.3)));
            }
            x += 32;
        }
        x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn output_count_is_checked_before_the_outputs_are_read() {
        let (mut y, mut uv) = ([0u8; 8], [128u8; 4]);
        let img = |p: &mut [u8], w: i32, h: i32, ch: u8| DaiImage {
            data: p.as_mut_ptr(),
            stride: (w * ch as i32) as i64,
            width: w,
            height: h,
            elem: crate::abi::Elem::U8 as u8,
            channels: ch,
            reserved: [0; 6],
        };
        let (y, uv) = (img(&mut y, 4, 2, 1), img(&mut uv, 2, 1, 2));
        for n in [0, 2, -1] {
            assert_eq!(unsafe { dai_color_yuv420_to_bgr(&y, &uv, std::ptr::null(), std::ptr::null(), n, 0) }, Error::Arg as i32);
        }
    }
}
