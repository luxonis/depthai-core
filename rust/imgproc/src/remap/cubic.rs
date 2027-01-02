// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use super::linear::{cast_u8, map_views, FloatPx};
use super::src::{read_value, read_value_f32, Source};
use crate::abi::{channels, dst, elem, export, no_overlap, src, DaiImage, Elem, Error, Pixel, Result};
#[cfg(target_arch = "aarch64")]
use crate::interp::CUBIC_TAB_SIZE2;
use crate::interp::{bicubic, cubic_position, INTER_REMAP_COEF_SCALE};
use crate::num::F16;
use crate::par;
use crate::plane::{Plane, PlaneMut};
#[cfg(target_arch = "x86_64")]
use crate::simd;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: ([f64; 3], f64) = ([2.9, 4.5, 6.0], 8.0);
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: ([f64; 3], f64) = ([9.8, 15.0, 20.0], 12.0);

#[inline(always)]
fn taps(p: i32, len: usize) -> std::ops::Range<i32> {
    p.max(0)..(p + 4).min(len as i32)
}

#[inline(always)]
fn inside(s: &Source<impl Copy>, sx: i32, sy: i32) -> bool {
    (sx as u32) < (s.width as u32).saturating_sub(3) && (sy as u32) < (s.height as u32).saturating_sub(3)
}

fn pixel_u8<const CN: usize>(s: &Source<u8>, sx: i32, sy: i32, w: &[i16; 16], d: &mut [u8], border: &[u8; 4]) {
    #[cfg(target_arch = "aarch64")]
    if inside(s, sx, sy) && (CN == 1 || (sx as u32) < (s.width as u32).saturating_sub(5)) {
        return unsafe { neon::pixel_u8::<CN>(s, sx as usize, sy as usize, w, d) };
    }
    #[cfg(target_arch = "x86_64")]
    if simd::level() >= simd::AVX2 && inside(s, sx, sy) && (CN == 1 || (sx as u32) < (s.width as u32).saturating_sub(5)) {
        return unsafe { avx2::pixel_u8::<CN>(s, sx as usize, sy as usize, w, d) };
    }
    let w = w.map(|v| v as i32);
    if inside(s, sx, sy) {
        let o = sy as usize * s.stride + sx as usize * CN;
        for (k, out) in d[..CN].iter_mut().enumerate() {
            let mut sum = 0i32;
            for r in 0..4 {
                let p = &s.data[o + r * s.stride + k..];
                sum += p[0] as i32 * w[4 * r] + p[CN] as i32 * w[4 * r + 1] + p[2 * CN] as i32 * w[4 * r + 2] + p[3 * CN] as i32 * w[4 * r + 3];
            }
            *out = cast_u8(sum);
        }
        return;
    }
    for (k, out) in d[..CN].iter_mut().enumerate() {
        let c = border[k] as i32;
        let mut sum = c * INTER_REMAP_COEF_SCALE;
        for y in taps(sy, s.height) {
            for x in taps(sx, s.width) {
                sum += (s.data[y as usize * s.stride + x as usize * CN + k] as i32 - c) * w[(4 * (y - sy) + x - sx) as usize];
            }
        }
        *out = cast_u8(sum);
    }
}

fn pixel_f<T: FloatPx>(s: &Source<T>, sx: i32, sy: i32, w: &[f32; 16], d: &mut T, border: f32) {
    if inside(s, sx, sy) {
        let o = sy as usize * s.stride + sx as usize;
        let t = |r: usize| {
            let p = &s.data[o + r * s.stride..];
            p[0].load() * w[4 * r] + p[1].load() * w[4 * r + 1] + p[2].load() * w[4 * r + 2] + p[3].load() * w[4 * r + 3]
        };
        let mut sum = t(0);
        sum += t(1);
        sum += t(2);
        sum += t(3);
        *d = T::store(sum);
        return;
    }
    let mut sum = border;
    for y in taps(sy, s.height) {
        for x in taps(sx, s.width) {
            sum += (s.data[y as usize * s.stride + x as usize].load() - border) * w[(4 * (y - sy) + x - sx) as usize];
        }
    }
    *d = T::store(sum);
}

fn run_u8<const CN: usize>(s: Plane<u8>, d: &mut PlaneMut<u8>, m: Plane<i16>, a: Plane<u16>, border: &[u8; 4]) -> Result {
    let s = Source::new(&s)?;
    let tab = &bicubic().i;
    par::rows_mut(d, 1, (d.width() * d.height()) as f64 * NS_PER_PX.0[CN - 1], |mut band, r| {
        for (j, y) in r.enumerate() {
            let (xy, fr, out) = (m.row(y), a.row(y), band.row_mut(j));
            for i in 0..fr.len() {
                let (sx, sy, k) = cubic_position(xy[2 * i] as i32 - 1, xy[2 * i + 1] as i32 - 1, fr[i]);
                pixel_u8::<CN>(&s, sx, sy, &tab[k], &mut out[i * CN..], border);
            }
        }
    });
    Ok(())
}

fn run_f<T: FloatPx + Pixel>(src_img: *const DaiImage, dst_img: *const DaiImage, xy: *const DaiImage, frac: *const DaiImage, value: *const f64) -> Result {
    let (sp, mut d) = (src::<T>(src_img, 1)?, dst::<T>(dst_img, 1)?);
    let (m, a) = map_views(xy, frac, d.width(), d.height())?;
    no_overlap(&[d.byte_range()], &[sp.byte_range(), m.byte_range(), a.byte_range()])?;
    let border = read_value_f32(value)?[0];
    let s = Source::new(&sp)?;
    let tab = &bicubic().f;
    par::rows_mut(&mut d, 1, (m.width() * m.height()) as f64 * NS_PER_PX.1, |mut band, r| {
        for (j, y) in r.enumerate() {
            let (xy, fr, out) = (m.row(y), a.row(y), band.row_mut(j));
            #[cfg(target_arch = "aarch64")]
            let done = unsafe { neon::row_f(&s, xy, fr, out, tab) };
            #[cfg(not(target_arch = "aarch64"))]
            let done = 0;
            for i in done..fr.len() {
                let (sx, sy, k) = cubic_position(xy[2 * i] as i32 - 1, xy[2 * i + 1] as i32 - 1, fr[i]);
                pixel_f(&s, sx, sy, &tab[k], &mut out[i], border);
            }
        }
    });
    Ok(())
}

export! {
    fn dai_remap_cubic(src_img: *const DaiImage, dst_img: *const DaiImage, xy: *const DaiImage, frac: *const DaiImage, value: *const f64) {
        match (elem(src_img)?, channels(src_img)?) {
            (Elem::U8, cn @ (1 | 3)) => {
                let (s, mut d) = (src::<u8>(src_img, cn)?, dst::<u8>(dst_img, cn)?);
                let (m, a) = map_views(xy, frac, d.width(), d.height())?;
                no_overlap(&[d.byte_range()], &[s.byte_range(), m.byte_range(), a.byte_range()])?;
                let border = read_value(value)?;
                if cn == 1 {
                    run_u8::<1>(s, &mut d, m, a, &border)
                } else {
                    run_u8::<3>(s, &mut d, m, a, &border)
                }
            }
            (Elem::F32, 1) => run_f::<f32>(src_img, dst_img, xy, frac, value),
            (Elem::F16, 1) => run_f::<F16>(src_img, dst_img, xy, frac, value),
            _ => Err(Error::Type),
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::*;
    use std::arch::aarch64::*;
    use std::ptr::read_unaligned as rd;

    #[target_feature(enable = "neon")]
    pub unsafe fn pixel_u8<const CN: usize>(s: &Source<u8>, x: usize, y: usize, w: &[i16; 16], d: &mut [u8]) {
        let base = s.data.as_ptr().wrapping_add(y * s.stride + x * CN);
        let (wa, wb) = unsafe { (vld1q_s16(w.as_ptr()), vld1q_s16(w.as_ptr().add(8))) };
        let wr = [vget_low_s16(wa), vget_high_s16(wa), vget_low_s16(wb), vget_high_s16(wb)];
        let mut acc = [vdupq_n_s32(0); 3];
        for (r, wr) in wr.iter().enumerate() {
            let p = base.wrapping_add(r * s.stride);
            if CN == 1 {
                let t = vreinterpret_u8_u32(vdup_n_u32(unsafe { rd(p as *const u32) }));
                acc[0] = vmlal_s16(acc[0], vget_low_s16(vreinterpretq_s16_u16(vmovl_u8(t))), *wr);
            } else {
                let t = unsafe { vld1q_u8(p) };
                for (k, a) in acc.iter_mut().enumerate() {
                    let idx = [k as u8, k as u8 + 3, k as u8 + 6, k as u8 + 9, 255, 255, 255, 255];
                    let c = vqtbl1_u8(t, unsafe { vld1_u8(idx.as_ptr()) });
                    *a = vmlal_s16(*a, vget_low_s16(vreinterpretq_s16_u16(vmovl_u8(c))), *wr);
                }
            }
        }
        for (k, o) in d[..CN].iter_mut().enumerate() {
            *o = cast_u8(vaddvq_s32(acc[k]));
        }
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn row_f<T: FloatPx>(s: &Source<T>, xy: &[i16], frac: &[u16], d: &mut [T], tab: &[[f32; 16]; CUBIC_TAB_SIZE2]) -> usize {
        if std::any::TypeId::of::<T>() != std::any::TypeId::of::<f32>() {
            return 0;
        }
        let n = frac.len().min(d.len()).min(xy.len() / 2);
        let (w, h) = ((s.width as i32 - 3).max(0) as u32, (s.height as i32 - 3).max(0) as u32);
        let base = s.data.as_ptr() as *const f32;
        let mut x = 0;
        while x + 4 <= n {
            let mut at = [0usize; 4];
            let mut wt = [&tab[0]; 4];
            let mut ok = true;
            for (k, (a, t)) in at.iter_mut().zip(wt.iter_mut()).enumerate() {
                let (sx, sy, i) = cubic_position(xy[2 * (x + k)] as i32 - 1, xy[2 * (x + k) + 1] as i32 - 1, frac[x + k]);
                ok &= (sx as u32) < w && (sy as u32) < h;
                *a = (sy.max(0) as usize) * s.stride + sx.max(0) as usize;
                *t = &tab[i];
            }
            if !ok {
                break;
            }
            let mut sum = vdupq_n_f32(0.0);
            for r in 0..4 {
                let (tp, wp) = unsafe {
                    (
                        transpose(std::array::from_fn(|k| vld1q_f32(base.add(at[k] + r * s.stride)))),
                        transpose(std::array::from_fn(|k| vld1q_f32(wt[k].as_ptr().add(4 * r)))),
                    )
                };
                let row = vaddq_f32(vaddq_f32(vaddq_f32(vmulq_f32(tp[0], wp[0]), vmulq_f32(tp[1], wp[1])), vmulq_f32(tp[2], wp[2])), vmulq_f32(tp[3], wp[3]));
                sum = if r == 0 { row } else { vaddq_f32(sum, row) };
            }
            unsafe { vst1q_f32(d.as_mut_ptr().add(x) as *mut f32, sum) };
            x += 4;
        }
        x
    }

    #[target_feature(enable = "neon")]
    #[inline]
    fn transpose(v: [float32x4_t; 4]) -> [float32x4_t; 4] {
        let (a, b) = (vtrn1q_f32(v[0], v[1]), vtrn2q_f32(v[0], v[1]));
        let (c, e) = (vtrn1q_f32(v[2], v[3]), vtrn2q_f32(v[2], v[3]));
        let (f, g) = (vreinterpretq_f64_f32, vreinterpretq_f32_f64);
        [g(vtrn1q_f64(f(a), f(c))), g(vtrn1q_f64(f(b), f(e))), g(vtrn2q_f64(f(a), f(c))), g(vtrn2q_f64(f(b), f(e)))]
    }
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use super::*;
    use std::arch::x86_64::*;
    use std::ptr::read_unaligned as rd;

    #[target_feature(enable = "avx2")]
    #[inline]
    fn dot(taps: __m128i, w: __m256i) -> i32 {
        let p = _mm256_madd_epi16(_mm256_cvtepu8_epi16(taps), w);
        let q = _mm_add_epi32(_mm256_castsi256_si128(p), _mm256_extracti128_si256::<1>(p));
        let q = _mm_add_epi32(q, _mm_shuffle_epi32::<0b0100_1110>(q));
        _mm_cvtsi128_si32(_mm_add_epi32(q, _mm_shuffle_epi32::<0b1011_0001>(q)))
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn pixel_u8<const CN: usize>(s: &Source<u8>, x: usize, y: usize, w: &[i16; 16], d: &mut [u8]) {
        let base = s.data.as_ptr().wrapping_add(y * s.stride + x * CN);
        let row = |r: usize| base.wrapping_add(r * s.stride);
        let wv = unsafe { _mm256_loadu_si256(w.as_ptr() as *const __m256i) };
        if CN == 1 {
            let t = |r: usize| unsafe { rd(row(r) as *const i32) };
            d[0] = cast_u8(dot(_mm_setr_epi32(t(0), t(1), t(2), t(3)), wv));
            return;
        }
        let sort = _mm_setr_epi8(0, 3, 6, 9, 1, 4, 7, 10, 2, 5, 8, 11, -1, -1, -1, -1);
        let r = |k: usize| _mm_shuffle_epi8(unsafe { _mm_loadu_si128(row(k) as *const __m128i) }, sort);
        let (r0, r1, r2, r3) = (r(0), r(1), r(2), r(3));
        let (a, b) = (_mm_unpacklo_epi32(r0, r1), _mm_unpacklo_epi32(r2, r3));
        let (c, e) = (_mm_unpackhi_epi32(r0, r1), _mm_unpackhi_epi32(r2, r3));
        d[0] = cast_u8(dot(_mm_unpacklo_epi64(a, b), wv));
        d[1] = cast_u8(dot(_mm_unpackhi_epi64(a, b), wv));
        d[2] = cast_u8(dot(_mm_unpacklo_epi64(c, e), wv));
    }
}
