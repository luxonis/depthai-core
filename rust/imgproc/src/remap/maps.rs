// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};
use crate::interp::INTER_BITS;
use crate::num::{cv_round_f32, saturate_cast};
use crate::par;
use crate::plane::Plane;
use crate::simd;

const TAB: i32 = 1 << INTER_BITS;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 2.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 1.0;

#[inline(always)]
fn fixed_entry(x: f32, y: f32) -> ([i16; 2], u16) {
    let ix = cv_round_f32(x * TAB as f32);
    let iy = cv_round_f32(y * TAB as f32);
    fixed_from_int(ix, iy)
}

#[inline(always)]
pub fn fixed_from_int(ix: i32, iy: i32) -> ([i16; 2], u16) {
    let xy = [saturate_cast::<i16, _>(ix >> INTER_BITS), saturate_cast::<i16, _>(iy >> INTER_BITS)];
    (xy, ((iy & (TAB - 1)) * TAB + (ix & (TAB - 1))) as u16)
}

#[inline(always)]
fn nearest_coord(v: f32) -> i32 {
    let r = if v.abs() < 2_147_483_648.0 { v } else { -32768.0 };
    let r = if r > 32767.0 { 32767.0 } else { r };
    let r = if r < -32768.0 { -32768.0 } else { r };
    unsafe { r.round_ties_even().to_int_unchecked() }
}

fn fixed_rows(mx: &[f32], my: Option<&[f32]>, xy: &mut [i16], frac: &mut [u16]) {
    #[cfg(target_arch = "aarch64")]
    let done = neon::fixed_rows(mx, my, xy, frac);
    #[cfg(not(target_arch = "aarch64"))]
    let done = 0;
    for i in done..frac.len() {
        let (x, y) = match my {
            Some(my) => (mx[i], my[i]),
            None => (mx[2 * i], mx[2 * i + 1]),
        };
        let (p, a) = fixed_entry(x, y);
        xy[2 * i] = p[0];
        xy[2 * i + 1] = p[1];
        frac[i] = a;
    }
}

#[inline(always)]
fn gather_row(mx: &[f32], my: &[f32], width: i32, height: i32, pitch: i32, channels: i32, out: &mut [i32]) {
    #[cfg(target_arch = "aarch64")]
    let done = neon::gather_row(mx, my, width, height, pitch, channels, out);
    #[cfg(not(target_arch = "aarch64"))]
    let done = 0;
    for ((o, &x), &y) in out.iter_mut().zip(mx).zip(my).skip(done) {
        let (sx, sy) = (nearest_coord(x), nearest_coord(y));
        let inside = ((sx as u32) < width as u32) & ((sy as u32) < height as u32);
        *o = if inside { sy.wrapping_mul(pitch).wrapping_add(sx.wrapping_mul(channels)) } else { -1 };
    }
}

export! {
    fn dai_remap_fixed_map(map_x: *const DaiImage, map_y: *const DaiImage, xy: *const DaiImage, frac: *const DaiImage) {
        let (d, a) = (dst::<i16>(xy, 2)?, dst::<u16>(frac, 1)?);
        let (w, h) = (a.width(), a.height());
        require(d.width() == w && d.height() == h)?;
        let (mx, my) = if map_y.is_null() {
            (src::<f32>(map_x, 2)?, None)
        } else {
            (src::<f32>(map_x, 1)?, Some(src::<f32>(map_y, 1)?))
        };
        require(mx.width() == w && mx.height() == h && my.is_none_or(|m| m.width() == w && m.height() == h))?;
        let mut ins = vec![mx.byte_range()];
        ins.extend(my.map(|m| m.byte_range()));
        no_overlap(&[d.byte_range(), a.byte_range()], &ins)?;
        par::rows(h, 1, (w * h) as f64 * NS_PER_PX, |r| {
            let (mut db, mut ab) = unsafe { (d.band(r.clone()), a.band(r.clone())) };
            for (j, y) in r.enumerate() {
                fixed_rows(mx.row(y), my.map(|m| m.row(y)), db.row_mut(j), ab.row_mut(j));
            }
        });
        Ok(())
    }

    fn dai_remap_gather_map(map_x: *const DaiImage, map_y: *const DaiImage, src_width: i32, src_height: i32, pitch: i32, channels: i32, offsets: *const DaiImage) {
        let (mx, my, mut o) = (src::<f32>(map_x, 1)?, src::<f32>(map_y, 1)?, dst::<i32>(offsets, 1)?);
        let (w, h) = (o.width(), o.height());
        require(mx.width() == w && mx.height() == h && my.width() == w && my.height() == h)?;
        let span = (pitch as i64) * (src_height as i64 - 1) + src_width as i64 * channels as i64;
        if src_width <= 0 || src_height <= 0 || !(1..=4).contains(&channels) || (pitch as i64) < src_width as i64 * channels as i64 || span > i32::MAX as i64 {
            return Err(Error::Arg);
        }
        no_overlap(&[o.byte_range()], &[mx.byte_range(), my.byte_range()])?;
        par::rows_mut(&mut o, 1, (w * h) as f64 * NS_PER_PX, |mut band, r| {
            simd::dispatch(#[inline(always)] || for (j, y) in r.enumerate() {
                gather_row(mx.row(y), my.row(y), src_width, src_height, pitch, channels, band.row_mut(j));
            });
        });
        Ok(())
    }

    fn dai_remap_half_map(map: *const DaiImage, out: *const DaiImage) {
        let (m, mut o) = (src::<f32>(map, 1)?, dst::<f32>(out, 1)?);
        require(m.width() == 2 * o.width() && m.height() == 2 * o.height())?;
        no_overlap(&[o.byte_range()], &[m.byte_range()])?;
        for y in 0..o.height() {
            let s = m.row(2 * y);
            for (x, d) in o.row_mut(y).iter_mut().enumerate() {
                *d = s[2 * x] * 0.5;
            }
        }
        Ok(())
    }

    fn dai_remap_compose_gather(outer: *const DaiImage, inner: *const DaiImage, inner_pitch: i32, out: *const DaiImage) {
        let (a, b, mut o) = (src::<i32>(outer, 1)?, src::<i32>(inner, 1)?, dst::<i32>(out, 1)?);
        require(b.width() == o.width() && b.height() == o.height())?;
        if inner_pitch < a.width() as i32 {
            return Err(Error::Arg);
        }
        no_overlap(&[o.byte_range()], &[a.byte_range(), b.byte_range()])?;
        let mut bad = false;
        for y in 0..o.height() {
            for (d, &i) in o.row_mut(y).iter_mut().zip(b.row(y)) {
                *d = compose_one(&a, i, inner_pitch as usize).unwrap_or_else(|| {
                    bad = true;
                    -1
                });
            }
        }
        if bad {
            Err(Error::Arg)
        } else {
            Ok(())
        }
    }
}

fn compose_one(outer: &Plane<i32>, i: i32, pitch: usize) -> Option<i32> {
    if i < 0 {
        return Some(-1);
    }
    let (y, x) = (i as usize / pitch, i as usize % pitch);
    (y < outer.height() && x < outer.width()).then(|| outer.row(y)[x])
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::{INTER_BITS, TAB};
    use std::arch::aarch64::*;

    pub fn gather_row(mx: &[f32], my: &[f32], width: i32, height: i32, pitch: i32, channels: i32, out: &mut [i32]) -> usize {
        let n = out.len().min(mx.len()).min(my.len()) / 4 * 4;
        for i in (0..n).step_by(4) {
            unsafe {
                let pixel = |p: *const f32| {
                    let v = vld1q_f32(p);
                    let v = vbslq_s32(vcaltq_f32(v, vdupq_n_f32(2_147_483_648.0)), vcvtnq_s32_f32(v), vdupq_n_s32(-1));
                    vminq_s32(v, vdupq_n_s32(32767))
                };
                let (x, y) = (pixel(mx.as_ptr().add(i)), pixel(my.as_ptr().add(i)));
                let inside =
                    vandq_u32(vcltq_u32(vreinterpretq_u32_s32(x), vdupq_n_u32(width as u32)), vcltq_u32(vreinterpretq_u32_s32(y), vdupq_n_u32(height as u32)));
                let offset = vmlaq_n_s32(vmulq_n_s32(x, channels), y, pitch);
                vst1q_s32(out.as_mut_ptr().add(i), vbslq_s32(inside, offset, vdupq_n_s32(-1)));
            }
        }
        n
    }

    pub fn fixed_rows(mx: &[f32], my: Option<&[f32]>, xy: &mut [i16], frac: &mut [u16]) -> usize {
        let n = frac.len() / 8 * 8;
        assert!(xy.len() >= 2 * n && my.map_or(mx.len() >= 2 * n, |my| mx.len() >= n && my.len() >= n));
        let round = |v: float32x4_t| unsafe {
            let v = vmulq_n_f32(v, TAB as f32);
            vbslq_s32(vcaltq_f32(v, vdupq_n_f32(2_147_483_648.0)), vcvtnq_s32_f32(v), vdupq_n_s32(i32::MIN))
        };
        for i in (0..n).step_by(8) {
            unsafe {
                let (x, y) = match my {
                    Some(my) => (vld1q_f32_x2(mx.as_ptr().add(i)), vld1q_f32_x2(my.as_ptr().add(i))),
                    None => {
                        let (a, b) = (vld2q_f32(mx.as_ptr().add(2 * i)), vld2q_f32(mx.as_ptr().add(2 * i + 8)));
                        (float32x4x2_t(a.0, b.0), float32x4x2_t(a.1, b.1))
                    }
                };
                let (x, y) = ([round(x.0), round(x.1)], [round(y.0), round(y.1)]);
                let pixel = |v: [int32x4_t; 2]| vcombine_s16(vqshrn_n_s32::<{ INTER_BITS as i32 }>(v[0]), vqshrn_n_s32::<{ INTER_BITS as i32 }>(v[1]));
                let part = |v: [int32x4_t; 2]| vandq_s16(vcombine_s16(vmovn_s32(v[0]), vmovn_s32(v[1])), vdupq_n_s16(TAB as i16 - 1));
                vst2q_s16(xy.as_mut_ptr().add(2 * i), int16x8x2_t(pixel(x), pixel(y)));
                vst1q_u16(frac.as_mut_ptr().add(i), vreinterpretq_u16_s16(vmlaq_n_s16(part(x), part(y), TAB as i16)));
            }
        }
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_offsets_round_and_saturate_like_the_scalar_formula() {
        let special = [0.5, 1.5, 2.5, -0.5, -0.500_01, 32766.5, 32767.5, 40000.0, -40000.0, 2_147_483_648.0, -2_147_483_648.0, 3e9, f32::INFINITY];
        let mut values: Vec<f32> = (0..400).map(|i| i as f32 * 0.37 - 20.0).collect();
        values.extend(special);
        values.extend([f32::NEG_INFINITY, f32::NAN, 32767.0, -32768.0]);
        let n = values.len();
        for (shift, width, height) in [(0, 100, 90), (100, 32768, 32768), (n / 2, 1, 32767), (n - 3, 120, 1)] {
            let other: Vec<f32> = (0..n).map(|i| values[(i + shift) % n]).collect();
            let mut out = vec![0i32; n];
            gather_row(&values, &other, width, height, 4096, 3, &mut out);
            for i in 0..n {
                let pixel = |v: f32| saturate_cast::<i16, _>(cv_round_f32(v)) as i32;
                let (x, y) = (pixel(values[i]), pixel(other[i]));
                let expected = if (0..width).contains(&x) && (0..height).contains(&y) { y * 4096 + 3 * x } else { -1 };
                assert_eq!(out[i], expected, "({}, {})", values[i], other[i]);
            }
        }
    }
}
