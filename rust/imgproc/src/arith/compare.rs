// Ported from OpenCV 4.11.0 modules/core/src/arithm.cpp, modules/core/src/arithm.simd.hpp, modules/imgproc/src/thresh.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Pixel, Result};
use crate::convert::fast;
use crate::num::SaturateCast;
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_ELEM: f64 = 0.4;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_ELEM: f64 = 0.15;

const CMP_EQ: i32 = 0;
const CMP_GT: i32 = 1;
const CMP_GE: i32 = 2;
const CMP_LT: i32 = 3;
const CMP_LE: i32 = 4;
const CMP_NE: i32 = 5;

export! {
    fn dai_arith_compare(src_img: *const DaiImage, dst_img: *const DaiImage, op: i32, value: f64) {
        if !matches!(op, CMP_EQ | CMP_GT | CMP_GE | CMP_LT | CMP_LE | CMP_NE) {
            return Err(Error::Arg);
        }
        let d = dst::<u8>(dst_img, 1)?;
        match elem(src_img)? {
            Elem::U8 => compare_with(src::<u8>(src_img, 1)?, d, op, integer(value, 0.0, 255.0)? as u8),
            Elem::S32 => compare_with(src::<i32>(src_img, 1)?, d, op, integer(value, i32::MIN as f64, i32::MAX as f64)?),
            Elem::F32 => compare_with(src::<f32>(src_img, 1)?, d, op, value as f32),
            _ => Err(Error::Type),
        }
    }

    fn dai_arith_neural_mask(disp: *const DaiImage, conf: *const DaiImage, edge: *const DaiImage, t_conf: f32, t_edge: f32) {
        let (mut d, c, e) = (dst::<f32>(disp, 1)?, src::<f32>(conf, 1)?, src::<f32>(edge, 1)?);
        same3(&d.as_plane(), &c, &e)?;
        no_overlap(&[d.byte_range()], &[c.byte_range(), e.byte_range()])?;
        par::rows_mut(&mut d, 1, work(&c) * 3.0, |mut band, r| {
            for y in 0..band.height() {
                let row = band.row_mut(y);
                simd::dispatch(
                    #[inline(always)]
                    || mask_row(row, c.row(r.start + y), e.row(r.start + y), t_conf, t_edge),
                );
            }
        });
        Ok(())
    }

    fn dai_arith_neural_outputs(disp: *const DaiImage, conf: *const DaiImage, edge: *const DaiImage, disp16: *const DaiImage, conf8: *const DaiImage, edge8: *const DaiImage, t_conf: f32, t_edge: f32, mask: i32) {
        if !(0..=1).contains(&mask) {
            return Err(Error::Arg);
        }
        let (mut d, c, e) = (dst::<f32>(disp, 1)?, src::<f32>(conf, 1)?, src::<f32>(edge, 1)?);
        let (o16, oc, oe) = (dst::<u16>(disp16, 1)?, dst::<u8>(conf8, 1)?, dst::<u8>(edge8, 1)?);
        same3(&d.as_plane(), &c, &e)?;
        same3(&o16.as_plane(), &oc.as_plane(), &oe.as_plane())?;
        require(o16.width() == d.width() && o16.height() == d.height())?;
        let outs = [d.byte_range(), o16.byte_range(), oc.byte_range(), oe.byte_range()];
        no_overlap(&outs, &[c.byte_range(), e.byte_range()])?;
        let (o16, oc, oe) = (&o16, &oc, &oe);
        par::rows_mut(&mut d, 1, work(&c) * 6.0, |mut band, r| {
            for y in 0..band.height() {
                let (row, cy, ey, yy) = (band.row_mut(y), c.row(r.start + y), e.row(r.start + y), r.start + y);
                let (mut a, mut b, mut z) = unsafe { (o16.band(yy..yy + 1), oc.band(yy..yy + 1), oe.band(yy..yy + 1)) };
                let (a, b, z) = (a.row_mut(0), b.row_mut(0), z.row_mut(0));
                #[cfg(target_arch = "aarch64")]
                let done = neon::neural_outputs(row, cy, ey, a, b, z, (mask == 1).then_some((t_conf, t_edge)));
                #[cfg(not(target_arch = "aarch64"))]
                let done = 0;
                let (row, cy, ey) = (&mut row[done..], &cy[done..], &ey[done..]);
                if mask == 1 {
                    simd::dispatch(
                        #[inline(always)]
                        || mask_row(row, cy, ey, t_conf, t_edge),
                    );
                }
                to_int::<u16>(row, &mut a[done..], 16.0);
                to_int::<u8>(cy, &mut b[done..], 255.0);
                to_int::<u8>(ey, &mut z[done..], 1.0);
            }
        });
        Ok(())
    }
}

fn work<T>(p: &Plane<T>) -> f64 {
    (p.width() * p.height() * p.channels()) as f64 * NS_PER_ELEM
}

fn same3<A, B, C>(a: &Plane<A>, b: &Plane<B>, c: &Plane<C>) -> Result {
    require(a.width() == b.width() && a.height() == b.height() && a.width() == c.width() && a.height() == c.height())
}

#[inline(always)]
fn mask_row(d: &mut [f32], c: &[f32], e: &[f32], t_conf: f32, t_edge: f32) {
    for ((d, &c), &e) in d.iter_mut().zip(c).zip(e) {
        if c < t_conf || e > t_edge {
            *d = 0.0;
        }
    }
}

fn to_int<T: Pixel>(i: &[f32], o: &mut [T], a: f32)
where
    f32: SaturateCast<T>,
{
    let bytes = std::mem::size_of_val(o);
    let ob = unsafe { std::slice::from_raw_parts_mut(o.as_mut_ptr() as *mut u8, bytes) };
    let done = if T::ELEM == Elem::U16 { fast::f32_to_int::<true>(i, ob, a, 0.0) } else { fast::f32_to_int::<false>(i, ob, a, 0.0) };
    simd::dispatch(
        #[inline(always)]
        || o[done..].iter_mut().zip(&i[done..]).for_each(|(o, &v)| *o = (v * a).sat()),
    );
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use std::arch::aarch64::*;

    pub fn neural_outputs(d: &mut [f32], c: &[f32], e: &[f32], o16: &mut [u16], oc: &mut [u8], oe: &mut [u8], mask: Option<(f32, f32)>) -> usize {
        let n = d.len() / 16 * 16;
        assert!(c.len() >= n && e.len() >= n && o16.len() >= n && oc.len() >= n && oe.len() >= n);
        for x in (0..n).step_by(16) {
            unsafe {
                let (mut di, mut ci, mut ei) = ([vdupq_n_s32(0); 4], [vdupq_n_s32(0); 4], [vdupq_n_s32(0); 4]);
                let int = |v: float32x4_t| vandq_s32(vcvtnq_s32_f32(v), vreinterpretq_s32_u32(vcltq_f32(v, vdupq_n_f32(2_147_483_648.0))));
                for k in 0..4 {
                    let at = x + 4 * k;
                    let (mut dv, cv, ev) = (vld1q_f32(d.as_ptr().add(at)), vld1q_f32(c.as_ptr().add(at)), vld1q_f32(e.as_ptr().add(at)));
                    if let Some((t_conf, t_edge)) = mask {
                        let off = vorrq_u32(vcltq_f32(cv, vdupq_n_f32(t_conf)), vcgtq_f32(ev, vdupq_n_f32(t_edge)));
                        dv = vbslq_f32(off, vdupq_n_f32(0.0), dv);
                        vst1q_f32(d.as_mut_ptr().add(at), dv);
                    }
                    (di[k], ci[k], ei[k]) = (int(vmulq_n_f32(dv, 16.0)), int(vmulq_n_f32(cv, 255.0)), int(ev));
                }
                let u8s = |i: [int32x4_t; 4]| {
                    let (lo, hi) = (vcombine_s16(vqmovn_s32(i[0]), vqmovn_s32(i[1])), vcombine_s16(vqmovn_s32(i[2]), vqmovn_s32(i[3])));
                    vcombine_u8(vqmovun_s16(lo), vqmovun_s16(hi))
                };
                vst1q_u16(o16.as_mut_ptr().add(x), vcombine_u16(vqmovun_s32(di[0]), vqmovun_s32(di[1])));
                vst1q_u16(o16.as_mut_ptr().add(x + 8), vcombine_u16(vqmovun_s32(di[2]), vqmovun_s32(di[3])));
                vst1q_u8(oc.as_mut_ptr().add(x), u8s(ci));
                vst1q_u8(oe.as_mut_ptr().add(x), u8s(ei));
            }
        }
        n
    }
}

fn integer(value: f64, min: f64, max: f64) -> Result<i32> {
    if value.fract() != 0.0 || value < min || value > max {
        return Err(Error::Arg);
    }
    Ok(value as i32)
}

fn compare_with<T: Pixel + PartialOrd>(s: Plane<T>, d: PlaneMut<u8>, op: i32, b: T) -> Result {
    match op {
        CMP_EQ => map_u8(s, d, move |a| a == b),
        CMP_GT => map_u8(s, d, move |a| b < a),
        CMP_GE => map_u8(s, d, move |a| b <= a),
        CMP_LT => map_u8(s, d, move |a| a < b),
        CMP_LE => map_u8(s, d, move |a| a <= b),
        _ => map_u8(s, d, move |a| a != b),
    }
}

fn map_u8<T: Pixel>(s: Plane<T>, mut d: PlaneMut<u8>, f: impl Fn(T) -> bool + Sync) -> Result {
    require(s.width() == d.width() && s.height() == d.height())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    par::rows_mut(&mut d, 1, par::serial(work(&s)), |mut band, r| {
        for y in 0..band.height() {
            let (i, o) = (s.row(r.start + y), band.row_mut(y));
            simd::dispatch(
                #[inline(always)]
                || o.iter_mut().zip(i).for_each(|(o, &v)| *o = if f(v) { 255 } else { 0 }),
            );
        }
    });
    Ok(())
}
