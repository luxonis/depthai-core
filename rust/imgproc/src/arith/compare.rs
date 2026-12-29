// Ported from OpenCV 4.11.0 modules/core/src/arithm.cpp, modules/core/src/arithm.simd.hpp, modules/imgproc/src/thresh.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Pixel, Result};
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
        *d = if (c < t_conf) | (e > t_edge) { 0.0 } else { *d };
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
