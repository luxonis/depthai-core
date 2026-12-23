// Ported from OpenCV 4.11.0 modules/core/src/arithm.cpp, modules/core/src/arithm.simd.hpp, modules/imgproc/src/accum.simd.hpp, license: notices/opencv-derived-LICENSE

use crate::abi::{array, channels, dst, export, no_overlap, require, src, DaiImage, Error};
use crate::num::{cv_round, SaturateCast};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_ELEM: f64 = 0.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_ELEM: f64 = 0.15;

#[inline(always)]
fn f32_op<const OP: i32>(a: f32, b: f32) -> f32 {
    match OP {
        0 => a + b,
        1 => a * b,
        2 => a / b,
        _ => {
            if b < a {
                b
            } else {
                a
            }
        }
    }
}

export! {
    fn dai_arith_f32(a: *const DaiImage, b: *const DaiImage, dst_img: *const DaiImage, op: i32) {
        let (pa, pb, mut d) = (src::<f32>(a, 1)?, src::<f32>(b, 1)?, dst::<f32>(dst_img, 1)?);
        require(pa.width() == d.width() && pa.height() == d.height() && pb.width() == d.width() && pb.height() == d.height())?;
        let in_place = d.is_view_of(&pa);
        if in_place {
            no_overlap(&[d.byte_range()], &[pb.byte_range()])?;
        } else {
            no_overlap(&[d.byte_range()], &[pa.byte_range(), pb.byte_range()])?;
        }
        match op {
            0 => f32_rows::<0>(&pa, &pb, &mut d, in_place),
            1 => f32_rows::<1>(&pa, &pb, &mut d, in_place),
            2 => f32_rows::<2>(&pa, &pb, &mut d, in_place),
            _ => return Err(Error::Arg),
        }
        Ok(())
    }

    fn dai_arith_f32_scalar(img: *const DaiImage, op: i32, value: f64) {
        let mut d = dst::<f32>(img, 1)?;
        match op {
            0 => f32_scalar_rows::<0>(&mut d, value as f32),
            3 => f32_scalar_rows::<3>(&mut d, value as f32),
            _ => return Err(Error::Arg),
        }
        Ok(())
    }

    fn dai_arith_gain_u8(img: *const DaiImage, gain: *const f64) {
        let g: [f64; 4] = array(gain)?;
        let ch = channels(img)?;
        if ch != 1 && ch != 3 {
            return Err(Error::Type);
        }
        let mut d = dst::<u8>(img, ch)?;
        let mut table = [0u8; 768];
        for (c, t) in table.chunks_exact_mut(256).enumerate().take(ch) {
            t.iter_mut().enumerate().for_each(|(v, o)| *o = cv_round(v as f64 * g[c]).sat());
        }
        let work = par::serial((d.width() * d.height() * ch) as f64 * NS_PER_ELEM);
        par::rows_mut(&mut d, 1, work, |mut band, _| {
            for y in 0..band.height() {
                for p in band.row_mut(y).chunks_exact_mut(ch) {
                    for (c, o) in p.iter_mut().enumerate() {
                        *o = table[(c << 8) | *o as usize];
                    }
                }
            }
        });
        Ok(())
    }

    fn dai_arith_accumulate_product(a: *const DaiImage, b: *const DaiImage, dst_img: *const DaiImage) {
        let ca = channels(a)?;
        if ca != 1 && ca != 3 {
            return Err(Error::Type);
        }
        let (pa, pb, mut d) = (src::<u8>(a, ca)?, src::<u8>(b, 1)?, dst::<f32>(dst_img, ca)?);
        require(pa.width() == d.width() && pa.height() == d.height() && pb.width() == d.width() && pb.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[pa.byte_range(), pb.byte_range()])?;
        let work = par::serial((d.width() * d.height() * ca) as f64 * NS_PER_ELEM);
        par::rows_mut(&mut d, 1, work, |mut band, r| {
            for y in 0..band.height() {
                let (o, ia, ib) = (band.row_mut(y), pa.row(r.start + y), pb.row(r.start + y));
                if ca == 1 {
                    simd::dispatch(#[inline(always)] || o.iter_mut().zip(ia).zip(ib).for_each(|((o, &x), &w)| *o += x as f32 * w as f32))
                } else {
                    let k = super::neon::accum_c3_w1(o, ia, ib);
                    simd::dispatch(#[inline(always)] || weighted_row(&mut o[3 * k..], &ia[3 * k..], &ib[k..]))
                }
            }
        });
        Ok(())
    }
}

fn f32_rows<const OP: i32>(pa: &Plane<f32>, pb: &Plane<f32>, d: &mut PlaneMut<f32>, in_place: bool) {
    let work = par::serial((d.width() * d.height()) as f64 * NS_PER_ELEM);
    par::rows_mut(d, 1, work, |mut band, r| {
        for y in 0..band.height() {
            let (o, ib) = (band.row_mut(y), pb.row(r.start + y));
            if in_place {
                simd::dispatch(
                    #[inline(always)]
                    || o.iter_mut().zip(ib).for_each(|(o, &y)| *o = f32_op::<OP>(*o, y)),
                );
            } else {
                let ia = pa.row(r.start + y);
                simd::dispatch(
                    #[inline(always)]
                    || o.iter_mut().zip(ia).zip(ib).for_each(|((o, &x), &y)| *o = f32_op::<OP>(x, y)),
                );
            }
        }
    });
}

fn f32_scalar_rows<const OP: i32>(d: &mut PlaneMut<f32>, v: f32) {
    let work = par::serial((d.width() * d.height()) as f64 * NS_PER_ELEM);
    par::rows_mut(d, 1, work, |mut band, _| {
        for y in 0..band.height() {
            let o = band.row_mut(y);
            simd::dispatch(
                #[inline(always)]
                || o.iter_mut().for_each(|o| *o = f32_op::<OP>(*o, v)),
            );
        }
    });
}

#[inline(always)]
fn weighted_row(o: &mut [f32], a: &[u8], w: &[u8]) {
    for ((o, x), &w) in o.chunks_exact_mut(3).zip(a.chunks_exact(3)).zip(w) {
        let w = w as f32;
        for (o, &x) in o.iter_mut().zip(x) {
            *o += x as f32 * w;
        }
    }
}
