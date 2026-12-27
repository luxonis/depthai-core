// Ported from OpenCV 4.11.0 modules/stitching/src/blenders.cpp, modules/stitching/src/stitcher.cpp, license: notices/opencv-derived-LICENSE

use super::by3;
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};
use crate::num::saturate_cast;
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

const WEIGHT_EPS: f32 = 1e-5;
#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 3.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 1.0;

fn rows2<A: Send + Sync, B: Send + Sync>(a: &mut PlaneMut<A>, b: &mut PlaneMut<B>, f: impl Fn(usize, &mut [A], &mut [B]) + Sync) {
    let (a, b) = (&*a, &*b);
    par::rows(a.height(), 1, (a.width() * a.height()) as f64 * NS_PER_PX, |r| {
        let (mut ab, mut bb) = unsafe { (a.band(r.clone()), b.band(r.clone())) };
        simd::dispatch(
            #[inline(always)]
            || {
                for (i, y) in r.clone().enumerate() {
                    f(y, ab.row_mut(i), bb.row_mut(i));
                }
            },
        );
    });
}

fn rows1<A: Send + Sync>(a: &mut PlaneMut<A>, f: impl Fn(usize, &mut [A]) + Sync) {
    let w = a.width() * a.height();
    par::rows_mut(a, 1, w as f64 * NS_PER_PX, |mut band, r| {
        simd::dispatch(
            #[inline(always)]
            || {
                for (i, y) in r.clone().enumerate() {
                    f(y, band.row_mut(i));
                }
            },
        );
    });
}

#[inline(always)]
fn to_short(v: f32) -> i16 {
    let i = if v > -2147483649.0 && v < 2147483648.0 { unsafe { v.to_int_unchecked::<i32>() } } else { i32::MIN };
    i as i16
}

#[inline(always)]
fn restore_row(wr: &[f32], ur: &[i16], vr: &mut [i16]) {
    let mut div = [0f32; 64];
    for ((wc, uc), vc) in wr.chunks(64).zip(ur.chunks(3 * 64)).zip(vr.chunks_mut(3 * 64)) {
        for (q, &k) in div.iter_mut().zip(wc) {
            *q = k + WEIGHT_EPS;
        }
        by3(&div[..wc.len()], |r, k3| {
            for ((v, &a), &q) in vc[r.clone()].iter_mut().zip(&uc[r]).zip(k3) {
                *v = (to_short(*v as f32 / q) as i32 + a as i32).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
            }
        });
    }
}

fn same_size<A, B>(a: &Plane<A>, b: &Plane<B>) -> bool {
    a.width() == b.width() && a.height() == b.height()
}

fn same_size_mut<A, B>(a: &PlaneMut<A>, b: &Plane<B>) -> bool {
    a.width() == b.width() && a.height() == b.height()
}

export! {
    fn dai_stitch_band_feed(level: *const DaiImage, up: *const DaiImage, weight: *const DaiImage, dst_img: *const DaiImage,
                            dst_weight: *const DaiImage) {
        let (s, w) = (src::<i16>(level, 3)?, src::<f32>(weight, 1)?);
        let u = if up.is_null() { None } else { Some(src::<i16>(up, 3)?) };
        let (mut d, mut dw) = (dst::<i16>(dst_img, 3)?, dst::<f32>(dst_weight, 1)?);
        require(same_size(&s, &w) && same_size_mut(&d, &s) && same_size_mut(&dw, &s) && u.as_ref().is_none_or(|u| same_size(u, &s)))?;
        let mut ins = vec![s.byte_range(), w.byte_range()];
        ins.extend(u.as_ref().map(|u| u.byte_range()));
        no_overlap(&[d.byte_range(), dw.byte_range()], &ins)?;
        rows2(
            &mut d,
            &mut dw,
            #[inline(always)]
            |y, dr, dwr| {
                let (sr, wr) = (s.row(y), w.row(y));
                match &u {
                    Some(u) => {
                        let ur = u.row(y);
                        by3(wr, |r, k3| {
                            for (((o, &v), &q), &k) in dr[r.clone()].iter_mut().zip(&sr[r.clone()]).zip(&ur[r]).zip(k3) {
                                let lap = (v as i32 - q as i32).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
                                *o = o.wrapping_add(to_short(lap as f32 * k));
                            }
                        });
                    }
                    None => by3(wr, |r, k3| {
                        for ((o, &v), &k) in dr[r.clone()].iter_mut().zip(&sr[r]).zip(k3) {
                            *o = o.wrapping_add(to_short(v as f32 * k));
                        }
                    }),
                }
                for (ow, &k) in dwr.iter_mut().zip(wr) {
                    *ow += k;
                }
            },
        );
        Ok(())
    }

    fn dai_stitch_normalize(weight: *const DaiImage, img: *const DaiImage) {
        let w = src::<f32>(weight, 1)?;
        let mut d = dst::<i16>(img, 3)?;
        require(same_size_mut(&d, &w))?;
        no_overlap(&[d.byte_range()], &[w.byte_range()])?;
        rows1(
            &mut d,
            #[inline(always)]
            |y, dr| {
                let mut div = [0f32; 64];
                for (wc, dc) in w.row(y).chunks(64).zip(dr.chunks_mut(3 * 64)) {
                    for (q, &k) in div.iter_mut().zip(wc) {
                        *q = k + WEIGHT_EPS;
                    }
                    by3(&div[..wc.len()], |r, k3| {
                        for (v, &q) in dc[r].iter_mut().zip(k3) {
                            *v = to_short(*v as f32 / q);
                        }
                    });
                }
            },
        );
        Ok(())
    }

    fn dai_stitch_normalize_add(weight: *const DaiImage, img: *const DaiImage, up: *const DaiImage) {
        let (w, u) = (src::<f32>(weight, 1)?, src::<i16>(up, 3)?);
        let mut d = dst::<i16>(img, 3)?;
        require(same_size_mut(&d, &w) && same_size_mut(&d, &u))?;
        no_overlap(&[d.byte_range()], &[w.byte_range(), u.byte_range()])?;
        rows1(
            &mut d,
            #[inline(always)]
            |y, dr| restore_row(w.row(y), u.row(y), dr),
        );
        Ok(())
    }

    fn dai_stitch_finish_bands(img: *const DaiImage, weight: *const DaiImage, up: *const DaiImage, pano: *const DaiImage, out_mask: *const DaiImage) {
        let (s, w, u) = (src::<i16>(img, 3)?, src::<f32>(weight, 1)?, src::<i16>(up, 3)?);
        let (mut p, mut om) = (dst::<u8>(pano, 3)?, dst::<u8>(out_mask, 1)?);
        require(same_size_mut(&p, &s) && same_size_mut(&om, &s) && same_size(&w, &s) && same_size(&u, &s))?;
        no_overlap(&[p.byte_range(), om.byte_range()], &[s.byte_range(), w.byte_range(), u.byte_range()])?;
        rows2(
            &mut p,
            &mut om,
            #[inline(always)]
            |y, pr, omr| {
                let wr = w.row(y);
                for (o, &k) in omr.iter_mut().zip(wr) {
                    *o = if k > WEIGHT_EPS { 255 } else { 0 };
                }
                let mut v = [0i16; 3 * 64];
                for (c, ((pc, wc), mc)) in pr.chunks_mut(3 * 64).zip(wr.chunks(64)).zip(omr.chunks(64)).enumerate() {
                    let e = 3 * 64 * c..3 * 64 * c + pc.len();
                    let vc = &mut v[..pc.len()];
                    vc.copy_from_slice(&s.row(y)[e.clone()]);
                    restore_row(wc, &u.row(y)[e], vc);
                    by3(mc, |r, m3| {
                        for ((o, &x), &mk) in pc[r.clone()].iter_mut().zip(&vc[r]).zip(m3) {
                            *o = if mk == 0 { 0 } else { saturate_cast::<u8, i16>(x) };
                        }
                    });
                }
            },
        );
        Ok(())
    }

    fn dai_stitch_plain_feed(img: *const DaiImage, mask: *const DaiImage, dst_img: *const DaiImage, dst_mask: *const DaiImage) {
        let (s, m) = (src::<u8>(img, 3)?, src::<u8>(mask, 1)?);
        let (mut d, mut dm) = (dst::<i16>(dst_img, 3)?, dst::<u8>(dst_mask, 1)?);
        require(same_size(&s, &m) && same_size_mut(&d, &s) && same_size_mut(&dm, &s))?;
        no_overlap(&[d.byte_range(), dm.byte_range()], &[s.byte_range(), m.byte_range()])?;
        for y in 0..s.height() {
            let (sr, mr) = (s.row(y), m.row(y));
            for (x, (o, om)) in d.row_mut(y).chunks_exact_mut(3).zip(dm.row_mut(y).iter_mut()).enumerate() {
                if mr[x] != 0 {
                    for c in 0..3 {
                        o[c] = sr[x * 3 + c] as i16;
                    }
                }
                *om |= mr[x];
            }
        }
        Ok(())
    }

    fn dai_stitch_finish(img: *const DaiImage, mask: *const DaiImage, weight: *const DaiImage, pano: *const DaiImage, out_mask: *const DaiImage) {
        let s = src::<i16>(img, 3)?;
        let (mut p, mut om) = (dst::<u8>(pano, 3)?, dst::<u8>(out_mask, 1)?);
        require(same_size_mut(&p, &s) && same_size_mut(&om, &s))?;
        let (m, w) = match (mask.is_null(), weight.is_null()) {
            (false, true) => (Some(src::<u8>(mask, 1)?), None),
            (true, false) => (None, Some(src::<f32>(weight, 1)?)),
            _ => return Err(Error::Arg),
        };
        let mut ins = vec![s.byte_range()];
        if let Some(m) = &m {
            require(same_size(m, &s))?;
            ins.push(m.byte_range());
        }
        if let Some(w) = &w {
            require(same_size(w, &s))?;
            ins.push(w.byte_range());
        }
        no_overlap(&[p.byte_range(), om.byte_range()], &ins)?;
        rows2(
            &mut p,
            &mut om,
            #[inline(always)]
            |y, pr, omr| {
                match (&m, &w) {
                    (Some(m), _) => omr.copy_from_slice(m.row(y)),
                    (_, Some(w)) => {
                        for (o, &k) in omr.iter_mut().zip(w.row(y)) {
                            *o = if k > WEIGHT_EPS { 255 } else { 0 };
                        }
                    }
                    _ => unreachable!(),
                }
                let sr = s.row(y);
                by3(omr, |r, m3| {
                    for ((o, &v), &mk) in pr[r.clone()].iter_mut().zip(&sr[r]).zip(m3) {
                        *o = if mk == 0 { 0 } else { saturate_cast::<u8, i16>(v) };
                    }
                });
            },
        );
        Ok(())
    }

    fn dai_stitch_widen(img: *const DaiImage, out: *const DaiImage) {
        let s = src::<u8>(img, 3)?;
        let mut d = dst::<i16>(out, 3)?;
        require(same_size_mut(&d, &s))?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        rows1(
            &mut d,
            #[inline(always)]
            |y, dr| {
                for (o, &v) in dr.iter_mut().zip(s.row(y)) {
                    *o = v as i16;
                }
            },
        );
        Ok(())
    }
}
