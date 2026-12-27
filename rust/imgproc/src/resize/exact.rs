// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, modules/imgproc/src/fixedpoint.inl.hpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::hgather::Gather;
use super::linear::Rows2;
use super::plan::{PlanRef, Rows};
use crate::plane::Plane;
use crate::simd;

pub(super) fn band(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    match p.channels() {
        1 => band_cn::<1>(p, s, out, r),
        3 => band_cn::<3>(p, s, out, r),
        _ => unreachable!("the plan checks the channel count"),
    }
}

struct Axis<'a> {
    ofs: &'a [u32],
    coef: &'a [u32],
    lo: usize,
    hi: usize,
}

fn axes<'a>(p: &PlanRef<'a>) -> (Axis<'a>, Axis<'a>) {
    let (t, dw, dh) = (p.t, p.dw, p.dh);
    let x = Axis { ofs: &t[..dw], coef: &t[dw..2 * dw], lo: p.p[0] as usize, hi: p.p[1] as usize };
    let y = Axis { ofs: &t[2 * dw..2 * dw + dh], coef: &t[2 * dw + dh..], lo: p.p[2] as usize, hi: p.p[3] as usize };
    (x, y)
}

fn band_cn<const CN: usize>(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    let (x, y) = axes(p);
    let g = Gather::new::<CN>(x.hi - x.lo, p.sw * CN, |i| x.ofs[x.lo + i], |i| x.coef[x.lo + i]);
    let mut rows = Rows2::<u16>::new(p.dw * CN);
    for (j, dy) in r.enumerate() {
        let o = out.row(j);
        let h = |row: usize, buf: &mut [u16]| {
            simd::dispatch(
                #[inline(always)]
                || hline::<CN>(s.row(row), &x, &g, buf),
            )
        };
        if dy < y.lo || dy >= y.hi {
            let sy = if dy < y.lo { 0 } else { s.height() - 1 };
            let h0 = rows.get(sy, sy, h).0;
            simd::dispatch(
                #[inline(always)]
                || vset(h0, o),
            );
        } else {
            let sy = y.ofs[dy] as usize;
            let c = y.coef[dy];
            let (h0, h1) = rows.get(sy, sy + 1, h);
            simd::dispatch(
                #[inline(always)]
                || vline(h0, h1, c & 0xFFFF, c >> 16, o),
            );
        }
    }
}

#[inline(always)]
fn hline<const CN: usize>(s: &[u8], x: &Axis, g: &Gather, out: &mut [u16]) {
    let (lo, hi) = (x.lo, x.hi);
    let first: [u8; CN] = s[..CN].try_into().unwrap();
    let last: [u8; CN] = s[s.len() - CN..].try_into().unwrap();
    for o in out[..lo * CN].chunks_exact_mut(CN) {
        for c in 0..CN {
            o[c] = (first[c] as u16) << 8;
        }
    }
    let mid = &mut out[lo * CN..hi * CN];
    let done = g.run::<CN, 0>(s, mid);
    for (e, o) in mid.iter_mut().enumerate().skip(done) {
        let (i, c) = (lo + e / CN, e % CN);
        let (ofs, cf) = (x.ofs[i] as usize * CN + c, x.coef[i]);
        *o = ((cf & 0xFFFF) * s[ofs] as u32 + (cf >> 16) * s[ofs + CN] as u32) as u16;
    }
    for o in out[hi * CN..].chunks_exact_mut(CN) {
        for c in 0..CN {
            o[c] = (last[c] as u16) << 8;
        }
    }
}

#[inline(always)]
fn vset(h: &[u16], out: &mut [u8]) {
    for (o, &v) in out.iter_mut().zip(h) {
        *o = ((v as u32 + 128) >> 8) as u8;
    }
}

#[inline(always)]
fn vline(h0: &[u16], h1: &[u16], c0: u32, c1: u32, out: &mut [u8]) {
    for ((o, &a), &b) in out.iter_mut().zip(h0).zip(h1) {
        let v = (a as u32).wrapping_mul(c0).wrapping_add((b as u32).wrapping_mul(c1));
        *o = (v.wrapping_add(1 << 15) >> 16) as u8;
    }
}
