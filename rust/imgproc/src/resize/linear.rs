// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::hgather::{Gather, GatherU16};
use super::plan::{PlanRef, Rows};
use crate::abi::{Elem, Pixel};
use crate::num::round_even_f32;
use crate::plane::Plane;
use crate::simd;

pub(super) const COEF_BITS: u32 = 11;
pub(super) const COEF_SCALE: i32 = 1 << COEF_BITS;

pub(super) struct Rows2<W> {
    b: [Vec<W>; 2],
    have: [usize; 2],
}

impl<W: Copy + Default> Rows2<W> {
    pub fn new(n: usize) -> Self {
        Rows2 { b: [vec![W::default(); n], vec![W::default(); n]], have: [usize::MAX; 2] }
    }

    #[inline(always)]
    pub fn get(&mut self, r0: usize, r1: usize, mut h: impl FnMut(usize, &mut [W])) -> (&[W], &[W]) {
        if self.have[1] == r0 {
            self.b.swap(0, 1);
            self.have.swap(0, 1);
        }
        if self.have[0] != r0 {
            h(r0, &mut self.b[0]);
            self.have[0] = r0;
        }
        if self.have[1] != r1 {
            h(r1, &mut self.b[1]);
            self.have[1] = r1;
        }
        (&self.b[0], &self.b[1])
    }
}

struct Tabs<'a> {
    xofs: &'a [u32],
    alpha: &'a [u32],
    y0: &'a [u32],
    y1: &'a [u32],
    beta: &'a [u32],
    xmax: usize,
    sw: usize,
}

fn tabs<'a>(p: &PlanRef<'a>, n: usize) -> Tabs<'a> {
    let (t, dw, dh) = (p.t, p.dw, p.dh);
    let (xofs, t) = t.split_at(dw);
    let (alpha, t) = t.split_at(n * dw);
    let (y0, t) = t.split_at(dh);
    let (y1, beta) = t.split_at(dh);
    Tabs { xofs, alpha, y0, y1, beta, xmax: p.p[0] as usize, sw: p.sw }
}

pub(super) fn band_fixed(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    match p.channels() {
        1 => fixed_cn::<1>(p, s, out, r),
        2 => fixed_cn::<2>(p, s, out, r),
        3 => fixed_cn::<3>(p, s, out, r),
        _ => unreachable!("the plan checks the channel count"),
    }
}

fn fixed_cn<const CN: usize>(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    let t = tabs(p, 1);
    let g = Gather::new::<CN>(t.xmax, p.sw * CN, |x| t.xofs[x], |x| t.alpha[x]);
    let mut rows = Rows2::<i16>::new(p.dw * CN);
    for (j, dy) in r.enumerate() {
        let (h0, h1) = rows.get(t.y0[dy] as usize, t.y1[dy] as usize, |y, buf| {
            simd::dispatch(
                #[inline(always)]
                || hline_fixed::<CN>(s.row(y), &t, &g, buf),
            )
        });
        let b = t.beta[dy];
        simd::dispatch(
            #[inline(always)]
            || vline_fixed(h0, h1, b as i16, (b >> 16) as i16, out.row(j)),
        );
    }
}

#[inline(always)]
fn hline_fixed<const CN: usize>(s: &[u8], t: &Tabs, g: &Gather, out: &mut [i16]) {
    let n = out.len() / CN;
    assert!(s.len() == t.sw * CN && t.xofs.len() >= n && t.alpha.len() >= n);
    let done = g.run::<CN, 4>(s, unsafe { std::slice::from_raw_parts_mut(out.as_mut_ptr() as *mut u16, out.len()) });
    let (inside, right) = out.split_at_mut(t.xmax * CN);
    for (i, o) in inside[done..].iter_mut().enumerate() {
        let (x, c) = ((done + i) / CN, (done + i) % CN);
        let (p0, p1, a) = unsafe {
            let px = s.as_ptr().add(*t.xofs.get_unchecked(x) as usize * CN + c);
            (*px as i32, *px.add(CN) as i32, *t.alpha.get_unchecked(x))
        };
        *o = ((p0 * (a as i16 as i32) + p1 * ((a >> 16) as i16 as i32)) >> 4) as i16;
    }
    for (o, &sx) in right.chunks_exact_mut(CN).zip(&t.xofs[t.xmax..]) {
        for (c, v) in o.iter_mut().enumerate() {
            *v = ((s[sx as usize * CN + c] as i32 * COEF_SCALE) >> 4) as i16;
        }
    }
}

#[inline(always)]
fn vline_fixed(h0: &[i16], h1: &[i16], b0: i16, b1: i16, out: &mut [u8]) {
    #[cfg(target_arch = "aarch64")]
    let done = vline_fixed_neon(h0, h1, b0, b1, out);
    #[cfg(not(target_arch = "aarch64"))]
    let done = 0;
    let hi = |b: i16, h: i16| ((b as i32 * h as i32) >> 16) as i16;
    for ((o, &a), &b) in out[done..].iter_mut().zip(&h0[done..]).zip(&h1[done..]) {
        *o = (hi(b0, a).wrapping_add(hi(b1, b)).wrapping_add(2) >> 2) as u8;
    }
}

#[cfg(target_arch = "aarch64")]
fn vline_fixed_neon(h0: &[i16], h1: &[i16], b0: i16, b1: i16, out: &mut [u8]) -> usize {
    use std::arch::aarch64::*;
    let n = out.len().min(h0.len()).min(h1.len());
    let mut x = 0;
    while x + 16 <= n {
        unsafe {
            let hi = |h: &[i16], b: i16, k: usize| vshrq_n_s16::<1>(vqdmulhq_n_s16(vld1q_s16(h.as_ptr().add(x + k)), b));
            let v = |k: usize| vrshrn_n_s16::<2>(vaddq_s16(hi(h0, b0, k), hi(h1, b1, k)));
            vst1q_u8(out.as_mut_ptr().add(x), vreinterpretq_u8_s8(vcombine_s8(v(0), v(8))));
        }
        x += 16;
    }
    x
}

pub(super) trait FloatPx: Pixel {
    fn to_f(self) -> f32;
    fn from_f(v: f32) -> Self;
    fn gather(_g: &GatherU16, _s: &[Self], _out: &mut [f32]) -> usize {
        0
    }
    #[inline(always)]
    fn vline_simd(_h0: &[f32], _h1: &[f32], _b0: f32, _b1: f32, _out: &mut [Self]) -> usize {
        0
    }
}

impl FloatPx for u16 {
    #[inline(always)]
    fn to_f(self) -> f32 {
        self as f32
    }
    #[inline(always)]
    fn from_f(v: f32) -> u16 {
        round_even_f32(v) as u16
    }
    #[inline(always)]
    fn gather(g: &GatherU16, s: &[u16], out: &mut [f32]) -> usize {
        g.run(s, out)
    }
    #[cfg(target_arch = "aarch64")]
    #[inline(always)]
    fn vline_simd(h0: &[f32], h1: &[f32], b0: f32, b1: f32, out: &mut [u16]) -> usize {
        vline_u16_neon(h0, h1, b0, b1, out)
    }
}

impl FloatPx for f32 {
    #[inline(always)]
    fn to_f(self) -> f32 {
        self
    }
    #[inline(always)]
    fn from_f(v: f32) -> f32 {
        v
    }
}

pub(super) fn band_float<T: FloatPx>(p: &PlanRef, s: &Plane<T>, out: &mut impl Rows<T>, r: Range<usize>) {
    rows_float(p, s, r, |j, h0, h1, b0, b1| {
        simd::dispatch(
            #[inline(always)]
            || vline_float(h0, h1, b0, b1, out.row(j)),
        )
    });
}

pub(super) fn rows_float<T: FloatPx>(p: &PlanRef, s: &Plane<T>, r: Range<usize>, mut f: impl FnMut(usize, &[f32], &[f32], f32, f32)) {
    let t = tabs(p, 2);
    let g = (T::ELEM == Elem::U16).then(|| GatherU16::new(t.xofs, t.alpha, t.xmax, p.sw));
    let mut rows = Rows2::<f32>::new(p.dw);
    for (j, dy) in r.enumerate() {
        let (h0, h1) = rows.get(t.y0[dy] as usize, t.y1[dy] as usize, |y, buf| {
            simd::dispatch(
                #[inline(always)]
                || hline_float(s.row(y), &t, g.as_ref(), buf),
            )
        });
        let (b0, b1) = (f32::from_bits(t.beta[2 * dy]), f32::from_bits(t.beta[2 * dy + 1]));
        f(j, h0, h1, b0, b1);
    }
}

#[inline(always)]
fn hline_float<T: FloatPx>(s: &[T], t: &Tabs, g: Option<&GatherU16>, out: &mut [f32]) {
    let n = out.len();
    assert!(s.len() == t.sw && t.xofs.len() >= n && t.alpha.len() >= 2 * n);
    let (inner, edge) = out.split_at_mut(t.xmax);
    let done = match g {
        Some(g) => T::gather(g, s, inner),
        None => {
            super::hgather::prefetch(s);
            0
        }
    };
    for (dx, o) in inner.iter_mut().enumerate().skip(done) {
        let (s0, s1, a0, a1) = unsafe {
            let sx = *t.xofs.get_unchecked(dx) as usize;
            (*s.get_unchecked(sx), *s.get_unchecked(sx + 1), *t.alpha.get_unchecked(2 * dx), *t.alpha.get_unchecked(2 * dx + 1))
        };
        *o = s0.to_f() * f32::from_bits(a0) + s1.to_f() * f32::from_bits(a1);
    }
    for (o, &sx) in edge.iter_mut().zip(&t.xofs[t.xmax..]) {
        *o = s[sx as usize].to_f();
    }
}

#[inline(always)]
fn vline_float<T: FloatPx>(h0: &[f32], h1: &[f32], b0: f32, b1: f32, out: &mut [T]) {
    let done = T::vline_simd(h0, h1, b0, b1, out);
    for ((o, &a), &b) in out.iter_mut().zip(h0).zip(h1).skip(done) {
        *o = T::from_f(a * b0 + b * b1);
    }
}

#[cfg(target_arch = "aarch64")]
fn vline_u16_neon(h0: &[f32], h1: &[f32], b0: f32, b1: f32, out: &mut [u16]) -> usize {
    use std::arch::aarch64::*;
    let n = out.len().min(h0.len()).min(h1.len());
    let mut x = 0;
    while x + 8 <= n {
        unsafe {
            let v = |k: usize| {
                let (a, b) = (vld1q_f32(h0.as_ptr().add(x + k)), vld1q_f32(h1.as_ptr().add(x + k)));
                vqmovn_u32(vcvtnq_u32_f32(vaddq_f32(vmulq_n_f32(a, b0), vmulq_n_f32(b, b1))))
            };
            vst1q_u16(out.as_mut_ptr().add(x), vcombine_u16(v(0), v(4)));
        }
        x += 8;
    }
    x
}
