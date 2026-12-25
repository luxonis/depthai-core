// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::plan::{PlanRef, Rows};
use crate::num::saturate_cast;
use crate::plane::Plane;
use crate::simd;

#[allow(clippy::too_many_arguments, reason = "one call per element type")]
#[inline(always)]
fn edge_mean<T: Copy, A: Copy>(
    s: &Plane<T>,
    sy0: usize,
    sx0: usize,
    kx: usize,
    ky: usize,
    cn: usize,
    zero: A,
    acc: impl Fn(A, T) -> A,
    f: impl Fn(A) -> f32,
) -> f32 {
    let (mut sum, mut count) = (zero, 0u32);
    let w = s.width() * cn;
    for sy in sy0..(sy0 + ky).min(s.height()) {
        let row = s.row(sy);
        for sx in (sx0..sx0 + kx * cn).step_by(cn).take_while(|&x| x < w) {
            sum = acc(sum, row[sx]);
            count += 1;
        }
    }
    f(sum) / count as f32
}

#[inline(always)]
fn block_row(dy: usize, k: usize, kx: usize, s_w: usize, s_h: usize, cn: usize) -> (usize, usize) {
    let sy0 = dy * k;
    (sy0, if sy0 + k <= s_h { (s_w / kx) * cn } else { 0 })
}

pub(super) fn band_fast_u8(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    match p.channels() {
        1 => fast_u8_cn::<1>(p, s, out, r),
        2 => fast_u8_cn::<2>(p, s, out, r),
        3 => fast_u8_cn::<3>(p, s, out, r),
        _ => unreachable!("the plan checks the channel count"),
    }
}

fn fast_u8_cn<const CN: usize>(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    let (kx, ky) = (p.p[0] as usize, p.p[1] as usize);
    let scale = 1.0f32 / (kx * ky) as f32;
    let fast = kx == 2 && ky == 2;
    let mut col = vec![0i32; (s.width() / kx) * kx * CN];
    for (j, dy) in r.enumerate() {
        let o = out.row(j);
        let (sy0, w) = block_row(dy, ky, kx, s.width(), s.height(), CN);
        if w > 0 && fast {
            let (a, b) = (s.row(sy0), s.row(sy0 + 1));
            #[cfg(target_arch = "aarch64")]
            let done = neon::mean2x2::<CN>(a, b, &mut o[..w]);
            #[cfg(not(target_arch = "aarch64"))]
            let done = 0;
            simd::dispatch(
                #[inline(always)]
                || mean2x2::<u8, CN>(&a[2 * done..], &b[2 * done..], &mut o[done..w]),
            );
        } else if w > 0 {
            simd::dispatch(
                #[inline(always)]
                || {
                    let n = col.len();
                    col.iter_mut().zip(&s.row(sy0)[..n]).for_each(|(c, &v)| *c = v as i32);
                    for sy in sy0 + 1..sy0 + ky {
                        col.iter_mut().zip(&s.row(sy)[..n]).for_each(|(c, &v)| *c += v as i32);
                    }
                },
            );
            for (blk, px) in o[..w].chunks_exact_mut(CN).zip(col.chunks_exact(kx * CN)) {
                for c in 0..CN {
                    let sum: i32 = (0..kx).map(|k| px[k * CN + c]).sum();
                    blk[c] = saturate_cast::<u8, f32>(sum as f32 * scale);
                }
            }
        }
        for (e, v) in o.iter_mut().enumerate().skip(w) {
            let x0 = kx * e - (kx - 1) * (e % CN);
            *v = saturate_cast::<u8, f32>(edge_mean(s, sy0, x0, kx, ky, CN, 0i32, |a, v| a + v as i32, |a| a as f32));
        }
    }
}

#[inline(always)]
fn mean2x2<T: Copy + Into<u32> + TryFrom<u32>, const CN: usize>(a: &[T], b: &[T], out: &mut [T]) {
    let blocks = a.chunks_exact(2 * CN).zip(b.chunks_exact(2 * CN));
    for (o, (a, b)) in out.chunks_exact_mut(CN).zip(blocks) {
        for c in 0..CN {
            let s = a[c].into() + a[c + CN].into() + b[c].into() + b[c + CN].into();
            let half = if CN == 2 { 1 + ((s >> 2) & 1) } else { 2 };
            o[c] = T::try_from((s + half) >> 2).ok().expect("the mean of 4 values fits");
        }
    }
}

pub(super) fn band_fast2_u16(s: &Plane<u16>, out: &mut impl Rows<u16>, r: Range<usize>) {
    for (j, dy) in r.enumerate() {
        let o = out.row(j);
        let (sy0, w) = block_row(dy, 2, 2, s.width(), s.height(), 1);
        if w > 0 {
            let (a, b) = (s.row(sy0), s.row(sy0 + 1));
            simd::dispatch(
                #[inline(always)]
                || mean2x2::<u16, 1>(a, b, &mut o[..w]),
            );
        }
        for (e, v) in o.iter_mut().enumerate().skip(w) {
            let m = edge_mean(s, sy0, 2 * e, 2, 2, 1, 0f32, |a, v| a + v as f32, |a| a);
            *v = saturate_cast::<u16, f32>(m);
        }
    }
}

pub(super) fn band_fast2_f32(s: &Plane<f32>, out: &mut impl Rows<f32>, r: Range<usize>) {
    for (j, dy) in r.enumerate() {
        let o = out.row(j);
        let (sy0, w) = block_row(dy, 2, 2, s.width(), s.height(), 1);
        if w > 0 {
            let (a, b) = (s.row(sy0), s.row(sy0 + 1));
            simd::dispatch(
                #[inline(always)]
                || {
                    for (x, v) in o[..w].iter_mut().enumerate() {
                        *v = (0.0 + (((a[2 * x] + a[2 * x + 1]) + b[2 * x]) + b[2 * x + 1])) * 0.25;
                    }
                },
            );
        }
        for (e, v) in o.iter_mut().enumerate().skip(w) {
            *v = edge_mean(s, sy0, 2 * e, 2, 2, 1, 0f32, |a, v| a + v, |a| a);
        }
    }
}

#[derive(Clone, Copy)]
struct Entry {
    si: usize,
    di: usize,
    alpha: f32,
}

fn entries(t: &[u32], n: usize) -> Vec<Entry> {
    t[..3 * n].chunks_exact(3).map(|e| Entry { si: e[0] as usize, di: e[1] as usize, alpha: f32::from_bits(e[2]) }).collect()
}

pub(super) fn band_u8(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    let (sw, sh, cn) = (p.sw, p.sh, p.channels());
    let (xt, rest) = p.t.split_at(6 * sw);
    let (yt, tabofs) = rest.split_at(6 * sh);
    let (xtab, ytab) = (entries(xt, p.p[0] as usize), entries(yt, p.p[1] as usize));
    let runs = runs(&xtab);
    let n = p.dw * cn;
    let (mut buf, mut sum) = (vec![0f32; n], vec![0f32; n]);
    let mut have = usize::MAX;
    for (j, dy) in r.enumerate() {
        for (k, y) in ytab[tabofs[dy] as usize..tabofs[dy + 1] as usize].iter().enumerate() {
            if have != y.si {
                hline_area(s.row(y.si), &xtab, &runs, cn, &mut buf);
                have = y.si;
            }
            let beta = y.alpha;
            simd::dispatch(
                #[inline(always)]
                || {
                    if k == 0 {
                        sum.iter_mut().zip(&buf).for_each(|(s, &b)| *s = beta * b);
                    } else {
                        sum.iter_mut().zip(&buf).for_each(|(s, &b)| *s += beta * b);
                    }
                },
            );
        }
        simd::dispatch(
            #[inline(always)]
            || out.row(j).iter_mut().zip(&sum).for_each(|(o, &v)| *o = saturate_cast::<u8, f32>(v)),
        );
    }
}

fn runs(xtab: &[Entry]) -> Vec<(usize, usize, usize)> {
    let mut out: Vec<(usize, usize, usize)> = Vec::new();
    for (k, e) in xtab.iter().enumerate() {
        match out.last_mut() {
            Some(r) if r.0 == e.di => r.2 = k + 1,
            _ => out.push((e.di, k, k + 1)),
        }
    }
    out
}

#[inline(always)]
fn hline_area(s: &[u8], xtab: &[Entry], runs: &[(usize, usize, usize)], cn: usize, buf: &mut [f32]) {
    match cn {
        1 => hline_area_cn::<1>(s, xtab, runs, buf),
        2 => hline_area_cn::<2>(s, xtab, runs, buf),
        _ => hline_area_cn::<3>(s, xtab, runs, buf),
    }
}

#[inline(always)]
fn hline_area_cn<const CN: usize>(s: &[u8], xtab: &[Entry], runs: &[(usize, usize, usize)], buf: &mut [f32]) {
    super::hgather::prefetch(s);
    let sp = s.as_ptr();
    for &(di, a, b) in runs {
        let mut acc = [0f32; CN];
        for e in &xtab[a..b] {
            for (c, v) in acc.iter_mut().enumerate() {
                *v += unsafe { *sp.add(e.si + c) } as f32 * e.alpha;
            }
        }
        buf[di..di + CN].copy_from_slice(&acc);
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use std::arch::aarch64::*;

    pub fn mean2x2<const CN: usize>(a: &[u8], b: &[u8], out: &mut [u8]) -> usize {
        let px = out.len() / CN;
        assert!(a.len() >= 2 * px * CN && b.len() >= 2 * px * CN);
        let mut x = 0;
        while x + 8 <= px {
            unsafe {
                let (pa, pb, po) = (a.as_ptr().add(2 * x * CN), b.as_ptr().add(2 * x * CN), out.as_mut_ptr().add(x * CN));
                let m = |p: uint8x16_t, q: uint8x16_t| {
                    let s = vaddq_u16(vpaddlq_u8(p), vpaddlq_u8(q));
                    if CN == 2 {
                        let one = vdupq_n_u16(1);
                        vshrn_n_u16::<2>(vaddq_u16(s, vaddq_u16(one, vandq_u16(vshrq_n_u16::<2>(s), one))))
                    } else {
                        vrshrn_n_u16::<2>(s)
                    }
                };
                if CN == 1 {
                    vst1_u8(po, m(vld1q_u8(pa), vld1q_u8(pb)));
                } else if CN == 2 {
                    let (s, t) = (vld2q_u8(pa), vld2q_u8(pb));
                    vst2_u8(po, uint8x8x2_t(m(s.0, t.0), m(s.1, t.1)));
                } else {
                    let (s, t) = (vld3q_u8(pa), vld3q_u8(pb));
                    vst3_u8(po, uint8x8x3_t(m(s.0, t.0), m(s.1, t.1), m(s.2, t.2)));
                }
            }
            x += 8;
        }
        x * CN
    }
}
