// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use super::coords::{row_term, Warp, SHIFT};
use crate::border::{self, Border};
use crate::interp::{bilinear, INTER_BITS};
use crate::num::saturate_cast;
use crate::plane::PlaneMut;
use crate::remap::{cast_u8, BorderSpec, Source};
use crate::resize::hgather::Gather;
use crate::simd;
use std::ops::Range;

pub fn is_separable(w: &Warp) -> bool {
    matches!(w, Warp::Affine(m, _, _) if m[1] == 0.0 && m[3] == 0.0)
}

struct Columns {
    sx: Vec<i32>,
    fx: Vec<u16>,
    inside: Vec<Range<usize>>,
}

fn gathers<const CN: usize>(c: &Columns, sw: usize) -> Vec<Gather> {
    c.inside
        .iter()
        .map(|r| Gather::new::<CN>(r.len(), sw * CN, |i| c.sx[r.start + i] as u32, |i| (32 - c.fx[r.start + i] as u32) | (c.fx[r.start + i] as u32) << 16))
        .collect()
}

#[inline(always)]
fn coord(base: i32, delta: i32) -> (i32, u16) {
    let v = base.wrapping_add(delta) >> SHIFT;
    (saturate_cast::<i16, _>(v >> INTER_BITS) as i32, (v & 31) as u16)
}

fn columns(m: &[f64; 6], ad: &[i32], sw: usize) -> Columns {
    let ox = row_term(m, 1, 0);
    let (sx, fx): (Vec<i32>, Vec<u16>) = ad.iter().map(|&d| coord(ox, d)).unzip();
    let last = sw as i32 - 1;
    let mut inside = Vec::new();
    let mut start = None;
    for (x, &s) in sx.iter().enumerate() {
        match ((0..last).contains(&s), start) {
            (true, None) => start = Some(x),
            (false, Some(a)) => {
                inside.push(a..x);
                start = None;
            }
            _ => {}
        }
    }
    if let Some(a) = start {
        inside.push(a..sx.len());
    }
    Columns { sx, fx, inside }
}

fn row_of(m: &[f64; 6], y: usize) -> (i32, u16) {
    coord(row_term(m, 4, y), 0)
}

#[inline(always)]
fn hline<const CN: usize>(src: &[u8], c: &Columns, g: &[Gather], h: &mut [u16]) {
    for (r, g) in c.inside.iter().zip(g) {
        let done = g.run::<CN, 0>(src, &mut h[r.start * CN..r.end * CN]);
        for x in r.start + done / CN..r.end {
            let (o, f) = (c.sx[x] as usize * CN, c.fx[x]);
            for k in 0..CN {
                h[x * CN + k] = (32 - f) * src[o + k] as u16 + f * src[o + CN + k] as u16;
            }
        }
    }
}

#[inline(always)]
fn vline(h0: &[u16], h1: &[u16], fy: u16, out: &mut [u8]) {
    let (a, b) = (32 - fy as u32, fy as u32);
    for ((o, &p), &q) in out.iter_mut().zip(h0).zip(h1) {
        *o = ((a * p as u32 + b * q as u32 + 512) >> 10) as u8;
    }
}

fn border_columns(c: &Columns, sw: usize) -> Vec<[i32; 2]> {
    let w = sw as i32;
    c.sx.iter().map(|&s| [border::interpolate(s, w, Border::Constant), border::interpolate(s + 1, w, Border::Constant)]).collect()
}

#[allow(clippy::too_many_arguments, reason = "one border run of a row")]
#[inline(always)]
fn edge<const CN: usize>(s: &Source<u8>, b: &BorderSpec<u8>, c: &Columns, taps: &[[i32; 2]], rows: [i32; 2], fy: u16, cols: Range<usize>, out: &mut [u8]) {
    let at = |x: i32, y: i32, k: usize| if x < 0 || y < 0 { b.value[k] } else { s.data[y as usize * s.stride + x as usize * CN + k] };
    let value: [u8; CN] = b.value[..CN].try_into().unwrap();
    let constant = |t: [i32; 2]| t[0] < 0 && t[1] < 0;
    if constant(rows) {
        out[cols.start * CN..cols.end * CN].chunks_exact_mut(CN).for_each(|o| o.copy_from_slice(&value));
        return;
    }
    let tab = &bilinear().i;
    for x in cols {
        let t = taps[x];
        let o: &mut [u8; CN] = (&mut out[x * CN..(x + 1) * CN]).try_into().unwrap();
        *o = if constant(t) {
            value
        } else {
            let w = tab[(fy as usize) << INTER_BITS | c.fx[x] as usize].map(|v| v as i32);
            std::array::from_fn(|k| {
                let v = [at(t[0], rows[0], k), at(t[1], rows[0], k), at(t[0], rows[1], k), at(t[1], rows[1], k)].map(|v| v as i32);
                cast_u8(v[0] * w[0] + v[1] * w[1] + v[2] * w[2] + v[3] * w[3])
            })
        };
    }
}

fn outside(c: &Columns, n: usize) -> Vec<Range<usize>> {
    let mut out = Vec::new();
    let mut at = 0;
    for r in &c.inside {
        out.push(at..r.start);
        at = r.end;
    }
    out.push(at..n);
    out
}

type RowBuf = (Vec<u16>, i32);

pub struct PlaneJob<'a, 'b> {
    pub src: &'b Source<'a, u8>,
    pub dst: PlaneMut<'a, u8>,
    pub border: &'b BorderSpec<u8>,
}

pub fn run_rows(warp: &Warp, cn: usize, rows: Range<usize>, planes: &mut [PlaneJob]) {
    let Warp::Affine(m, ad, _) = warp else { return };
    let (sw, sh) = (planes[0].src.width, planes[0].src.height);
    let c = columns(m, ad, sw);
    let rest = outside(&c, ad.len());
    let taps = border_columns(&c, sw);
    let all = 0..ad.len();
    let g = match cn {
        1 => gathers::<1>(&c, sw),
        2 => gathers::<2>(&c, sw),
        _ => gathers::<3>(&c, sw),
    };
    let n = ad.len() * cn;
    let mut bufs: Vec<[RowBuf; 2]> = planes.iter().map(|_| [(vec![0u16; n], -1), (vec![0u16; n], -1)]).collect();
    for (j, y) in rows.enumerate() {
        let (sy, fy) = row_of(m, y);
        let ry = [border::interpolate(sy, sh as i32, Border::Constant), border::interpolate(sy + 1, sh as i32, Border::Constant)];
        let inside_row = (0..sh as i32 - 1).contains(&sy);
        for (p, buf) in planes.iter_mut().zip(bufs.iter_mut()) {
            let out = p.dst.row_mut(j);
            let edges = if inside_row { &rest[..] } else { std::slice::from_ref(&all) };
            for r in edges {
                match cn {
                    1 => edge::<1>(p.src, p.border, &c, &taps, ry, fy, r.clone(), out),
                    2 => edge::<2>(p.src, p.border, &c, &taps, ry, fy, r.clone(), out),
                    _ => edge::<3>(p.src, p.border, &c, &taps, ry, fy, r.clone(), out),
                }
            }
            if !inside_row {
                continue;
            }
            let [h0, h1] = buf;
            if h1.1 == sy || h0.1 == sy + 1 {
                std::mem::swap(h0, h1);
            }
            for (h, want) in [(&mut *h0, sy), (&mut *h1, sy + 1)] {
                if h.1 != want {
                    let at = want as usize * p.src.stride;
                    let srow = &p.src.data[at..at + sw * cn];
                    match cn {
                        1 => hline::<1>(srow, &c, &g, &mut h.0),
                        2 => hline::<2>(srow, &c, &g, &mut h.0),
                        _ => hline::<3>(srow, &c, &g, &mut h.0),
                    }
                    h.1 = want;
                }
            }
            for r in &c.inside {
                let e = r.start * cn..r.end * cn;
                simd::dispatch(
                    #[inline(always)]
                    || vline(&h0.0[e.clone()], &h1.0[e.clone()], fy, &mut out[e]),
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_column_ignores_fx() {
        let tab = &bilinear().i;
        let px = |e: &[i16; 4], a: i32, b: i32| cast_u8(a * e[0] as i32 + a * e[1] as i32 + b * e[2] as i32 + b * e[3] as i32);
        let sums = |e: &[i16; 4]| (e[0] as i32 + e[1] as i32, e[2] as i32 + e[3] as i32);
        for fy in 0..32usize {
            for fx in 0..32usize {
                let (e, r) = (&tab[fy << INTER_BITS | fx], &tab[fy << INTER_BITS | 1]);
                if (fy, fx) != (0, 0) {
                    assert_eq!(sums(e), sums(r), "fy {fy} fx {fx}");
                    continue;
                }
                for a in 0..256 {
                    for b in 0..256 {
                        assert_eq!(px(e, a, b), px(r, a, b), "entry 0 ([32767, 0, 0, 1]), a {a} b {b}");
                    }
                }
            }
        }
    }
}
