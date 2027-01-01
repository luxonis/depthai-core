use super::coords::{affine_inverse, perspective_block, perspective_inverse, Warp, SEG};
use super::separable;
use crate::abi::{array, channels, dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Result};
use crate::border::Border;
use crate::par;
use crate::plane::PlaneMut;
use crate::remap::{linear_row_f, linear_row_u8, read_value, BorderSpec, Source};
use std::ops::Range;

const MAX_PLANES: usize = 4;
const MAX_SIDE: usize = i16::MAX as usize - 1;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 2.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 3.5;
const CN_FACTOR: [f64; 3] = [1.0, 1.2, 1.5];
const SEPARABLE_FACTOR: f64 = 0.3;

enum Planes<'a> {
    U8(usize, Vec<PlaneU8<'a>>),
    U16(Vec<PlaneU16<'a>>),
}
type PlaneU8<'a> = (Source<'a, u8>, PlaneMut<'a, u8>, BorderSpec<u8>);
type PlaneU16<'a> = (Source<'a, u16>, PlaneMut<'a, u16>, BorderSpec<f32>);

fn value_at(values: *const f64, i: usize) -> *const f64 {
    if values.is_null() {
        values
    } else {
        values.wrapping_add(4 * i)
    }
}

fn planes<'a>(srcs: *const DaiImage, dsts: *const DaiImage, count: i32, values: *const f64) -> Result<Planes<'a>> {
    if !(1..=MAX_PLANES as i32).contains(&count) {
        return Err(Error::Arg);
    }
    let at = |p: *const DaiImage, i: usize| unsafe { p.add(i) };
    let (e, cn) = (elem(srcs)?, channels(srcs)?);
    let mut ranges = (Vec::new(), Vec::new());
    let out = match (e, cn) {
        (Elem::U8, 1..=3) => {
            let mut v = Vec::new();
            for i in 0..count as usize {
                let (s, d) = (src::<u8>(at(srcs, i), cn)?, dst::<u8>(at(dsts, i), cn)?);
                ranges.0.push(d.byte_range());
                ranges.1.push(s.byte_range());
                v.push((Source::new(&s)?, d, BorderSpec { kind: Border::Constant, value: read_value(value_at(values, i))? }));
            }
            Planes::U8(cn, v)
        }
        (Elem::U16, 1) => {
            let mut v = Vec::new();
            for i in 0..count as usize {
                let (s, d) = (src::<u16>(at(srcs, i), 1)?, dst::<u16>(at(dsts, i), 1)?);
                ranges.0.push(d.byte_range());
                ranges.1.push(s.byte_range());
                let value = read_value::<u16>(value_at(values, i))?.map(f32::from);
                v.push((Source::new(&s)?, d, BorderSpec { kind: Border::Constant, value }));
            }
            Planes::U16(v)
        }
        _ => return Err(Error::Type),
    };
    no_overlap(&ranges.0, &ranges.1)?;
    Ok(out)
}

fn sizes(p: &Planes) -> Result<((usize, usize), (usize, usize))> {
    let all: Vec<_> = match p {
        Planes::U8(_, v) => v.iter().map(|(s, d, _)| ((s.width, s.height), (d.width(), d.height()))).collect(),
        Planes::U16(v) => v.iter().map(|(s, d, _)| ((s.width, s.height), (d.width(), d.height()))).collect(),
    };
    let first = all[0];
    require(all.iter().all(|x| *x == first))?;
    let ((sw, sh), (dw, dh)) = first;
    if sw.max(sh).max(dw).max(dh) > MAX_SIDE {
        return Err(Error::Size);
    }
    Ok(first)
}

type Row<T, B> = fn(&Source<T>, &[i16], &[u16], &mut [T], &B);

fn gather_rows<T, B>(warp: &Warp, (dw, cn): (usize, usize), r: Range<usize>, v: &[(Source<T>, PlaneMut<T>, B)], row: Row<T, B>) {
    let mut xy = [0i16; 2 * SEG];
    let mut frac = [0u16; SEG];
    for y in r.clone() {
        for x0 in (0..dw).step_by(SEG) {
            let n = SEG.min(dw - x0);
            let (xy, frac) = (&mut xy[..2 * n], &mut frac[..n]);
            warp.row(x0, y, xy, frac);
            for (s, d, b) in v {
                let mut band = unsafe { d.band(r.clone()) };
                row(s, xy, frac, &mut band.row_mut(y - r.start)[cn * x0..cn * (x0 + n)], b);
            }
        }
    }
}

fn run(warp: Warp, p: &Planes, (dw, dh): (usize, usize)) -> Result {
    match p {
        Planes::U8(cn, v) if separable::is_separable(&warp) => {
            let work = (dw * dh * v.len()) as f64 * NS_PER_PX * CN_FACTOR[cn - 1] * SEPARABLE_FACTOR;
            par::rows(dh, 1, work, |r| {
                let mut jobs: Vec<_> = v.iter().map(|(s, d, b)| separable::PlaneJob { src: s, dst: unsafe { d.band(r.clone()) }, border: b }).collect();
                separable::run_rows(&warp, *cn, r, &mut jobs);
            })
        }
        Planes::U8(cn, v) => par::rows(dh, 1, (dw * dh * v.len()) as f64 * NS_PER_PX * CN_FACTOR[cn - 1], |r| match cn {
            1 => gather_rows(&warp, (dw, 1), r, v, linear_row_u8::<1>),
            2 => gather_rows(&warp, (dw, 2), r, v, linear_row_u8::<2>),
            _ => gather_rows(&warp, (dw, 3), r, v, linear_row_u8::<3>),
        }),
        Planes::U16(v) => par::rows(dh, 1, (dw * dh * v.len()) as f64 * NS_PER_PX, |r| gather_rows(&warp, (dw, 1), r, v, linear_row_f::<u16>)),
    }
    Ok(())
}

fn map(warp: Warp, xy: *const DaiImage, frac: *const DaiImage) -> Result {
    let (mut m, mut a) = (dst::<i16>(xy, 2)?, dst::<u16>(frac, 1)?);
    let (w, h) = (m.width(), m.height());
    require(a.width() == w && a.height() == h)?;
    no_overlap(&[m.byte_range(), a.byte_range()], &[])?;
    if w.max(h) > MAX_SIDE {
        return Err(Error::Size);
    }
    for y in 0..h {
        for x0 in (0..w).step_by(SEG) {
            let n = SEG.min(w - x0);
            warp.row(x0, y, &mut m.row_mut(y)[2 * x0..2 * (x0 + n)], &mut a.row_mut(y)[x0..x0 + n]);
        }
    }
    Ok(())
}

export! {
    fn dai_warp_affine(srcs: *const DaiImage, dsts: *const DaiImage, count: i32, m: *const f64, values: *const f64) {
        let p = planes(srcs, dsts, count, values)?;
        let (_, d) = sizes(&p)?;
        run(Warp::affine(affine_inverse(array(m)?), d.0), &p, d)
    }

    fn dai_warp_affine_map(m: *const f64, xy: *const DaiImage, frac: *const DaiImage) {
        let w = src::<i16>(xy, 2)?.width();
        map(Warp::affine(affine_inverse(array(m)?), w), xy, frac)
    }

    fn dai_warp_perspective_map(m: *const f64, xy: *const DaiImage, frac: *const DaiImage) {
        let p = src::<i16>(xy, 2)?;
        map(Warp::Perspective(perspective_inverse(array(m)?), perspective_block(p.width(), p.height())), xy, frac)
    }
}
