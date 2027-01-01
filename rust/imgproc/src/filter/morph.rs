// Ported from OpenCV 4.11.0 modules/imgproc/src/morph.dispatch.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error, Pixel};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 0.13;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.35;

const MAX_PASSES: usize = 128;

export! {
    fn dai_filter_morph(src_img: *const DaiImage, dst_img: *const DaiImage, op: i32, shape: i32, iterations: i32) {
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<u8>(dst_img, 1)?);
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let cross = shape == 2;
        if !(1..=3).contains(&op) || !(shape == 0 || cross) || (!cross && iterations >= 1 << 30) {
            return Err(Error::Arg);
        }
        let n = match iterations {
            i32::MIN..=-1 => 1,
            n => n as usize,
        };
        let enough = if cross { s.width() + s.height() } else { s.width().max(s.height()) };
        let n = n.min(enough);
        let ops: &[bool] = match op {
            1 => &[true],
            2 => &[false, true],
            _ => &[true, false],
        };
        let mut passes = Vec::with_capacity(n * ops.len());
        for &max in ops {
            passes.extend(std::iter::repeat_n(Pass { max, cross }, n));
        }
        if passes.len() <= MAX_PASSES {
            run(&s, &mut d, &passes);
            return Ok(());
        }
        let mut tmp = vec![0u8; d.width() * d.height()];
        let tv = DaiImage { data: tmp.as_mut_ptr(), stride: d.width() as i64, width: d.width() as i32, height: d.height() as i32, elem: u8::ELEM as u8, channels: 1, reserved: [0; 6] };
        let mut t = dst::<u8>(&tv, 1)?;
        let groups: Vec<&[Pass]> = passes.chunks(GROUP).collect();
        for (i, g) in groups.iter().enumerate() {
            let into_d = (groups.len() - 1 - i) % 2 == 0;
            match (i, into_d) {
                (0, true) => run(&s, &mut d, g),
                (0, false) => run(&s, &mut t, g),
                (_, true) => run(&t.as_plane(), &mut d, g),
                (_, false) => run(&d.as_plane(), &mut t, g),
            }
        }
        Ok(())
    }
}

const GROUP: usize = 8;

#[derive(Clone, Copy)]
struct Pass {
    max: bool,
    cross: bool,
}

fn run(s: &Plane<u8>, d: &mut PlaneMut<u8>, passes: &[Pass]) {
    if passes.is_empty() {
        for y in 0..d.height() {
            d.row_mut(y).copy_from_slice(s.row(y));
        }
        return;
    }
    let work = (d.width() * d.height() * passes.len()) as f64 * NS_PER_PX;
    par::rows_mut(d, 1, work, |mut band, r| {
        simd::dispatch(
            #[inline(always)]
            || band_rows(s, &mut band, r.start, passes),
        )
    });
}

#[inline(always)]
fn band_rows(s: &Plane<u8>, d: &mut PlaneMut<u8>, y0: usize, passes: &[Pass]) {
    let (w, h, n) = (s.width(), s.height() as isize, passes.len());
    let mut ring = vec![0u8; n * 3 * w];
    let mut hrow = vec![0u8; w];
    let (first, last) = (y0 as isize - 2 * n as isize, (y0 + d.height()) as isize);
    for t in first..last {
        for k in 1..=n {
            let row = t + (n - k) as isize;
            if row < 0 || row >= h {
                continue;
            }
            let (below, here) = ring.split_at_mut((k - 1) * 3 * w);
            let get = |r: isize| -> Option<&[u8]> {
                if r < 0 || r >= h {
                    None
                } else if k == 1 {
                    Some(s.row(r as usize))
                } else {
                    let i = (k - 2) * 3 + r3(r);
                    Some(&below[i * w..(i + 1) * w])
                }
            };
            let (up, mid, down) = (get(row - 1), get(row).unwrap_or(&[]), get(row + 1));
            let out = if k == n {
                if row < y0 as isize {
                    continue;
                }
                d.row_mut(row as usize - y0)
            } else {
                &mut here[r3(row) * w..(r3(row) + 1) * w]
            };
            pass_row(passes[k - 1], up, mid, down, &mut hrow, out);
        }
    }
}

#[inline(always)]
fn r3(r: isize) -> usize {
    r.rem_euclid(3) as usize
}

#[inline(always)]
fn pass_row(p: Pass, up: Option<&[u8]>, mid: &[u8], down: Option<&[u8]>, h: &mut [u8], out: &mut [u8]) {
    if p.max {
        pass_rows::<true>(p.cross, up, mid, down, h, out);
    } else {
        pass_rows::<false>(p.cross, up, mid, down, h, out);
    }
}

#[inline(always)]
fn f<const MAX: bool>(a: u8, b: u8) -> u8 {
    if MAX {
        a.max(b)
    } else {
        a.min(b)
    }
}

#[inline(always)]
fn pass_rows<const MAX: bool>(cross: bool, up: Option<&[u8]>, mid: &[u8], down: Option<&[u8]>, h: &mut [u8], out: &mut [u8]) {
    let w = mid.len();
    let (up, down) = (&up.unwrap_or(mid)[..w], &down.unwrap_or(mid)[..w]);
    if !cross {
        for (((o, &a), &b), &c) in h.iter_mut().zip(up).zip(mid).zip(down) {
            *o = f::<MAX>(f::<MAX>(a, b), c);
        }
        return hpass::<MAX>(h, out);
    }
    let out = &mut out[..w];
    let v = |x: usize| f::<MAX>(f::<MAX>(up[x], down[x]), mid[x]);
    if w == 1 {
        out[0] = v(0);
        return;
    }
    out[0] = f::<MAX>(v(0), mid[1]);
    out[w - 1] = f::<MAX>(v(w - 1), mid[w - 2]);
    let it = out[1..w - 1].iter_mut().zip(&up[1..w - 1]).zip(&down[1..w - 1]).zip(&mid[..w - 2]).zip(&mid[1..w - 1]).zip(&mid[2..]);
    for (((((o, &a), &b), &l), &c), &r) in it {
        *o = f::<MAX>(f::<MAX>(f::<MAX>(a, b), f::<MAX>(l, r)), c);
    }
}

#[inline(always)]
fn hpass<const MAX: bool>(row: &[u8], out: &mut [u8]) {
    let w = row.len();
    if w == 1 {
        out[0] = row[0];
        return;
    }
    out[0] = f::<MAX>(row[0], row[1]);
    out[w - 1] = f::<MAX>(row[w - 2], row[w - 1]);
    for ((o, a), (b, c)) in out[1..w - 1].iter_mut().zip(row).zip(row[1..].iter().zip(&row[2..])) {
        *o = f::<MAX>(f::<MAX>(*a, *b), *c);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view(v: &mut [u8], w: usize, h: usize) -> DaiImage {
        DaiImage { data: v.as_mut_ptr(), stride: w as i64, width: w as i32, height: h as i32, elem: u8::ELEM as u8, channels: 1, reserved: [0; 6] }
    }

    #[test]
    fn arguments_and_huge_counts() {
        let mut s: Vec<u8> = (0..60u32).map(|i| (i * 37 % 251) as u8).collect();
        let (lo, hi) = (*s.iter().min().unwrap(), *s.iter().max().unwrap());
        for (op, shape, n, want) in
            [(2, 2, i32::MAX, Some(lo)), (2, 0, (1 << 30) - 1, Some(lo)), (3, 2, 1000, Some(hi)), (2, 0, 1 << 30, None), (0, 0, 1, None), (1, 1, 1, None)]
        {
            let mut out = vec![0u8; 60];
            let st = unsafe { dai_filter_morph(&view(&mut s, 10, 6), &view(&mut out, 10, 6), op, shape, n) };
            match want {
                Some(v) => assert!(st == 0 && out.iter().all(|&o| o == v), "{op} {shape} {n}"),
                None => assert_eq!(st, Error::Arg as i32),
            }
        }
    }
}
