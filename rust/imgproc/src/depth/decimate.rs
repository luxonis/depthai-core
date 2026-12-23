use super::select;
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};
use crate::par;
use crate::plane::{Plane, PlaneMut};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 1.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.3;

const C: usize = 16;

export! {
    fn dai_depth_decimate(src_img: *const DaiImage, dst_img: *const DaiImage, factor: i32, mode: i32) {
        let (s, mut d) = (src::<u16>(src_img, 1)?, dst::<u16>(dst_img, 1)?);
        if factor < 1 {
            return Err(Error::Arg);
        }
        let f = factor as usize;
        require(d.width() >= s.width() / f && d.height() >= s.height() / f)?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let mode = match (mode, f) {
            (_, 1) | (0, _) => Mode::Skip,
            (1, 2) => Mode::Median2,
            (1, 3) => Mode::Median3,
            (_, 2..=4) => Mode::Mean,
            _ => Mode::Wide,
        };
        decimate(&s, &mut d, f, mode);
        Ok(())
    }
}

enum Mode {
    Skip,
    Median2,
    Median3,
    Mean,
    Wide,
}

fn decimate(s: &Plane<u16>, d: &mut PlaneMut<u16>, f: usize, mode: Mode) {
    let (fw, fh) = (s.width() / f, s.height() / f);
    let work = (s.width() * s.height()) as f64 * NS_PER_PX;
    par::rows_mut(d, 1, work, |mut band, r| {
        for (j, y) in r.enumerate() {
            let out = band.row_mut(j);
            if y >= fh {
                out.fill(0);
                continue;
            }
            let (head, tail) = out.split_at_mut(fw);
            tail.fill(0);
            let rows = s.rows(y * f..y * f + f);
            match mode {
                Mode::Skip => match f {
                    2 => skip::<2>(rows.row(0), head),
                    3 => skip::<3>(rows.row(0), head),
                    4 => skip::<4>(rows.row(0), head),
                    _ => head.iter_mut().zip(rows.row(0).iter().step_by(f)).for_each(|(o, v)| *o = *v),
                },
                Mode::Median2 => median2(rows.row(0), rows.row(1), head),
                Mode::Median3 => {
                    let r = [rows.row(0), rows.row(1), rows.row(2)];
                    #[cfg(target_arch = "aarch64")]
                    let done = neon::median3(r, head);
                    #[cfg(not(target_arch = "aarch64"))]
                    let done = 0;
                    blocks::<3, 48, true>(r.map(|r| &r[3 * done..]), &mut head[done..])
                }
                Mode::Mean => match f {
                    2 => mean2(rows.row(0), rows.row(1), head),
                    3 => blocks::<3, 48, false>([rows.row(0), rows.row(1), rows.row(2)], head),
                    _ => blocks::<4, 64, false>([rows.row(0), rows.row(1), rows.row(2), rows.row(3)], head),
                },
                Mode::Wide => mean_wide(&rows, f, head),
            }
        }
    });
}

#[inline(always)]
fn skip<const F: usize>(row: &[u16], out: &mut [u16]) {
    for (o, g) in out.iter_mut().zip(row.chunks_exact(F)) {
        *o = g[0];
    }
}

#[inline(always)]
fn reciprocal4(n: i32) -> f32 {
    select(n == 3, 1.0 / 3.0, select(n == 4, 0.25, select(n == 2, 0.5, 1.0)))
}

#[inline(always)]
fn sort2(a: &mut u16, b: &mut u16) {
    let (x, y) = (*a, *b);
    *a = x.min(y);
    *b = x.max(y);
}

#[inline(always)]
fn key(v: u16) -> (u16, u16) {
    (if v == 0 { u16::MAX } else { v }, (v != 0) as u16)
}

#[inline(always)]
fn median2(r0: &[u16], r1: &[u16], out: &mut [u16]) {
    for ((o, a), b) in out.iter_mut().zip(r0.chunks_exact(2)).zip(r1.chunks_exact(2)) {
        let ((mut p0, n0), (mut p1, n1), (mut p2, n2), (mut p3, n3)) = (key(a[0]), key(a[1]), key(b[0]), key(b[1]));
        let n = n0 + n1 + n2 + n3;
        sort2(&mut p0, &mut p1);
        sort2(&mut p2, &mut p3);
        sort2(&mut p0, &mut p2);
        sort2(&mut p1, &mut p3);
        sort2(&mut p1, &mut p2);
        *o = if n == 0 {
            0
        } else if n <= 2 {
            p0
        } else {
            p1
        };
    }
}

macro_rules! net9 {
    ($m:ident!($($a:tt)*)) => {
        $m!($($a)* (0, 1) (3, 4) (6, 7) (1, 2) (4, 5) (7, 8) (0, 1) (3, 4) (6, 7) (0, 3) (3, 6) (0, 3) (1, 4) (4, 7) (1, 4)
            (2, 5) (5, 8) (2, 5) (1, 3) (5, 7) (2, 6) (4, 6) (2, 4) (2, 3) (5, 6))
    };
}

macro_rules! sort_lanes {
    ($p:ident; $(($a:literal, $b:literal))*) => {
        $(
            for i in 0..C {
                let (x, y) = ($p[$a][i], $p[$b][i]);
                $p[$a][i] = x.min(y);
                $p[$b][i] = x.max(y);
            }
        )*
    };
}

#[cfg(test)]
macro_rules! pairs {
    ($(($a:literal, $b:literal))*) => {
        [$(($a, $b)),*]
    };
}

#[cfg(test)]
const NET9: [(usize, usize); 25] = net9!(pairs!());

#[inline(always)]
fn mean2(r0: &[u16], r1: &[u16], out: &mut [u16]) {
    for ((o, a), b) in out.iter_mut().zip(r0.chunks_exact(2)).zip(r1.chunks_exact(2)) {
        let sum = a[0] as i32 + a[1] as i32 + b[0] as i32 + b[1] as i32;
        let n = (a[0] != 0) as i32 + (a[1] != 0) as i32 + (b[0] != 0) as i32 + (b[1] != 0) as i32;
        *o = unsafe { (sum as f32 * reciprocal4(n)).to_int_unchecked::<i32>() } as u16;
    }
}

#[inline(always)]
fn blocks<const F: usize, const N: usize, const MEDIAN: bool>(r: [&[u16]; F], out: &mut [u16]) {
    let full = out.len() / C;
    for (j, o) in out[..full * C].chunks_exact_mut(C).enumerate() {
        let b: [&[u16; N]; F] = std::array::from_fn(|k| r[k][j * N..j * N + N].try_into().unwrap());
        step::<F, N, MEDIAN>(&b, o.try_into().unwrap());
    }
    let m = out.len() - full * C;
    if m > 0 {
        let mut t = [[0u16; N]; F];
        for (t, r) in t.iter_mut().zip(r) {
            t[..m * F].copy_from_slice(&r[full * N..full * N + m * F]);
        }
        let b: [&[u16; N]; F] = std::array::from_fn(|k| &t[k]);
        let mut o = [0u16; C];
        step::<F, N, MEDIAN>(&b, &mut o);
        out[full * C..].copy_from_slice(&o[..m]);
    }
}

#[inline(always)]
fn step<const F: usize, const N: usize, const MEDIAN: bool>(b: &[&[u16; N]; F], out: &mut [u16; C]) {
    if MEDIAN {
        let mut p = [[0u16; C]; 9];
        let mut n = [9u16; C];
        for (k, row) in b.iter().enumerate() {
            for i in 0..C {
                for m in 0..3 {
                    let v = row[i * F + m];
                    n[i] -= (v == 0) as u16;
                    p[k * 3 + m][i] = select(v == 0, u16::MAX, v);
                }
            }
        }
        net9!(sort_lanes!(p;));
        for i in 0..C {
            let v = select(n[i] >= 3, p[1][i], p[0][i]);
            let v = select(n[i] >= 5, p[2][i], v);
            let v = select(n[i] >= 7, p[3][i], v);
            let v = select(n[i] >= 9, p[4][i], v);
            out[i] = select(n[i] == 0, 0, v);
        }
    } else {
        let (mut sum, mut n) = ([0i32; C], [0i32; C]);
        for row in b {
            for i in 0..C {
                for m in 0..F {
                    let v = row[i * F + m];
                    sum[i] += v as i32;
                    n[i] += (v != 0) as i32;
                }
            }
        }
        for i in 0..C {
            let q = sum[i] as f32 / n[i].max(1) as f32;
            out[i] = unsafe { q.to_int_unchecked::<i32>() } as u16;
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use std::arch::aarch64::*;

    #[inline(always)]
    pub fn median3(r: [&[u16]; 3], out: &mut [u16]) -> usize {
        let k = out.len() / 8 * 8;
        assert!(r.iter().all(|r| r.len() >= 3 * k));
        unsafe {
            for j in (0..k).step_by(8) {
                let (a, b, c) = (vld3q_u16(r[0].as_ptr().add(3 * j)), vld3q_u16(r[1].as_ptr().add(3 * j)), vld3q_u16(r[2].as_ptr().add(3 * j)));
                let mut p = [a.0, a.1, a.2, b.0, b.1, b.2, c.0, c.1, c.2];
                let mut n = vdupq_n_u16(9);
                for v in p.iter_mut() {
                    let z = vceqzq_u16(*v);
                    n = vaddq_u16(n, z);
                    *v = vorrq_u16(*v, z);
                }
                macro_rules! sort_vectors {
                    ($(($a:literal, $b:literal))*) => {
                        $(
                            let (u, v) = (p[$a], p[$b]);
                            p[$a] = vminq_u16(u, v);
                            p[$b] = vmaxq_u16(u, v);
                        )*
                    };
                }
                net9!(sort_vectors!());
                let ge = |t: u16| vcgeq_u16(n, vdupq_n_u16(t));
                let v = vbslq_u16(ge(3), p[1], p[0]);
                let v = vbslq_u16(ge(5), p[2], v);
                let v = vbslq_u16(ge(7), p[3], v);
                let v = vbslq_u16(ge(9), p[4], v);
                vst1q_u16(out.as_mut_ptr().add(j), vbicq_u16(v, vceqzq_u16(n)));
            }
        }
        k
    }
}

fn mean_wide(rows: &Plane<u16>, f: usize, out: &mut [u16]) {
    for (i, o) in out.iter_mut().enumerate() {
        let (mut sum, mut n) = (0i32, 0i32);
        for y in 0..f {
            for v in &rows.row(y)[i * f..i * f + f] {
                sum = sum.wrapping_add(*v as i32);
                n = n.wrapping_add((*v != 0) as i32);
            }
        }
        *o = if n == 0 { 0 } else { sum.wrapping_div(n) as u16 };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reciprocal_gives_the_quotient() {
        for n in 1..=4i32 {
            for sum in 0..=n * 65535 {
                assert_eq!((sum as f32 * reciprocal4(n)) as i32, sum / n, "{sum} / {n}");
            }
        }
    }

    #[test]
    fn net9_sorts() {
        for bits in 0..512u32 {
            let mut p: Vec<u16> = (0..9).map(|k| ((bits >> k) & 1) as u16).collect();
            let mut s = p.clone();
            s.sort();
            for (i, j) in NET9 {
                let (x, y) = (p[i], p[j]);
                p[i] = x.min(y);
                p[j] = x.max(y);
            }
            assert_eq!(p, s);
        }
    }
}
