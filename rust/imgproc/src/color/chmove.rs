use crate::abi::{dst, export, no_overlap, require, src, values, DaiImage, Elem, Error, Pixel, Result};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

pub(crate) mod fast {
    #[cfg(target_arch = "aarch64")]
    pub use super::super::neon::{drop4, split3, swap3};
    #[cfg(target_arch = "x86_64")]
    pub use super::super::x86::{gray3, swap3};
    #[cfg(not(target_arch = "x86_64"))]
    pub fn gray3(_: &[u8], _: &mut [u8]) -> usize {
        0
    }
    #[cfg(not(any(target_arch = "aarch64", target_arch = "x86_64")))]
    pub fn swap3(_: &[u8], _: &mut [u8]) -> usize {
        0
    }
    #[cfg(not(target_arch = "aarch64"))]
    pub fn split3(_: &[u8], _: [&mut [u8]; 3]) -> usize {
        0
    }
    #[cfg(not(target_arch = "aarch64"))]
    pub fn drop4(_: &[u8], _: &mut [u8]) -> usize {
        0
    }
}

const MAX_PLANES: usize = 4;
const MAX_CH: usize = 4;

#[cfg(target_arch = "aarch64")]
const MIN_ROWS: usize = 1;
#[cfg(not(target_arch = "aarch64"))]
const MIN_ROWS: usize = 64;

#[cfg(target_arch = "aarch64")]
const NS_PER_BYTE: f64 = 0.09;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_BYTE: f64 = 0.06;
#[cfg(target_arch = "aarch64")]
const SHUFFLE_COST: f64 = 1.0;
#[cfg(not(target_arch = "aarch64"))]
const SHUFFLE_COST: f64 = 1.5;

export! {
    fn dai_color_move(src_imgs: *const DaiImage, n_src: i32, dst_imgs: *const DaiImage, n_dst: i32, map: *const i32) {
        let (s, d) = (values(src_imgs, count(n_src)?)?, values(dst_imgs, count(n_dst)?)?);
        let elem = s[0].elem;
        if s.iter().chain(d).any(|v| v.elem != elem || v.channels == 0 || v.channels as usize > MAX_CH) {
            return Err(Error::Type);
        }
        let nmap: usize = d.iter().map(|v| v.channels as usize).sum();
        let m = values(map, nmap)?;
        let nin: usize = s.iter().map(|v| v.channels as usize).sum();
        if m.iter().any(|&c| c as usize >= nin) {
            return Err(Error::Arg);
        }
        match Elem::from_u8(elem).map(Elem::size) {
            Some(1) => run::<u8>(s, d, m),
            Some(2) => run::<u16>(s, d, m),
            Some(4) => run::<i32>(s, d, m),
            _ => Err(Error::Type),
        }
    }
}

fn count(n: i32) -> Result<usize> {
    if (1..=MAX_PLANES as i32).contains(&n) {
        Ok(n as usize)
    } else {
        Err(Error::Arg)
    }
}

fn as_elem<U: Pixel>(v: &DaiImage) -> DaiImage {
    DaiImage { elem: U::ELEM as u8, ..*v }
}

fn row_merge<U>(s: &[DaiImage], d: &[DaiImage], work_ns: f64, total_bytes: usize) -> Option<i32> {
    let es = std::mem::size_of::<U>() as i64;
    let tight = s.iter().chain(d).all(|v| v.stride == v.width as i64 * v.channels as i64 * es);
    let bands = match par::mem_threads_for(work_ns, total_bytes) {
        1 => 1,
        t => t * par::BANDS_PER_THREAD,
    };
    let bands = bands.max(MIN_ROWS);
    let h = d[0].height;
    let rows = (bands as i32..=h).find(|r| h % r == 0)?;
    let k = h / rows;
    (tight && k > 1 && d[0].width.checked_mul(k).is_some()).then_some(k)
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Op {
    Copy,
    Swap3,
    DropAlpha,
    Gray3,
    Split { n: usize },
    Merge { n: usize, map: [usize; 3] },
    Generic,
}

fn classify<U>(s: &[DaiImage], d: &[DaiImage], m: &[i32]) -> Op {
    let ch = |v: &[DaiImage]| v.iter().map(|x| x.channels as usize).collect::<Vec<_>>();
    let identity = m.iter().enumerate().all(|(k, &c)| c as usize == k);
    let bytes = std::mem::size_of::<U>() == 1;
    match (ch(s).as_slice(), ch(d).as_slice(), m) {
        ([cs], [cd], _) if cs == cd && identity => Op::Copy,
        ([3], [3], [2, 1, 0]) if bytes => Op::Swap3,
        ([4], [3], [0, 1, 2]) if bytes => Op::DropAlpha,
        ([1], [3], [0, 0, 0]) if bytes => Op::Gray3,
        ([n @ (2 | 3)], ones, _) if ones.len() == *n && identity => Op::Split { n: *n },
        (ones, [n @ (2 | 3)], _) if ones.len() == *n && ones.iter().all(|&c| c == 1) => {
            Op::Merge { n: *n, map: [m[0] as usize, m[1] as usize, m.get(2).map_or(0, |&c| c as usize)] }
        }
        _ => Op::Generic,
    }
}

fn run<U: Pixel>(s: &[DaiImage], d: &[DaiImage], m: &[i32]) -> Result {
    let (w, h) = (d[0].width, d[0].height);
    require(s.iter().chain(d).all(|v| v.width == w && v.height == h))?;
    let op = classify::<U>(s, d, m);
    let (mut sc, mut dc) = ([s[0]; MAX_PLANES], [d[0]; MAX_PLANES]);
    sc[..s.len()].copy_from_slice(s);
    dc[..d.len()].copy_from_slice(d);
    let (s, d) = (&mut sc[..s.len()], &mut dc[..d.len()]);
    let weight = match op {
        Op::Copy | Op::Split { .. } | Op::Merge { .. } => par::serial(1.0),
        _ => SHUFFLE_COST,
    };
    let bytes: usize = d.iter().map(|v| v.width as usize * v.channels as usize * std::mem::size_of::<U>()).sum::<usize>() * h as usize;
    let in_bytes: usize = s.iter().map(|v| v.width as usize * v.channels as usize * std::mem::size_of::<U>()).sum::<usize>() * h as usize;
    let total_bytes = bytes + in_bytes;
    let work = bytes as f64 * NS_PER_BYTE * weight;
    if let Some(k) = row_merge::<U>(s, d, work, total_bytes) {
        for v in s.iter_mut().chain(d.iter_mut()) {
            (v.width, v.height, v.stride) = (v.width * k, v.height / k, v.stride * k as i64);
        }
    }
    let (s, d) = (&*s, &*d);
    let h = d[0].height;
    let mut ins = [None; MAX_PLANES];
    for (i, v) in s.iter().enumerate() {
        ins[i] = Some(src::<U>(&as_elem::<U>(v), v.channels as usize)?);
    }
    let mut outs: [Option<PlaneMut<U>>; MAX_PLANES] = [None, None, None, None];
    for (i, v) in d.iter().enumerate() {
        outs[i] = Some(dst::<U>(&as_elem::<U>(v), v.channels as usize)?);
    }
    let outr: Vec<_> = outs.iter().flatten().map(|p| p.byte_range()).collect();
    let inr: Vec<_> = ins.iter().flatten().map(|p| p.byte_range()).collect();
    no_overlap(&outr, &inr)?;
    par::rows_mem(h as usize, 1, work, total_bytes, |r| {
        let i: [Option<Plane<U>>; MAX_PLANES] = std::array::from_fn(|k| ins[k].map(|p| p.rows(r.clone())));
        let mut o: [Option<PlaneMut<U>>; MAX_PLANES] = std::array::from_fn(|k| outs[k].as_ref().map(|p| unsafe { p.band(r.clone()) }));
        if op == Op::Generic {
            for y in 0..i[0].expect("one input").height() {
                generic_row(&i, &mut o, m, y);
            }
        } else {
            simd::dispatch(
                #[inline(always)]
                || band(op, &i, &mut o),
            );
        }
    });
    Ok(())
}

#[inline(always)]
fn band<U: Copy>(op: Op, i: &[Option<Plane<U>>; MAX_PLANES], o: &mut [Option<PlaneMut<U>>; MAX_PLANES]) {
    let s0 = i[0].expect("one input");
    for y in 0..s0.height() {
        let s = s0.row(y);
        match op {
            Op::Copy => o[0].as_mut().expect("one output").row_mut(y).copy_from_slice(s),
            Op::Swap3 | Op::DropAlpha | Op::Gray3 => {
                let d = o[0].as_mut().expect("one output").row_mut(y);
                if let (Some(s), Some(d)) = (bytes(s), bytes_mut(d)) {
                    shuffle_row(op, s, d);
                }
            }
            Op::Split { n } => split_row(s, n, rows_mut(o, y)),
            Op::Merge { n, map } => {
                let rows: [&[U]; MAX_PLANES] = simd::array(|k| i[k].map(|p| p.row(y)).unwrap_or(&[]));
                merge_row([rows[map[0]], rows[map[1]], rows[map[2]]], n, o[0].as_mut().expect("one output").row_mut(y));
            }
            Op::Generic => unreachable!("the generic map runs outside of the SIMD body"),
        }
    }
}

#[inline(always)]
pub(crate) fn swap3_row(s: &[u8], d: &mut [u8]) {
    let a = fast::swap3(s, d);
    shuffle::<3, 3>(&s[3 * a..], &mut d[3 * a..], [2, 1, 0]);
}

#[inline(always)]
fn shuffle_row(op: Op, s: &[u8], d: &mut [u8]) {
    match op {
        Op::Swap3 => swap3_row(s, d),
        Op::DropAlpha => {
            let a = fast::drop4(s, d);
            shuffle::<4, 3>(&s[4 * a..], &mut d[3 * a..], [0, 1, 2]);
        }
        _ => {
            let a = fast::gray3(s, d);
            shuffle::<1, 3>(&s[a..], &mut d[3 * a..], [0, 0, 0]);
        }
    }
}

#[inline(always)]
fn shuffle<const CS: usize, const CD: usize>(s: &[u8], d: &mut [u8], map: [usize; CD]) {
    for (p, q) in s.chunks_exact(CS).zip(d.chunks_exact_mut(CD)) {
        for k in 0..CD {
            q[k] = p[map[k]];
        }
    }
}

#[inline(always)]
fn split_row<U: Copy>(s: &[U], n: usize, d: [Option<&mut [U]>; MAX_PLANES]) {
    let [d0, d1, d2, _] = d;
    match (n, d0, d1, d2) {
        (2, Some(a), Some(b), _) => {
            for ((p, x), y) in s.chunks_exact(2).zip(a.iter_mut()).zip(b.iter_mut()) {
                (*x, *y) = (p[0], p[1]);
            }
        }
        (_, Some(a), Some(b), Some(c)) => {
            let done = match (bytes(s), bytes_mut(a), bytes_mut(b), bytes_mut(c)) {
                (Some(s), Some(a), Some(b), Some(c)) => fast::split3(s, [a, b, c]),
                _ => 0,
            };
            for (((p, x), y), z) in s[3 * done..].chunks_exact(3).zip(&mut a[done..]).zip(&mut b[done..]).zip(&mut c[done..]) {
                (*x, *y, *z) = (p[0], p[1], p[2]);
            }
        }
        _ => unreachable!("split of {n} channels"),
    }
}

#[inline(always)]
fn merge_row<U: Copy>([a, b, c]: [&[U]; 3], n: usize, d: &mut [U]) {
    if n == 2 {
        for ((q, x), y) in d.chunks_exact_mut(2).zip(a).zip(b) {
            (q[0], q[1]) = (*x, *y);
        }
    } else {
        for (((q, x), y), z) in d.chunks_exact_mut(3).zip(a).zip(b).zip(c) {
            (q[0], q[1], q[2]) = (*x, *y, *z);
        }
    }
}

fn bytes<U>(r: &[U]) -> Option<&[u8]> {
    (std::mem::size_of::<U>() == 1).then(|| unsafe { std::slice::from_raw_parts(r.as_ptr() as *const u8, r.len()) })
}

fn bytes_mut<U>(r: &mut [U]) -> Option<&mut [u8]> {
    (std::mem::size_of::<U>() == 1).then(|| unsafe { std::slice::from_raw_parts_mut(r.as_mut_ptr() as *mut u8, r.len()) })
}

#[inline(always)]
fn rows_mut<'a, U>(o: &'a mut [Option<PlaneMut<'_, U>>; MAX_PLANES], y: usize) -> [Option<&'a mut [U]>; MAX_PLANES] {
    let mut it = o.iter_mut();
    simd::array(|_| it.next().and_then(|p| p.as_mut()).map(|q| q.row_mut(y)))
}

fn generic_row<U: Copy>(i: &[Option<Plane<U>>; MAX_PLANES], o: &mut [Option<PlaneMut<U>>; MAX_PLANES], m: &[i32], y: usize) {
    let mut src_of = [(0usize, 0usize); MAX_PLANES * MAX_CH];
    let mut n = 0;
    for (p, pl) in i.iter().enumerate() {
        for c in 0..pl.map_or(0, |q| q.channels()) {
            src_of[n] = (p, c);
            n += 1;
        }
    }
    let cds: [usize; MAX_PLANES] = std::array::from_fn(|q| o[q].as_ref().map_or(0, |p| p.channels()));
    let mut k = 0;
    for (row, cd) in rows_mut(o, y).into_iter().zip(cds) {
        let Some(row) = row else { continue };
        for c in 0..cd {
            let (sp, sc) = src_of[m[k] as usize];
            let s = i[sp].expect("input plane");
            let srow = s.row(y);
            for (x, e) in row.iter_mut().skip(c).step_by(cd).enumerate() {
                *e = srow[x * s.channels() + sc];
            }
            k += 1;
        }
    }
}
