// Ported from OpenCV 4.11.0 modules/features2d/src/fast.cpp, modules/features2d/src/fast_score.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{export, src, DaiImage, Error};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};
use std::sync::Mutex;

const CIRCLE: [(isize, isize); 16] =
    [(0, 3), (1, 3), (2, 2), (3, 1), (3, 0), (3, -1), (2, -2), (1, -3), (0, -3), (-1, -3), (-2, -2), (-3, -1), (-3, 0), (-3, 1), (-2, 2), (-1, 3)];
const K: i32 = 8;
const STEPS: usize = 25;
const NS_PER_PX: f64 = 3.0;

pub struct Corner {
    pub x: i32,
    pub y: i32,
    pub score: i32,
}

export! {
    fn dai_features_fast(img: *const DaiImage, threshold: i32, border: i32, xs: *mut i32, ys: *mut i32, scores: *mut i32, capacity: u32, count: *mut u32) {
        let p = src::<u8>(img, 1)?;
        if count.is_null() || (capacity > 0 && (xs.is_null() || ys.is_null() || scores.is_null())) {
            return Err(Error::Null);
        }
        if border < 0 {
            return Err(Error::Arg);
        }
        let mut corners = Vec::new();
        detect(&p, threshold, border as usize, &mut corners);
        if corners.len() > capacity as usize {
            return Err(Error::Size);
        }
        unsafe {
            for (i, c) in corners.iter().enumerate() {
                *xs.add(i) = c.x;
                *ys.add(i) = c.y;
                *scores.add(i) = c.score;
            }
            *count = corners.len() as u32;
        }
        Ok(())
    }
}

type Band = (usize, Vec<(u32, u32)>);

pub fn detect(img: &Plane<u8>, threshold: i32, border: usize, out: &mut Vec<Corner>) {
    let (w, h) = (img.width(), img.height());
    let threshold = threshold.clamp(0, 255);
    let lo = border.max(3);
    let (x1, y1) = (w.saturating_sub(lo), h.saturating_sub(lo));
    if lo >= x1 || lo >= y1 {
        return;
    }
    let near = (lo - 1).max(3);
    let cols = near..(x1 + 1).min(w - 3);
    let (ry0, ry1) = (near, (y1 + 1).min(h - 3));
    let n = ry1 - ry0;
    let mut score = vec![0u8; w * (n + 2)];
    let found: Mutex<Vec<Band>> = Mutex::new(Vec::new());
    {
        let mut sp = unsafe { PlaneMut::from_raw(score.as_mut_ptr(), w as isize, w, n + 2, 1) };
        let mut inner = sp.rows_mut(1..n + 1);
        par::rows_mut(&mut inner, 1, (cols.len() * n) as f64 * NS_PER_PX, |mut band, r| {
            let list = simd::dispatch(
                #[inline(always)]
                || {
                    let (mut cand, mut list) = (Vec::new(), Vec::new());
                    for (j, row) in r.clone().enumerate() {
                        row_corners(img, ry0 + row, threshold, cols.clone(), band.row_mut(j), &mut cand, |x| list.push((row as u32, x as u32)));
                    }
                    list
                },
            );
            found.lock().unwrap_or_else(|e| e.into_inner()).push((r.start, list));
        });
    }
    let mut found = found.into_inner().unwrap_or_else(|e| e.into_inner());
    found.sort_unstable_by_key(|b| b.0);
    for &(row, j) in found.iter().flat_map(|b| &b.1) {
        let (y, j) = (ry0 + row as usize, j as usize);
        if y < lo || y >= y1 || j < lo || j >= x1 {
            continue;
        }
        let c = (row as usize + 1) * w + j;
        let s = score[c];
        let max3 = |i: usize| score[i - 1].max(score[i]).max(score[i + 1]);
        if s > 1 && s > score[c - 1] && s > score[c + 1] && s > max3(c - w) && s > max3(c + w) {
            out.push(Corner { x: j as i32, y: y as i32, score: s as i32 - 1 });
        }
    }
}

#[inline(always)]
fn row_corners(img: &Plane<u8>, i: usize, threshold: i32, cols: std::ops::Range<usize>, score: &mut [u8], cand: &mut Vec<u8>, mut corner: impl FnMut(usize)) {
    let rows: [&[u8]; 7] = std::array::from_fn(|r| img.row(i + r - 3));
    let lo = cols.start;
    compass_candidates(rows[3], rows[6], rows[0], lo, cols.end, threshold as u8, cand);
    let mut arcs = [0u8; BLOCK];
    let blocks = cand.len() / BLOCK;
    for (b, block) in cand.chunks_exact(BLOCK).enumerate() {
        if block.iter().all(|&c| c == 0) {
            continue;
        }
        block_arcs(&rows, lo + b * BLOCK, threshold as u8, &mut arcs);
        for (wi, word) in arcs.chunks_exact(8).enumerate() {
            let mut word = u64::from_le_bytes(word.try_into().unwrap());
            while word != 0 {
                let byte = word.trailing_zeros() / 8;
                word &= !(0xff << (8 * byte));
                let j = lo + b * BLOCK + wi * 8 + byte as usize;
                let (p, v) = circle(&rows, j);
                score[j] = corner_score(&p, v, threshold) as u8 + 1;
                corner(j);
            }
        }
    }
    for (k, _) in cand.iter().enumerate().skip(blocks * BLOCK).filter(|c| *c.1 != 0) {
        let j = lo + k;
        let (p, v) = circle(&rows, j);
        let (mut dark, mut bright) = (0u32, 0u32);
        for (k, &x) in p.iter().enumerate() {
            dark |= ((x < v - threshold) as u32) << k;
            bright |= ((x > v + threshold) as u32) << k;
        }
        if has_arc(dark) || has_arc(bright) {
            score[j] = corner_score(&p, v, threshold) as u8 + 1;
            corner(j);
        }
    }
}

const BLOCK: usize = 64;

#[inline(always)]
fn circle(rows: &[&[u8]; 7], j: usize) -> ([i32; 16], i32) {
    let win: [&[u8; 7]; 7] = std::array::from_fn(|r| rows[r][j - 3..j + 4].try_into().unwrap());
    (std::array::from_fn(|k| win[(3 + CIRCLE[k].1) as usize][(3 + CIRCLE[k].0) as usize] as i32), win[3][3] as i32)
}

#[inline(always)]
fn block_arcs(rows: &[&[u8]; 7], x: usize, t: u8, arcs: &mut [u8; BLOCK]) {
    let v: &[u8; BLOCK] = rows[3][x..x + BLOCK].try_into().unwrap();
    let up: [u8; BLOCK] = std::array::from_fn(|k| v[k].saturating_add(t));
    let dn: [u8; BLOCK] = std::array::from_fn(|k| v[k].saturating_sub(t));
    let (mut cd, mut cb, mut md, mut mb) = ([0u8; BLOCK], [0u8; BLOCK], [0u8; BLOCK], [0u8; BLOCK]);
    for step in 0..STEPS {
        let (dx, dy) = CIRCLE[step % 16];
        let p: &[u8; BLOCK] = rows[(3 + dy) as usize][(x as isize + dx) as usize..][..BLOCK].try_into().unwrap();
        for k in 0..BLOCK {
            cd[k] = (cd[k] + 1) & 0u8.wrapping_sub((p[k] < dn[k]) as u8);
            cb[k] = (cb[k] + 1) & 0u8.wrapping_sub((p[k] > up[k]) as u8);
            md[k] = md[k].max(cd[k]);
            mb[k] = mb[k].max(cb[k]);
        }
    }
    for k in 0..BLOCK {
        arcs[k] = (md[k] > K as u8) as u8 | (((mb[k] > K as u8) as u8) << 1);
    }
}

#[inline(always)]
fn has_arc(mask: u32) -> bool {
    let m = mask | (mask << 16);
    let mut run = m;
    for s in 1..=K as u32 {
        run &= m >> s;
    }
    run & 0x1_ffff != 0
}

#[inline(always)]
fn compass_candidates(row: &[u8], below: &[u8], above: &[u8], lo: usize, hi: usize, t: u8, cand: &mut Vec<u8>) {
    cand.resize(hi - lo, 0);
    let it = row[lo..hi].iter().zip(&below[lo..hi]).zip(&above[lo..hi]).zip(&row[lo + 3..hi + 3]).zip(&row[lo - 3..hi - 3]);
    for (c, ((((&v, &p0), &p8), &p4), &p12)) in cand.iter_mut().zip(it) {
        let (up, dn) = (v.saturating_add(t), v.saturating_sub(t));
        let (b0, b4, b8, b12) = ((p0 > up) as u8, (p4 > up) as u8, (p8 > up) as u8, (p12 > up) as u8);
        let (d0, d4, d8, d12) = ((p0 < dn) as u8, (p4 < dn) as u8, (p8 < dn) as u8, (p12 < dn) as u8);
        *c = (b0 & b4) | (b4 & b8) | (b8 & b12) | (b12 & b0) | (d0 & d4) | (d4 & d8) | (d8 & d12) | (d12 & d0);
    }
}

#[inline(always)]
fn corner_score(p: &[i32; 16], v: i32, threshold: i32) -> i32 {
    let both: [i16; 32] = std::array::from_fn(|k| if k < 16 { (v - p[k]) as i16 } else { (p[k - 16] - v) as i16 });
    #[inline(always)]
    fn window(a: &[i16; 32], b: &[i16; 32], t: usize) -> [i16; 32] {
        std::array::from_fn(|k| a[k].min(b[(k & 16) | ((k + t) & 15)]))
    }
    let m2 = window(&both, &both, 1);
    let m4 = window(&m2, &m2, 2);
    let m8 = window(&m4, &m4, 4);
    let m9 = window(&m8, &both, 8);
    m9.iter().fold(threshold as i16, |a, &x| a.max(x)) as i32 - 1
}
