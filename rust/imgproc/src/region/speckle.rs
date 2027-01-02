// Ported from OpenCV 4.11.0 modules/calib3d/src/stereosgbm.cpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use crate::abi::{dst, export, no_overlap, require, values_mut, DaiImage, Error, Pixel, Result};
use crate::plane::PlaneMut;
use crate::simd;

use super::scan;

const MAX_SIDE: usize = 32767;
const FLAG_PAD: usize = 8;
const WORD: usize = 64;
const ONES: u64 = 0x0101_0101_0101_0101;
const PACK: u64 = 0x0102_0408_1020_4080;

export! {
    fn dai_region_speckle_work_bytes(width: i32, height: i32, bytes: *mut u64) {
        if bytes.is_null() {
            return Err(Error::Null);
        }
        require(width > 0 && height > 0 && width as usize <= MAX_SIDE && height as usize <= MAX_SIDE)?;
        values_mut(bytes, 1)?[0] = work_bytes(width as usize, height as usize) as u64;
        Ok(())
    }

    fn dai_region_filter_speckles(img: *const DaiImage, max_size: i32, max_diff: i32, work: *mut u8, work_bytes: u64) {
        match dst::<i16>(img, 1) {
            Ok(mut p) => filter(&mut p, max_size, max_diff, work, work_bytes),
            Err(Error::Type) => filter(&mut dst::<u8>(img, 1)?, max_size, max_diff, work, work_bytes),
            Err(e) => Err(e),
        }
    }
}

trait Disparity: Pixel + Default + PartialEq {
    type Diff: Copy + PartialOrd;
    fn diff(self, other: Self) -> Self::Diff;
    fn diff_limit(max_diff: i32) -> Self::Diff;
}

impl Disparity for u8 {
    type Diff = u8;
    #[inline(always)]
    fn diff(self, other: u8) -> u8 {
        self.max(other) - self.min(other)
    }
    fn diff_limit(max_diff: i32) -> u8 {
        max_diff.min(255) as u8
    }
}

impl Disparity for i16 {
    type Diff = u16;
    #[inline(always)]
    fn diff(self, other: i16) -> u16 {
        self.max(other).wrapping_sub(self.min(other)) as u16
    }
    fn diff_limit(max_diff: i32) -> u16 {
        max_diff.min(65535) as u16
    }
}

fn work_bytes(w: usize, h: usize) -> usize {
    let padded = w.div_ceil(WORD) * WORD;
    16 + 8 * w * h + 4 * (h + 1) + 4 * w + w + 3 * padded + FLAG_PAD + 4 * padded / 8
}

struct Work<'a> {
    parent: &'a mut [i32],
    runs: &'a mut [u32],
    rows: &'a mut [u32],
    alone: &'a mut [u32],
    bits: &'a mut [u64],
    lone: &'a mut [u8],
    flags: &'a mut [u8],
    up: &'a mut [u8],
    down: &'a mut [u8],
}

fn take<'a, T>(buf: &mut &'a mut [u8], n: usize) -> &'a mut [T] {
    let b = std::mem::take(buf);
    let pad = b.as_ptr().align_offset(std::mem::align_of::<T>());
    let (head, rest) = b.split_at_mut(pad + n * std::mem::size_of::<T>());
    *buf = rest;
    unsafe { std::slice::from_raw_parts_mut(head[pad..].as_mut_ptr() as *mut T, n) }
}

impl<'a> Work<'a> {
    unsafe fn new(work: *mut u8, bytes: usize, w: usize, h: usize) -> Result<Work<'a>> {
        if work.is_null() {
            return Err(Error::Null);
        }
        require(bytes >= work_bytes(w, h))?;
        let mut buf: &mut [u8] = values_mut(work, bytes)?;
        Ok(Work {
            parent: take(&mut buf, w * h),
            runs: take(&mut buf, w * h),
            rows: take(&mut buf, h + 1),
            alone: take(&mut buf, w),
            bits: take(&mut buf, 4 * w.div_ceil(WORD)),
            lone: take(&mut buf, w),
            flags: take(&mut buf, w.div_ceil(WORD) * WORD + FLAG_PAD),
            up: take(&mut buf, w.div_ceil(WORD) * WORD),
            down: take(&mut buf, w.div_ceil(WORD) * WORD),
        })
    }
}

fn filter<T: Disparity>(img: &mut PlaneMut<T>, max_size: i32, max_diff: i32, work: *mut u8, work_bytes: u64) -> Result {
    let (w, h) = (img.width(), img.height());
    require(w <= MAX_SIDE && h <= MAX_SIDE)?;
    let bytes = usize::try_from(work_bytes).map_err(|_| Error::Size)?;
    no_overlap(&[img.byte_range()], &[(work as *const u8, work.wrapping_add(bytes) as *const u8)])?;
    let mut wk = unsafe { Work::new(work, bytes, w, h)? };
    if max_size <= 0 {
        return Ok(());
    }
    if max_diff < 0 {
        (0..h).for_each(|y| img.row_mut(y).fill(T::default()));
        return Ok(());
    }
    let limit = T::diff_limit(max_diff);
    simd::dispatch(
        #[inline(always)]
        || label(img, limit, max_size as usize, &mut wk),
    );
    clear_small(img, max_size, &mut wk);
    Ok(())
}

#[inline(always)]
fn label<T: Disparity>(img: &mut PlaneMut<T>, limit: T::Diff, max_size: usize, wk: &mut Work) {
    let (w, h) = (img.width(), img.height());
    let mut n = 0usize;
    let mut dense = false;
    let mut linked_above = false;
    wk.flags[w..].fill(2);
    wk.up[w..].fill(0);
    wk.down[w..].fill(0);
    for y in 0..h {
        wk.rows[y] = n as u32;
        let start = n;
        let alone;
        {
            let row = img.row(y);
            let up: &[T] = if y > 0 { img.row(y - 1) } else { &[] };
            let down: &[T] = if y + 1 < h { img.row(y + 1) } else { &[] };
            row_flags(row, limit, wk.flags);
            if dense {
                // The links to the row above are the links that the row above found to this row
                std::mem::swap(&mut wk.up, &mut wk.down);
                if !linked_above {
                    links(up, row, limit, wk.up);
                }
                links(down, row, limit, wk.down);
                lone_pixels(wk.flags, wk.lone, wk.up, wk.down);
                (n, alone) = dense_runs(wk, w, max_size, n);
                if y > 0 {
                    join_links(wk, w, wk.rows[y - 1] as usize, start);
                }
            } else {
                (n, alone) = (row_runs(wk.flags, w, n, wk.runs, wk.parent), 0);
                if y > 0 {
                    let above = wk.rows[y - 1] as usize..start;
                    join_rows(wk, above, start..n, up, row, limit);
                }
            }
            linked_above = dense;
        }
        let mut found = n - start + alone;
        let row = img.row_mut(y);
        if dense {
            row.iter_mut().zip(wk.lone.iter()).for_each(|(v, &l)| *v = if l != 0 { T::default() } else { *v });
            found += wk.lone[..w].iter().map(|&l| l as usize).sum::<usize>();
        }
        wk.alone[..alone].iter().for_each(|&r| clear(row, span(r)));
        dense = found * 8 > w;
    }
    wk.rows[h] = n as u32;
}

// out[x] = 1 where the pixels of the two rows are in one region. `other` is empty above the first and below the last row
#[inline(always)]
fn links<T: Disparity>(other: &[T], row: &[T], limit: T::Diff, out: &mut [u8]) {
    let zero = T::default();
    let out = &mut out[..row.len()];
    if other.is_empty() {
        out.fill(0);
        return;
    }
    for ((o, &a), &b) in out.iter_mut().zip(row).zip(other) {
        *o = ((a != zero) & (b != zero) & (a.diff(b) <= limit)) as u8;
    }
}

#[inline(always)]
fn lone_pixels(flags: &mut [u8], lone: &mut [u8], up: &[u8], down: &[u8]) {
    let w = lone.len();
    let (flags, up, down) = (&mut flags[..w + 1], &up[..w], &down[..w]);
    for x in 0..w {
        let (f, right) = (flags[x], flags[x + 1]);
        let l = (f == 2) & (right != 1) & ((up[x] | down[x]) == 0);
        lone[x] = l as u8;
        flags[x] = if l { 0 } else { f };
    }
}

#[inline(always)]
fn clear<T: Disparity>(row: &mut [T], (s, e): (usize, usize)) {
    row[s..e].fill(T::default());
}

#[inline(always)]
fn row_flags<T: Disparity>(row: &[T], limit: T::Diff, flags: &mut [u8]) {
    let zero = T::default();
    flags[0] = 2 * (row[0] != zero) as u8;
    for ((f, &a), &b) in flags[1..row.len()].iter_mut().zip(&row[1..]).zip(row) {
        let set = (a != zero) as u8;
        let link = (b != zero && a.diff(b) <= limit) as u8 & set;
        *f = 2 * set - link;
    }
}

#[inline(always)]
fn row_runs(flags: &[u8], w: usize, mut n: usize, runs: &mut [u32], parent: &mut [i32]) -> usize {
    let mut x = 0;
    loop {
        x = scan::find_ne(flags, x, 0);
        if x >= w {
            return n;
        }
        let end = scan::find_ne(flags, x + 1, 1);
        runs[n] = x as u32 | (end as u32) << 16;
        parent[n] = -((end - x) as i32);
        n += 1;
        x = end;
    }
}

// out bit x = bit `bit` of bytes[x]. The bytes come in whole words of 64 and only have the bits 0 and 1
#[inline(always)]
fn pack(bytes: &[u8], bit: u32, out: &mut [u64]) {
    for (o, word) in out.iter_mut().zip(bytes.chunks_exact(WORD)) {
        *o = 0;
        for (k, b) in word.chunks_exact(8).enumerate() {
            let v = u64::from_le_bytes(b.try_into().unwrap()) >> bit & ONES;
            *o |= (v.wrapping_mul(PACK) >> 56) << (8 * k);
        }
    }
}

// Rows of short runs: the flags and links become one bit per pixel, and the runs come from the set bits of whole words
#[inline(always)]
fn dense_runs(wk: &mut Work, w: usize, max_size: usize, mut n: usize) -> (usize, usize) {
    let words = w.div_ceil(WORD);
    let (start, rest) = wk.bits.split_at_mut(words);
    let (cont, rest) = rest.split_at_mut(words);
    let (link, up) = rest.split_at_mut(words);
    pack(wk.flags, 1, start);
    pack(wk.flags, 0, cont);
    pack(wk.up, 0, up);
    pack(wk.down, 0, link);
    link.iter_mut().zip(up.iter()).for_each(|(l, &u)| *l |= u);
    if w % WORD != 0 {
        start[words - 1] &= (1 << (w % WORD)) - 1;
    }
    let (mut alone, mut first, mut begins) = (0, 0, start[0]);
    for k in 0..words {
        let next = if k + 1 < words { cont[k + 1] } else { 0 };
        let mut ends = (start[k] | cont[k]) & !(cont[k] >> 1 | next << 63);
        while ends != 0 {
            let end = k * WORD + ends.trailing_zeros() as usize + 1;
            ends &= ends - 1;
            while begins == 0 {
                first += 1;
                begins = start[first];
            }
            let x = first * WORD + begins.trailing_zeros() as usize;
            begins &= begins - 1;
            let linked = if first == k {
                link[k] >> (x % WORD) & (!0 >> (WORD - (end - x))) != 0
            } else {
                link[first] >> (x % WORD) != 0 || link[first + 1..k].iter().any(|&l| l != 0) || link[k] & (!0 >> (WORD - 1 - (end - 1) % WORD)) != 0
            };
            let run = x as u32 | (end as u32) << 16;
            if end - x <= max_size && !linked {
                wk.alone[alone] = run;
                alone += 1;
            } else {
                wk.runs[n] = run;
                wk.parent[n] = -((end - x) as i32);
                n += 1;
            }
        }
    }
    (n, alone)
}

#[inline(always)]
fn span(run: u32) -> (usize, usize) {
    ((run & 0xFFFF) as usize, (run >> 16) as usize)
}

#[inline(always)]
fn join_rows<T: Disparity>(wk: &mut Work, above: Range<usize>, here: Range<usize>, up: &[T], row: &[T], limit: T::Diff) {
    let (mut i, mut j) = (above.start, here.start);
    while i < above.end && j < here.end {
        let ((s0, e0), (s1, e1)) = (span(wk.runs[i]), span(wk.runs[j]));
        let (lo, hi) = (s0.max(s1), e0.min(e1));
        if lo < hi && up[lo..hi].iter().zip(&row[lo..hi]).any(|(&a, &b)| a.diff(b) <= limit) {
            union(wk.parent, i, j);
        }
        if e0 <= e1 {
            i += 1;
        } else {
            j += 1;
        }
    }
}

// Joins the runs of two rows at the link bits that dense_runs stored. A linked pixel is inside a run of both rows: single
// pixels and runs without a link are not in the lists. After a link, the rest of the overlap of the two runs is skipped.
#[inline(always)]
fn join_links(wk: &mut Work, w: usize, mut i: usize, mut j: usize) {
    let words = w.div_ceil(WORD);
    let up = &wk.bits[3 * words..];
    let mut skip = 0;
    for (k, &word) in up.iter().enumerate() {
        let base = k * WORD;
        let after = |skip: usize| if skip >= base + WORD { 0 } else { !0u64 << (skip.max(base) - base) };
        let mut links = word & after(skip);
        while links != 0 {
            let x = base + links.trailing_zeros() as usize;
            while span(wk.runs[i]).1 <= x {
                i += 1;
            }
            while span(wk.runs[j]).1 <= x {
                j += 1;
            }
            union(wk.parent, i, j);
            skip = span(wk.runs[i]).1.min(span(wk.runs[j]).1);
            links &= after(skip);
        }
    }
}

#[inline(always)]
fn find(p: &mut [i32], mut x: usize) -> usize {
    loop {
        let q = p[x];
        if q < 0 {
            return x;
        }
        let qq = p[q as usize];
        if qq < 0 {
            return q as usize;
        }
        p[x] = qq;
        x = qq as usize;
    }
}

#[inline(always)]
fn union(p: &mut [i32], a: usize, b: usize) {
    let (ra, rb) = (find(p, a), find(p, b));
    if ra != rb {
        let (root, child) = (ra.min(rb), ra.max(rb));
        p[root] += p[child];
        p[child] = root as i32;
    }
}

fn clear_small<T: Disparity>(img: &mut PlaneMut<T>, max_size: i32, wk: &mut Work) {
    let p = &mut *wk.parent;
    for y in 0..img.height() {
        let row = img.row_mut(y);
        for r in wk.rows[y] as usize..wk.rows[y + 1] as usize {
            let q = p[r];
            let root = if q < 0 {
                r
            } else {
                let q = q as usize;
                let root = if p[q] < 0 { q } else { p[q] as usize };
                p[r] = root as i32;
                root
            };
            if -(p[root] as i64) <= max_size as i64 {
                clear(row, span(wk.runs[r]));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::abi::Elem;

    #[test]
    fn bad_arguments() {
        let mut d = [1i16; 16];
        let mut work = vec![0u8; work_bytes(4, 4)];
        let mut img = DaiImage { data: d.as_mut_ptr() as *mut u8, stride: 8, width: 4, height: 4, elem: Elem::S16 as u8, channels: 1, reserved: [0; 6] };
        let wp = work.as_mut_ptr();
        unsafe {
            assert_eq!(dai_region_filter_speckles(&img, 5, 1, wp, work.len() as u64 - 1), Error::Size as i32);
            assert_eq!(dai_region_filter_speckles(&img, 5, 1, std::ptr::null_mut(), work.len() as u64), Error::Null as i32);
            assert_eq!(dai_region_filter_speckles(&img, 5, 1, d.as_mut_ptr() as *mut u8, 32), Error::Overlap as i32);
            img.elem = Elem::U16 as u8;
            assert_eq!(dai_region_filter_speckles(&img, 5, 1, wp, work.len() as u64), Error::Type as i32);
            let mut b = 0u64;
            assert_eq!(dai_region_speckle_work_bytes(32768, 1, &mut b), Error::Size as i32);
            assert_eq!(dai_region_speckle_work_bytes(4, 4, &mut b), 0);
            assert_eq!(b as usize, work.len());
        }
    }
}
