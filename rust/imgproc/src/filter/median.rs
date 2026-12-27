// Ported from OpenCV 4.11.0 modules/imgproc/src/median_blur.dispatch.cpp, modules/imgproc/src/median_blur.simd.hpp, license: notices/opencv-derived-LICENSE

use super::lanes::{Body, Lane, Px};
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};
use crate::border::{pad_row, Border};
use crate::par;
use crate::plane::{Plane, PlaneMut};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: [f64; 2] = [0.4, 1.6];
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: [f64; 2] = [0.75, 1.4];

export! {
    fn dai_filter_median(src_img: *const DaiImage, dst_img: *const DaiImage, ksize: i32) {
        if !matches!(ksize, 1 | 3 | 5) {
            return Err(Error::Arg);
        }
        match src::<u8>(src_img, 1) {
            Ok(s) => median::<u8>(s, dst::<u8>(dst_img, 1)?, ksize as usize),
            Err(Error::Type) => median::<u16>(src::<u16>(src_img, 1)?, dst::<u16>(dst_img, 1)?, ksize as usize),
            Err(e) => Err(e),
        }
    }
}

#[inline(always)]
fn med3<T, L: Lane<T>>(a: L, b: L, c: L) -> L {
    a.min(b).max(a.max(b).min(c))
}

fn median<T: Px>(s: Plane<T>, mut d: PlaneMut<T>, k: usize) -> crate::abi::Result {
    require(s.width() == d.width() && s.height() == d.height())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    if k == 1 {
        for y in 0..d.height() {
            d.row_mut(y).copy_from_slice(s.row(y));
        }
        return Ok(());
    }
    let work = (d.width() * d.height()) as f64 * NS_PER_PX[k / 2 - 1];
    par::rows_mut(&mut d, 2, work, |mut band, r| T::with_lanes(Band { s: &s, d: &mut band, y0: r.start, k }));
    Ok(())
}

struct Band<'a, 'b, T> {
    s: &'a Plane<'a, T>,
    d: &'a mut PlaneMut<'b, T>,
    y0: usize,
    k: usize,
}

impl<T: Px> Body<T> for Band<'_, '_, T> {
    #[inline(always)]
    unsafe fn run<L: Lane<T>>(self) {
        if self.k == 3 {
            unsafe { rows3::<T, L>(self.s, self.d, self.y0) };
        } else {
            unsafe { rows5::<T, L>(self.s, self.d, self.y0, &mut Rows::<T>::new(self.d.width(), L::N)) };
        }
    }
}

const K: usize = 5;

struct Rows<T> {
    wr: usize,
    pad: Vec<T>,
    planes: Vec<T>,
    tags: [usize; 6],
}

impl<T: Px> Rows<T> {
    #[inline(always)]
    fn new(w: usize, n: usize) -> Self {
        let wr = w.div_ceil(n) * n;
        Rows { wr, pad: vec![T::default(); wr + K - 1], planes: vec![T::default(); 6 * K * wr], tags: [usize::MAX; 6] }
    }

    #[inline(always)]
    unsafe fn get<L: Lane<T>>(&mut self, s: &Plane<T>, y: isize) -> usize {
        let y = y.clamp(0, s.height() as isize - 1) as usize;
        let slot = y % 6;
        if self.tags[slot] != y {
            self.tags[slot] = y;
            unsafe { self.fill::<L>(s.row(y), slot) };
        }
        slot
    }

    #[inline(always)]
    unsafe fn fill<L: Lane<T>>(&mut self, row: &[T], slot: usize) {
        let wr = self.wr;
        pad_row(row, &mut self.pad, K / 2, 1, Border::Replicate);
        let planes = &mut self.planes[slot * K * wr..(slot + 1) * K * wr];
        let pad = &self.pad;
        for x in (0..wr).step_by(L::N) {
            let s = unsafe { sort5(L::load(&pad[x..]), L::load(&pad[x + 1..]), L::load(&pad[x + 2..]), L::load(&pad[x + 3..]), L::load(&pad[x + 4..])) };
            for (r, v) in s.into_iter().enumerate() {
                v.store(&mut planes[r * wr + x..]);
            }
        }
    }

    #[inline(always)]
    fn slot_ptr(&self, slot: usize) -> *const T {
        debug_assert!((slot + 1) * K * self.wr <= self.planes.len());
        self.planes.as_ptr().wrapping_add(slot * K * self.wr)
    }
}

#[inline(always)]
fn sort3<T, L: Lane<T>>(a: L, b: L, c: L) -> [L; 3] {
    let (a, b) = (a.min(b), a.max(b));
    let (b, c) = (b.min(c), b.max(c));
    let (a, b) = (a.min(b), a.max(b));
    [a, b, c]
}

#[inline(always)]
fn sort5<T, L: Lane<T>>(w0: L, w1: L, w2: L, w3: L, w4: L) -> [L; 5] {
    let (w0, w1) = (w0.min(w1), w0.max(w1));
    let (w3, w4) = (w3.min(w4), w3.max(w4));
    let (w2, w4) = (w2.min(w4), w2.max(w4));
    let (w2, w3) = (w2.min(w3), w2.max(w3));
    let (w1, w4) = (w1.min(w4), w1.max(w4));
    let (w0, w3) = (w0.min(w3), w0.max(w3));
    let (w0, w2) = (w0.min(w2), w0.max(w2));
    let (w1, w3) = (w1.min(w3), w1.max(w3));
    let (w1, w2) = (w1.min(w2), w1.max(w2));
    [w0, w1, w2, w3, w4]
}

#[inline(always)]
unsafe fn rows3<T: Px, L: Lane<T>>(s: &Plane<T>, d: &mut PlaneMut<T>, y0: usize) {
    let (w, wr) = (d.width(), d.width().div_ceil(L::N) * L::N);
    let mut tail = vec![T::default(); L::N];
    let mut pads = vec![T::default(); 4 * (wr + 2)];
    let base = pads.as_mut_ptr();
    let mut tags = [usize::MAX; 4];
    for y in (0..d.height()).step_by(2) {
        let sy = (y0 + y) as isize;
        let mut at = [std::ptr::null_mut::<T>(); 4];
        for (k, a) in at.iter_mut().enumerate() {
            let r = (sy - 1 + k as isize).clamp(0, s.height() as isize - 1) as usize;
            let slot = r % 4;
            let p = unsafe { base.add(slot * (wr + 2)) };
            if tags[slot] != r {
                tags[slot] = r;
                pad_row(s.row(r), unsafe { std::slice::from_raw_parts_mut(p, wr + 2) }, 1, 1, Border::Replicate);
            }
            *a = p;
        }
        let two = y + 1 < d.height();
        for x in (0..w).step_by(L::N) {
            let (a, b, c, e) = unsafe { (sorted3::<T, L>(at[0], x), sorted3::<T, L>(at[1], x), sorted3::<T, L>(at[2], x), sorted3::<T, L>(at[3], x)) };
            let lo = b[0].max(c[0]);
            let (mn, mx) = (b[1].min(c[1]), b[1].max(c[1]));
            let hi = b[2].min(c[2]);
            put(med3(lo.max(a[0]), mn.max(a[1].min(mx)), hi.min(a[2])), d.row_mut(y), x, &mut tail);
            if two {
                put(med3(lo.max(e[0]), mn.max(e[1].min(mx)), hi.min(e[2])), d.row_mut(y + 1), x, &mut tail);
            }
        }
    }
}

#[inline(always)]
unsafe fn sorted3<T, L: Lane<T>>(p: *const T, x: usize) -> [L; 3] {
    unsafe { sort3(L::ld(p.add(x)), L::ld(p.add(x + 1)), L::ld(p.add(x + 2))) }
}

#[inline(always)]
unsafe fn rows5<T: Px, L: Lane<T>>(s: &Plane<T>, d: &mut PlaneMut<T>, y0: usize, rows: &mut Rows<T>) {
    let (w, wr) = (d.width(), rows.wr);
    let mut pairs = vec![T::default(); 2 * 10 * wr];
    let mut tail = vec![T::default(); L::N];
    let (mut top, mut bot) = (0usize, 1usize);
    unsafe { merge_rows::<T, L>(s, rows, &mut pairs[top * 10 * wr..(top + 1) * 10 * wr], y0 as isize - 1) };
    for y in (0..d.height()).step_by(2) {
        let sy = (y0 + y) as isize;
        unsafe { merge_rows::<T, L>(s, rows, &mut pairs[bot * 10 * wr..(bot + 1) * 10 * wr], sy + 1) };
        let (above, below) = unsafe { (rows.get::<L>(s, sy - 2), rows.get::<L>(s, sy + 3)) };
        let two = y + 1 < d.height();
        let (pt, pb) = (pairs[top * 10 * wr..].as_ptr(), pairs[bot * 10 * wr..].as_ptr());
        let (pa, pz) = (rows.slot_ptr(above), rows.slot_ptr(below));
        for x in (0..w).step_by(L::N) {
            let (sel, ca, cz) = unsafe {
                (ranks7to12(ld_planes::<T, L, 10>(pt, wr, x), ld_planes(pb, wr, x)), ld_planes::<T, L, 5>(pa, wr, x), ld_planes::<T, L, 5>(pz, wr, x))
            };
            put(rank12(&sel, &ca), d.row_mut(y), x, &mut tail);
            if two {
                put(rank12(&sel, &cz), d.row_mut(y + 1), x, &mut tail);
            }
        }
        std::mem::swap(&mut top, &mut bot);
    }
}

#[inline(always)]
unsafe fn merge_rows<T: Px, L: Lane<T>>(s: &Plane<T>, rows: &mut Rows<T>, out: &mut [T], ya: isize) {
    let wr = rows.wr;
    let (a, b) = unsafe { (rows.get::<L>(s, ya), rows.get::<L>(s, ya + 1)) };
    let (pa, pb) = (rows.slot_ptr(a), rows.slot_ptr(b));
    assert!(out.len() >= 10 * wr);
    let po = out.as_mut_ptr();
    for x in (0..wr).step_by(L::N) {
        unsafe {
            let m = merge5(ld_planes::<T, L, 5>(pa, wr, x), ld_planes(pb, wr, x));
            for (r, v) in m.into_iter().enumerate() {
                v.st(po.add(r * wr + x));
            }
        }
    }
}

#[inline(always)]
unsafe fn ld_planes<T, L: Lane<T>, const K: usize>(p: *const T, wr: usize, x: usize) -> [L; K] {
    let mut out = [unsafe { L::ld(p.add(x)) }; K];
    for (r, o) in out.iter_mut().enumerate().skip(1) {
        *o = unsafe { L::ld(p.add(r * wr + x)) };
    }
    out
}

#[inline(always)]
fn put<T: Px, L: Lane<T>>(v: L, out: &mut [T], x: usize, tail: &mut [T]) {
    if x + L::N <= out.len() {
        v.store(&mut out[x..]);
    } else {
        v.store(tail);
        let n = out.len() - x;
        out[x..].copy_from_slice(&tail[..n]);
    }
}

#[inline(always)]
fn rank12<T, L: Lane<T>>(s: &[L; 6], c: &[L; 5]) -> L {
    s[0].max(s[1].min(c[4])).max(s[2].min(c[3])).max(s[3].min(c[2])).max(s[4].min(c[1])).max(s[5].min(c[0]))
}

#[inline(always)]
fn merge5<T, V: Lane<T>>(a: [V; 5], b: [V; 5]) -> [V; 10] {
    let [w0, w1, w2, w3, w4] = a;
    let [w5, w6, w7, w8, w9] = b;
    let (w0, w5) = (w0.min(w5), w0.max(w5));
    let (w4, w9) = (w4.min(w9), w4.max(w9));
    let (w4, w5) = (w4.min(w5), w4.max(w5));
    let (w2, w7) = (w2.min(w7), w2.max(w7));
    let (w2, w4) = (w2.min(w4), w2.max(w4));
    let (w7, w5) = (w7.min(w5), w7.max(w5));
    let (w1, w6) = (w1.min(w6), w1.max(w6));
    let (w3, w8) = (w3.min(w8), w3.max(w8));
    let (w3, w6) = (w3.min(w6), w3.max(w6));
    let (w1, w2) = (w1.min(w2), w1.max(w2));
    let (w3, w4) = (w3.min(w4), w3.max(w4));
    let (w6, w7) = (w6.min(w7), w6.max(w7));
    let (w8, w5) = (w8.min(w5), w8.max(w5));
    [w0, w1, w2, w3, w4, w6, w7, w8, w5, w9]
}

#[inline(always)]
fn ranks7to12<T, V: Lane<T>>(a: [V; 10], b: [V; 10]) -> [V; 6] {
    let [w0, w1, w2, w3, w4, w5, w6, w7, w8, w9] = a;
    let [w10, w11, w12, w13, w14, w15, w16, w17, w18, w19] = b;
    let w10 = w0.max(w10);
    let w8 = w8.min(w18);
    let (w8, w10) = (w8.min(w10), w8.max(w10));
    let (w4, w14) = (w4.min(w14), w4.max(w14));
    let w8 = w4.max(w8);
    let w14 = w14.min(w10);
    let w12 = w2.max(w12);
    let w6 = w6.min(w16);
    let (w6, w12) = (w6.min(w12), w6.max(w12));
    let w8 = w6.max(w8);
    let (w12, w14) = (w12.min(w14), w12.max(w14));
    let w11 = w1.max(w11);
    let w9 = w9.min(w19);
    let (w9, w11) = (w9.min(w11), w9.max(w11));
    let (w5, w15) = (w5.min(w15), w5.max(w15));
    let w9 = w5.max(w9);
    let w15 = w15.min(w11);
    let w13 = w3.max(w13);
    let w7 = w7.min(w17);
    let (w7, w13) = (w7.min(w13), w7.max(w13));
    let (w7, w9) = (w7.min(w9), w7.max(w9));
    let w13 = w13.min(w15);
    let (w7, w8) = (w7.min(w8), w7.max(w8));
    let (w9, w12) = (w9.min(w12), w9.max(w12));
    let (w13, w14) = (w13.min(w14), w13.max(w14));
    [w7, w8, w9, w12, w13, w14]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bad_arguments() {
        let mut v = vec![0u16; 16];
        let a = DaiImage { data: v.as_mut_ptr() as *mut u8, stride: 8, width: 4, height: 4, elem: crate::abi::Elem::U16 as u8, channels: 1, reserved: [0; 6] };
        unsafe {
            assert_eq!(dai_filter_median(&a, &a, 3), Error::Overlap as i32);
            assert_eq!(dai_filter_median(&a, &a, 7), Error::Arg as i32);
        }
    }
}
