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
            unsafe { rows5::<T, L>(self.s, self.d, self.y0) };
        }
    }
}

const K: usize = 5;
// The image is filtered in column strips of this many vectors: the window rows of a strip stay in the L1 cache
const STRIP: usize = 16;

// The rows of the 5x5 window that the next two output rows reuse, sorted along x, for one vector of columns
#[derive(Clone, Copy)]
struct Window<L> {
    above2: [L; K],
    current: [L; K],
    below: [L; K],
    upper: [L; 2 * K],
}

// pad = the columns x0-2 .. x0+pad.len()-2 of the row, the border replicated
#[inline(always)]
fn pad_strip<T: Px>(s: &Plane<T>, y: isize, x0: usize, pad: &mut [T]) {
    let row = s.row(y.clamp(0, s.height() as isize - 1) as usize);
    let (w, first) = (row.len(), x0 as isize - (K / 2) as isize);
    let (a, b) = (first.max(0) as usize, ((first + pad.len() as isize) as usize).min(w));
    let at = (a as isize - first) as usize;
    pad[..at].fill(row[0]);
    pad[at..at + b - a].copy_from_slice(&row[a..b]);
    pad[at + b - a..].fill(row[w - 1]);
}

#[inline(always)]
unsafe fn sorted5<T, L: Lane<T>>(pad: &[T], x: usize) -> [L; K] {
    unsafe { sort5(L::load(&pad[x..]), L::load(&pad[x + 1..]), L::load(&pad[x + 2..]), L::load(&pad[x + 3..]), L::load(&pad[x + 4..])) }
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
unsafe fn rows5<T: Px, L: Lane<T>>(s: &Plane<T>, d: &mut PlaneMut<T>, y0: usize) {
    let (w, strip) = (d.width(), STRIP * L::N);
    let mut pads = vec![T::default(); 4 * (strip + K - 1)];
    let mut tail = vec![T::default(); L::N];
    let mut windows: Vec<Window<L>> = Vec::with_capacity(STRIP);
    for x0 in (0..w).step_by(strip) {
        let sw = strip.min(w - x0);
        let len = sw.div_ceil(L::N) * L::N + K - 1;
        let (p0, rest) = pads.split_at_mut(strip + K - 1);
        let (p1, rest) = rest.split_at_mut(strip + K - 1);
        let (p2, p3) = rest.split_at_mut(strip + K - 1);
        let (p0, p1, p2, p3) = (&mut p0[..len], &mut p1[..len], &mut p2[..len], &mut p3[..len]);
        for (k, p) in [&mut *p0, &mut *p1, &mut *p2, &mut *p3].into_iter().enumerate() {
            pad_strip(s, y0 as isize - 2 + k as isize, x0, p);
        }
        windows.clear();
        for x in (0..sw).step_by(L::N) {
            let current = unsafe { sorted5::<T, L>(p2, x) };
            windows.push(unsafe { Window { above2: sorted5(p0, x), current, below: sorted5(p3, x), upper: merge5(sorted5(p1, x), current) } });
        }
        for y in (0..d.height()).step_by(2) {
            let sy = (y0 + y) as isize;
            pad_strip(s, sy + 2, x0, p0);
            pad_strip(s, sy + 3, x0, p1);
            let two = y + 1 < d.height();
            for (i, win) in windows.iter_mut().enumerate() {
                let x = i * L::N;
                let (below2, below3) = unsafe { (sorted5::<T, L>(p0, x), sorted5::<T, L>(p1, x)) };
                let lower = merge5(win.below, below2);
                let sel = ranks7to12(win.upper, lower);
                put(rank12(&sel, &win.above2), &mut d.row_mut(y)[x0..x0 + sw], x, &mut tail);
                if two {
                    put(rank12(&sel, &below3), &mut d.row_mut(y + 1)[x0..x0 + sw], x, &mut tail);
                }
                *win = Window { above2: win.current, current: below2, below: below3, upper: lower };
            }
        }
    }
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
