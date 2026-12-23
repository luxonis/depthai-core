// Ported from OpenCV 4.11.0 modules/imgproc/src/deriv.cpp, modules/imgproc/src/filter.simd.hpp, modules/core/src/mathfuncs_core.simd.hpp, license: notices/opencv-derived-LICENSE

use super::flanes::FLane;
use super::sep::{self, ColOp, Kernel};
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};
use crate::border::{self, Border};
use crate::par;
use crate::plane::{Plane, PlaneMut};

const MAX_K: usize = 31;
const MAX_INT: usize = 9;

#[cfg(target_arch = "aarch64")]
const NS_PER_TAP: [f64; 2] = [0.085, 0.15];
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_TAP: [f64; 2] = [0.12, 0.1];

export! {
    fn dai_filter_sobel_magnitude(src_img: *const DaiImage, dst_img: *const DaiImage, ksize: i32) {
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<f32>(dst_img, 1)?);
        check(&s, &d, ksize)?;
        let (kx, ky) = (Kernels::new(1, 0, ksize), Kernels::new(0, 1, ksize));
        run(&s, &mut d, &kx, &ky);
        Ok(())
    }
}

fn check(s: &Plane<u8>, d: &PlaneMut<f32>, ksize: i32) -> crate::abi::Result {
    require(s.width() == d.width() && s.height() == d.height())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    if ksize <= 0 || (ksize % 2 == 1 && ksize <= MAX_K as i32) {
        Ok(())
    } else {
        Err(Error::Arg)
    }
}

#[derive(Clone, Copy)]
pub struct Kernels {
    pub kx: [i32; MAX_K],
    pub nx: usize,
    pub ky: [i32; MAX_K],
    pub ny: usize,
    gx: bool,
}

impl Kernels {
    pub fn new(dx: usize, dy: usize, ksize: i32) -> Kernels {
        let gx = dx > 0;
        if ksize <= 0 {
            return Kernels { kx: scharr(dx), nx: 3, ky: scharr(dy), ny: 3, gx };
        }
        let k = ksize as usize;
        let nx = if k == 1 && dx > 0 { 3 } else { k };
        let ny = if k == 1 && dy > 0 { 3 } else { k };
        Kernels { kx: taps(dx, nx), nx, ky: taps(dy, ny), ny, gx }
    }

    fn integer(&self) -> bool {
        let l1 = |k: &[i32]| k.iter().map(|v| v.unsigned_abs() as u64).sum::<u64>();
        255 * l1(&self.kx[..self.nx]) * l1(&self.ky[..self.ny]) < 1 << 24
    }

    fn row_kernel(&self) -> Kernel {
        Kernel::new(&self.kx[..self.nx].iter().map(|&v| v as f32).collect::<Vec<_>>())
    }

    fn col_kernel(&self) -> Kernel {
        Kernel::new(&self.ky[..self.ny].iter().map(|&v| v as f32).collect::<Vec<_>>())
    }
}

fn scharr(order: usize) -> [i32; MAX_K] {
    let mut k = [0; MAX_K];
    k[..3].copy_from_slice(if order == 0 { &[3, 10, 3] } else { &[-1, 0, 1] });
    k
}

fn taps(order: usize, ksize: usize) -> [i32; MAX_K] {
    let mut k = [0i32; MAX_K + 1];
    k[0] = 1;
    for _ in 0..ksize - order - 1 {
        let mut old = k[0];
        for j in 1..=ksize {
            let new = k[j] + k[j - 1];
            k[j - 1] = old;
            old = new;
        }
    }
    for _ in 0..order {
        let mut old = -k[0];
        for j in 1..=ksize {
            let new = k[j - 1] - k[j];
            k[j - 1] = old;
            old = new;
        }
    }
    std::array::from_fn(|i| k[i])
}

fn run(s: &Plane<u8>, d: &mut PlaneMut<f32>, first: &Kernels, second: &Kernels) {
    let both = [*first, *second];
    let ks = &both[..];
    let taps: usize = ks.iter().map(|k| k.nx + k.ny).sum();
    let px = (d.width() * d.height()) as f64;
    if ks.iter().all(Kernels::integer) {
        let work = px * taps as f64 * NS_PER_TAP[0];
        par::rows_mut(d, 1, work, |mut band, r| band_int(s, &mut band, r.start, ks));
    } else {
        let work = px * NS_PER_TAP[1];
        float_pass(s, d, first, false, work * (first.nx + first.ny) as f64);
        float_pass(s, d, second, true, work * (second.nx + second.ny) as f64);
    }
}

fn float_pass(s: &Plane<u8>, d: &mut PlaneMut<f32>, k: &Kernels, magnitude: bool, work: f64) {
    let col = Column { k: k.col_kernel(), gx: k.gx, magnitude };
    sep::run(s, d, &k.row_kernel(), k.ny, &col, work);
}

struct Column {
    k: Kernel,
    gx: bool,
    magnitude: bool,
}

impl ColOp<f32> for Column {
    #[inline(always)]
    unsafe fn apply<L: FLane>(&self, rows: &[&[f32]], out: &mut [f32]) {
        let h = self.k.n / 2;
        let k = &self.k.k[h..self.k.n];
        let mut acc = [0f32; BLOCK];
        for (b, o) in out.chunks_mut(BLOCK).enumerate() {
            let (x, len) = (b * BLOCK, o.len());
            let acc = &mut acc[..len];
            if self.gx {
                for (a, &r) in acc.iter_mut().zip(&rows[h][x..x + len]) {
                    *a = k[0] * r;
                }
            } else {
                acc.fill(0.0);
            }
            for j in 1..=h {
                let (p, m) = (&rows[h + j][x..x + len], &rows[h - j][x..x + len]);
                if self.gx {
                    for ((a, &p), &m) in acc.iter_mut().zip(p).zip(m) {
                        *a += k[j] * (p + m);
                    }
                } else {
                    for ((a, &p), &m) in acc.iter_mut().zip(p).zip(m) {
                        *a += k[j] * (p - m);
                    }
                }
            }
            for (o, &y) in o.iter_mut().zip(acc.iter()) {
                *o = if self.magnitude { (*o * *o + y * y).sqrt() } else { y };
            }
        }
    }
}

#[inline(always)]
fn ring_rows<'a>(ring: &'a [u16], slots: &[usize; MAX_INT], ny: usize, w: usize) -> [&'a [u16]; MAX_INT] {
    crate::simd::array(|t| if t < ny { &ring[slots[t]..slots[t] + w] } else { &[] })
}

#[inline(always)]
fn band_int(s: &Plane<u8>, d: &mut PlaneMut<f32>, y0: usize, ks: &[Kernels]) {
    let (w, h) = (s.width(), s.height() as i32);
    let rad = ks.iter().map(|k| k.nx / 2).max().unwrap_or(0);
    let mut pad = vec![0u16; w + 2 * rad];
    let mut ring = vec![0u16; ks.len() * MAX_INT * w];
    let mut tags = [[i32::MIN; MAX_INT]; 2];
    let mut slots = [[0usize; MAX_INT]; 2];
    for y in 0..d.height() {
        let sy = (y0 + y) as i32;
        for (i, k) in ks.iter().enumerate() {
            let ry = (k.ny / 2) as i32;
            for t in 0..k.ny {
                let row = border::interpolate(sy - ry + t as i32, h, Border::Reflect101);
                let slot = row as usize % k.ny;
                let at = (i * MAX_INT + slot) * w;
                slots[i][t] = at;
                if tags[i][slot] != row {
                    tags[i][slot] = row;
                    pad_row(s.row(row as usize), &mut pad, rad);
                    let off = rad - k.nx / 2;
                    row_pass(&pad[off..off + w + k.nx - 1], &k.kx[..k.nx], k.gx, &mut ring[at..at + w]);
                }
            }
        }
        let (a, b) = (&ks[0], &ks[1]);
        let (ra, rb) = (ring_rows(&ring, &slots[0], a.ny, w), ring_rows(&ring, &slots[1], b.ny, w));
        let out = d.row_mut(y);
        let (mut ga, mut gb) = ([0i32; BLOCK], [0i32; BLOCK]);
        for (x0, o) in (0..w).step_by(BLOCK).zip(out.chunks_mut(BLOCK)) {
            let len = o.len();
            col_block(&ra[..a.ny], &a.ky[..a.ny], a.gx, x0, &mut ga[..len]);
            col_block(&rb[..b.ny], &b.ky[..b.ny], b.gx, x0, &mut gb[..len]);
            for ((o, &gx), &gy) in o.iter_mut().zip(&ga[..len]).zip(&gb[..len]) {
                let (x, y) = (gx as f32, gy as f32);
                *o = (x * x + y * y).sqrt();
            }
        }
    }
}

const BLOCK: usize = 64;

#[inline(always)]
fn pad_row(row: &[u8], pad: &mut [u16], rad: usize) {
    let w = row.len() as i32;
    for (o, &v) in pad[rad..rad + row.len()].iter_mut().zip(row) {
        *o = v as u16;
    }
    for j in 0..rad as i32 {
        pad[j as usize] = row[border::interpolate(j - rad as i32, w, Border::Reflect101) as usize] as u16;
        pad[rad + row.len() + j as usize] = row[border::interpolate(w + j, w, Border::Reflect101) as usize] as u16;
    }
}

#[inline(always)]
fn row_pass(pad: &[u16], k: &[i32], anti: bool, out: &mut [u16]) {
    let (c, w) = (k.len() / 2, out.len());
    if anti {
        out.fill(0);
    } else {
        let f = k[c] as u16;
        for (o, &v) in out.iter_mut().zip(&pad[c..c + w]) {
            *o = f.wrapping_mul(v);
        }
    }
    for j in 1..=c {
        let (f, p, m) = (k[c + j] as u16, &pad[c + j..c + j + w], &pad[c - j..c - j + w]);
        if anti {
            for ((o, &p), &m) in out.iter_mut().zip(p).zip(m) {
                *o = o.wrapping_add(f.wrapping_mul(p.wrapping_sub(m)));
            }
        } else {
            for ((o, &p), &m) in out.iter_mut().zip(p).zip(m) {
                *o = o.wrapping_add(f.wrapping_mul(p.wrapping_add(m)));
            }
        }
    }
}

#[inline(always)]
fn col_block(rows: &[&[u16]], k: &[i32], gx: bool, x0: usize, acc: &mut [i32]) {
    let (c, len) = (rows.len() / 2, acc.len());
    if gx {
        let f = k[c];
        for (a, &v) in acc.iter_mut().zip(&rows[c][x0..x0 + len]) {
            *a = f * (v as i16 as i32);
        }
        for j in 1..=c {
            let (f, p, m) = (k[c + j], &rows[c + j][x0..x0 + len], &rows[c - j][x0..x0 + len]);
            for ((a, &p), &m) in acc.iter_mut().zip(p).zip(m) {
                *a += f * (p as i16 as i32 + m as i16 as i32);
            }
        }
    } else {
        acc.fill(0);
        for j in 1..=c {
            let (f, p, m) = (k[c + j], &rows[c + j][x0..x0 + len], &rows[c - j][x0..x0 + len]);
            for ((a, &p), &m) in acc.iter_mut().zip(p).zip(m) {
                *a += f * (p as i32 - m as i32);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::abi::Pixel;

    fn view<T: Pixel>(v: &mut [T], w: usize, h: usize) -> DaiImage {
        DaiImage {
            data: v.as_mut_ptr() as *mut u8,
            stride: (w * size_of::<T>()) as i64,
            width: w as i32,
            height: h as i32,
            elem: T::ELEM as u8,
            channels: 1,
            reserved: [0; 6],
        }
    }

    #[test]
    fn sizes() {
        let (mut s, mut d) = (vec![7u8; 12], vec![0f32; 12]);
        let (sv, dv) = (view(&mut s, 4, 3), view(&mut d, 4, 3));
        for k in [-7, -1, 0, 1, 3, 9, 11, 31] {
            assert_eq!(unsafe { dai_filter_sobel_magnitude(&sv, &dv, k) }, 0, "{k}");
        }
        for k in [2, 8, 33, 35, i32::MAX] {
            assert_eq!(unsafe { dai_filter_sobel_magnitude(&sv, &dv, k) }, Error::Arg as i32, "{k}");
        }
    }
}
