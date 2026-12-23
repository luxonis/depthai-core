// Ported from OpenCV 4.11.0 modules/imgproc/src/filter.simd.hpp, modules/imgproc/src/filter.dispatch.cpp, license: notices/opencv-derived-LICENSE

use super::flanes::{self, FLane};
use crate::border::{self, Border};
use crate::par;
use crate::plane::{Plane, PlaneMut};

pub const MAX_TAPS: usize = 31;

#[derive(Clone, Copy)]
pub struct Kernel {
    pub k: [f32; MAX_TAPS],
    pub n: usize,
}

impl Kernel {
    pub fn new(taps: &[f32]) -> Self {
        let mut k = [0.0; MAX_TAPS];
        k[..taps.len()].copy_from_slice(taps);
        Kernel { k, n: taps.len() }
    }
}

pub trait ColOp<D>: Sync {
    unsafe fn apply<L: FLane>(&self, rows: &[&[f32]], out: &mut [D]);
}

pub fn run<D: Send + Sync>(src: &Plane<u8>, dst: &mut PlaneMut<D>, kx: &Kernel, ky: usize, col: &impl ColOp<D>, work_ns: f64) {
    par::rows_mut(dst, 1, work_ns, |mut band, r| {
        #[cfg(target_arch = "x86_64")]
        if crate::simd::level() >= crate::simd::AVX512 {
            return unsafe {
                crate::simd::avx512(
                    #[inline(always)]
                    || band_rows::<_, flanes::Avx512>(src, &mut band, r.start, kx, ky, col),
                )
            };
        }
        #[cfg(target_arch = "x86_64")]
        if crate::simd::level() >= crate::simd::AVX2 {
            return unsafe {
                crate::simd::avx2(
                    #[inline(always)]
                    || band_rows::<_, flanes::Avx>(src, &mut band, r.start, kx, ky, col),
                )
            };
        }
        unsafe { band_rows::<_, flanes::Base>(src, &mut band, r.start, kx, ky, col) }
    });
}

#[inline(always)]
unsafe fn band_rows<D, L: FLane>(src: &Plane<u8>, dst: &mut PlaneMut<D>, y0: usize, kx: &Kernel, kh: usize, col: &impl ColOp<D>) {
    let (w, h, half) = (dst.width(), src.height(), kx.n / 2);
    let reflect = |i: usize, half: usize, len: usize| border::interpolate(i as i32 - half as i32, len as i32, Border::Reflect101) as usize;
    let edge: Vec<(usize, usize)> = (0..half).chain(half + w..w + 2 * half).map(|i| (i, reflect(i, half, w))).collect();
    let mut ext = vec![0u8; w + 2 * half];
    let mut ring = vec![0f32; w * kh];
    let mut tags = [usize::MAX; MAX_TAPS];
    let mut slots = [0usize; MAX_TAPS];
    for y in 0..dst.height() {
        for (k, slot) in slots.iter_mut().enumerate().take(kh) {
            let sy = reflect(y0 + y + k, kh / 2, h);
            *slot = sy % kh;
            if tags[*slot] != sy {
                tags[*slot] = sy;
                let srow = src.row(sy);
                ext[half..half + w].copy_from_slice(srow);
                edge.iter().for_each(|&(i, x)| ext[i] = srow[x]);
                unsafe { row_u8::<L>(kx, &ext, &mut ring[*slot * w..(*slot + 1) * w]) };
            }
        }
        let rows: [&[f32]; MAX_TAPS] = crate::simd::array(|k| if k < kh { &ring[slots[k] * w..(slots[k] + 1) * w] } else { &[] });
        unsafe { col.apply::<L>(&rows[..kh], dst.row_mut(y)) };
    }
}

#[inline(always)]
pub fn store_u8(v: f32) -> u8 {
    crate::num::round_even_f32(v) as u8
}

#[inline(always)]
unsafe fn row_u8<L: FLane>(k: &Kernel, ext: &[u8], out: &mut [f32]) {
    const CHUNK: usize = 256;
    let n = out.len();
    assert!(ext.len() >= n + k.n - 1 && k.n <= MAX_TAPS);
    let mut taps = [unsafe { L::splat(0.0) }; MAX_TAPS];
    for (t, &v) in taps.iter_mut().zip(&k.k[..k.n]) {
        *t = unsafe { L::splat(v) };
    }
    let mut f = [0f32; CHUNK + MAX_TAPS];
    for x0 in (0..n).step_by(CHUNK) {
        let len = CHUNK.min(n - x0);
        let src = &ext[x0..x0 + len + k.n - 1];
        for (d, &v) in f.iter_mut().zip(src) {
            *d = v as f32;
        }
        let (e, o) = (f.as_ptr(), out[x0..].as_mut_ptr());
        let mut x = 0;
        while x + L::N <= len {
            unsafe {
                let mut s = taps[0].mul(L::ld(e.add(x)));
                #[allow(clippy::needless_range_loop, reason = "the enumerate-take-skip chain stays a call in the SIMD body")]
                for j in 1..k.n {
                    s = s.add(taps[j].mul(L::ld(e.add(x + j))));
                }
                s.st(o.add(x));
            }
            x += L::N;
        }
        for i in x..len {
            let mut s = k.k[0] * f[i];
            for j in 1..k.n {
                s += k.k[j] * f[i + j];
            }
            out[x0 + i] = s;
        }
    }
}

pub struct ColU8(pub Kernel);

impl ColOp<u8> for ColU8 {
    #[inline(always)]
    unsafe fn apply<L: FLane>(&self, rows: &[&[f32]], out: &mut [u8]) {
        let (k, n, h) = (&self.0, out.len(), self.0.n / 2);
        assert!(rows.len() == k.n && rows.iter().all(|r| r.len() >= n));
        let mut taps = [unsafe { L::splat(0.0) }; MAX_TAPS];
        let mut ptrs = [std::ptr::null::<f32>(); MAX_TAPS];
        for (t, &v) in taps.iter_mut().zip(&k.k[h..=2 * h]) {
            *t = unsafe { L::splat(v) };
        }
        for (p, r) in ptrs.iter_mut().zip(rows) {
            *p = r.as_ptr();
        }
        let o = out.as_mut_ptr();
        let mut x = 0;
        while x + L::N <= n {
            unsafe {
                let mut s = taps[0].mul(L::ld(ptrs[h].add(x)));
                for j in 1..=h {
                    s = s.add(taps[j].mul(L::ld(ptrs[h + j].add(x)).add(L::ld(ptrs[h - j].add(x)))));
                }
                s.st_u8(o.add(x));
            }
            x += L::N;
        }
        for (i, v) in out.iter_mut().enumerate().skip(x) {
            let mut s = k.k[h] * rows[h][i];
            for j in 1..=h {
                s += k.k[h + j] * (rows[h + j][i] + rows[h - j][i]);
            }
            *v = store_u8(s);
        }
    }
}
