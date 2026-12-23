// Ported from OpenCV 4.11.0 modules/imgproc/src/box_filter.simd.hpp, modules/imgproc/src/box_filter.dispatch.cpp, modules/imgproc/src/filter.simd.hpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, zeros, DaiImage, Error};
use crate::border::{self, Border};
use crate::plane::PlaneMut;

export! {
    fn dai_filter_box_f32(img: *const DaiImage, ksize: i32) {
        let mut d = dst::<f32>(img, 1)?;
        if ksize < 1 || ksize % 2 == 0 {
            return Err(Error::Arg);
        }
        let (k, w) = (ksize as usize, d.width());
        let (mut ext, mut xtab, mut ring, mut sum) = (zeros(w + k - 1)?, zeros(w + k - 1)?, zeros(k.checked_mul(w).ok_or(Error::Size)?)?, zeros(w)?);
        blur(&mut d, k, &mut ext, &mut xtab, &mut ring, &mut sum);
        Ok(())
    }
}

#[inline(always)]
fn blur(d: &mut PlaneMut<f32>, k: usize, ext: &mut [f32], xtab: &mut [u32], ring: &mut [f64], sum: &mut [f64]) {
    let w = d.width();
    let scale = 1.0 / (k * k) as f64;
    let a = (k / 2) as i32;
    for (x, t) in xtab.iter_mut().enumerate() {
        *t = border::interpolate(x as i32 - a, w as i32, Border::Replicate) as u32;
    }
    for j in 0..k as i32 - 1 {
        fill(d, j, a, k, xtab, ext, ring);
        let slot = j as usize % k;
        for (sm, &v) in sum.iter_mut().zip(&ring[slot * w..(slot + 1) * w]) {
            *sm += v;
        }
    }
    for y in 0..d.height() {
        fill(d, (y + k - 1) as i32, a, k, xtab, ext, ring);
        let (p, m) = ((y + k - 1) % k, y % k);
        let (rp, rm) = (&ring[p * w..(p + 1) * w], &ring[m * w..(m + 1) * w]);
        let out = d.row_mut(y);
        for x in 0..w {
            let s0 = sum[x] + rp[x];
            out[x] = (s0 * scale) as f32;
            sum[x] = s0 - rm[x];
        }
    }
}

#[inline(always)]
fn fill(d: &PlaneMut<f32>, j: i32, a: i32, k: usize, xtab: &[u32], ext: &mut [f32], ring: &mut [f64]) {
    let w = d.width();
    let src = d.row(border::interpolate(j - a, d.height() as i32, Border::Replicate) as usize);
    for (e, &x) in ext.iter_mut().zip(xtab) {
        *e = src[x as usize];
    }
    let slot = j as usize % k;
    row_sum(ext, k, &mut ring[slot * w..(slot + 1) * w]);
}

#[inline(always)]
fn row_sum(ext: &[f32], k: usize, out: &mut [f64]) {
    let w = out.len();
    let e = |i: usize| ext[i] as f64;
    match k {
        3 => {
            for (i, o) in out.iter_mut().enumerate() {
                *o = e(i) + e(i + 1) + e(i + 2);
            }
        }
        5 => {
            for (i, o) in out.iter_mut().enumerate() {
                *o = e(i) + e(i + 1) + e(i + 2) + e(i + 3) + e(i + 4);
            }
        }
        _ => {
            let mut s = 0.0;
            for i in 0..k {
                s += e(i);
            }
            out[0] = s;
            for i in 0..w - 1 {
                s += e(i + k) - e(i);
                out[i + 1] = s;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kernel_sizes() {
        let (w, h) = (7, 5);
        let mut s: Vec<f32> = (0..w * h).map(|i| (i * 37 % 101) as f32).collect();
        let v = |s: &mut Vec<f32>, w: usize, h: usize| DaiImage {
            data: s.as_mut_ptr() as *mut u8,
            stride: (w * 4) as i64,
            width: w as i32,
            height: h as i32,
            elem: 6,
            channels: 1,
            reserved: [0; 6],
        };
        let sv = v(&mut s, w, h);
        let st = |k| unsafe { dai_filter_box_f32(&sv, k) };
        assert_eq!(st(40001), 0);
        assert_eq!(st(4), Error::Arg as i32);
        assert_eq!(st(-1), Error::Arg as i32);
        let wide = 1 << 20;
        let mut s = vec![0f32; wide];
        let sv = v(&mut s, wide, 1);
        assert_eq!(unsafe { dai_filter_box_f32(&sv, 32767) }, Error::Size as i32);
    }
}
