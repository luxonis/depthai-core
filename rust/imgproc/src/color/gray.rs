// Ported from OpenCV 4.11.0 modules/imgproc/src/color_rgb.simd.hpp, license: notices/opencv-derived-LICENSE

use super::yuv2rgb::{gray, BY, GRAY_SHIFT, GY, RY};
use crate::abi::{channels, dst, elem, export, no_overlap, require, src, values, DaiImage, Elem, Error, Result};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 0.3;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.15;

export! {
    fn dai_color_bgr_to_gray(src_imgs: *const DaiImage, n_src: i32, dst_img: *const DaiImage, flags: i32) {
        let rgb = flags & 2 != 0;
        match n_src {
            3 => {
                let v = values(src_imgs, 3)?;
                let p: [Plane<u8>; 3] = [src::<u8>(&v[0], 1)?, src::<u8>(&v[1], 1)?, src::<u8>(&v[2], 1)?];
                let mut d = dst::<u8>(dst_img, 1)?;
                require(p.iter().all(|q| q.width() == d.width() && q.height() == d.height()))?;
                no_overlap(&[d.byte_range()], &p.map(|q| q.byte_range()))?;
                planar(p, &mut d);
                Ok(())
            }
            1 => {
                let cn = channels(src_imgs)?;
                if cn != 3 && cn != 4 {
                    return Err(Error::Type);
                }
                if elem(src_imgs)? == Elem::U16 {
                    interleaved(src::<u16>(src_imgs, cn)?, dst::<u16>(dst_img, 1)?, cn, rgb, gray16)
                } else {
                    interleaved(src::<u8>(src_imgs, cn)?, dst::<u8>(dst_img, 1)?, cn, rgb, |b, g, r| gray(r, g, b))
                }
            }
            _ => Err(Error::Arg),
        }
    }
}

#[inline(always)]
fn gray16(b: u16, g: u16, r: u16) -> u16 {
    ((b as u32 * BY + g as u32 * GY + r as u32 * RY + (1 << (GRAY_SHIFT - 1))) >> GRAY_SHIFT) as u16
}

fn interleaved<T: crate::abi::Pixel>(s: Plane<T>, mut d: PlaneMut<T>, cn: usize, rgb: bool, f: impl Fn(T, T, T) -> T + Sync + Copy) -> Result {
    require(s.width() == d.width() && s.height() == d.height())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    let bytes = d.width() * d.height() * (cn + 1) * std::mem::size_of::<T>();
    let work = (d.width() * d.height()) as f64 * NS_PER_PX * std::mem::size_of::<T>() as f64;
    par::rows_mem_mut(&mut d, 1, work, bytes, |mut band, r| {
        simd::dispatch(
            #[inline(always)]
            || {
                for j in 0..band.height() {
                    let (sr, dr) = (s.row(r.start + j), band.row_mut(j));
                    let done = if cn == 3 { fast3(sr, dr, rgb) } else { 0 };
                    let (sr, dr) = (&sr[cn * done..], &mut dr[done..]);
                    match (cn, rgb) {
                        (3, false) => row::<T, 3, 0>(sr, dr, f),
                        (3, true) => row::<T, 3, 2>(sr, dr, f),
                        (_, false) => row::<T, 4, 0>(sr, dr, f),
                        (_, true) => row::<T, 4, 2>(sr, dr, f),
                    }
                }
            },
        )
    });
    Ok(())
}

#[inline(always)]
fn row<T: Copy, const CN: usize, const BIDX: usize>(s: &[T], d: &mut [T], f: impl Fn(T, T, T) -> T) {
    for (p, o) in s.chunks_exact(CN).zip(d.iter_mut()) {
        *o = f(p[BIDX], p[1], p[2 - BIDX]);
    }
}

fn planar(p: [Plane<u8>; 3], d: &mut PlaneMut<u8>) {
    let bytes = d.width() * d.height() * 4;
    let work = (d.width() * d.height()) as f64 * NS_PER_PX;
    par::rows_mem_mut(d, 1, work, bytes, |mut band, r| {
        simd::dispatch(
            #[inline(always)]
            || {
                for j in 0..band.height() {
                    let [b, g, rr] = p.map(|q| q.row(r.start + j));
                    let dr = band.row_mut(j);
                    let done = fast_planar([b, g, rr], dr);
                    for (((o, &b), &g), &r) in dr.iter_mut().zip(b).zip(g).zip(rr).skip(done) {
                        *o = gray(r, g, b);
                    }
                }
            },
        )
    });
}

#[inline(always)]
fn fast3<T>(s: &[T], d: &mut [T], rgb: bool) -> usize {
    if std::mem::size_of::<T>() != 1 {
        return 0;
    }
    let (s, d) = unsafe { (std::slice::from_raw_parts(s.as_ptr() as *const u8, s.len()), std::slice::from_raw_parts_mut(d.as_mut_ptr() as *mut u8, d.len())) };
    assert!(s.len() >= 3 * d.len());
    #[cfg(target_arch = "x86_64")]
    if simd::level() >= simd::AVX2 {
        return unsafe { avx2::interleaved(s, d, rgb) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::interleaved(s, d, rgb) };
    }
    #[allow(unreachable_code)]
    0
}

#[inline(always)]
fn fast_planar(p: [&[u8]; 3], d: &mut [u8]) -> usize {
    assert!(p.iter().all(|r| r.len() >= d.len()));
    #[cfg(target_arch = "x86_64")]
    if simd::level() >= simd::AVX2 {
        return unsafe { avx2::planar(p, d) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::planar(p, d) };
    }
    #[allow(unreachable_code)]
    0
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use crate::color::x86::{gray, load3};
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    pub unsafe fn interleaved(s: &[u8], d: &mut [u8], rgb: bool) -> usize {
        let n = d.len() / 32 * 32;
        for x in (0..n).step_by(32) {
            unsafe {
                let [c0, g, c2] = load3(s.as_ptr().add(3 * x));
                let (b, r) = if rgb { (c2, c0) } else { (c0, c2) };
                _mm256_storeu_si256(d.as_mut_ptr().add(x) as *mut __m256i, gray(r, g, b));
            }
        }
        n
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn planar(p: [&[u8]; 3], d: &mut [u8]) -> usize {
        let n = d.len() / 32 * 32;
        for x in (0..n).step_by(32) {
            unsafe {
                let [b, g, r]: [__m256i; 3] = crate::simd::array(|k| _mm256_loadu_si256(p[k].as_ptr().add(x) as *const __m256i));
                _mm256_storeu_si256(d.as_mut_ptr().add(x) as *mut __m256i, gray(r, g, b));
            }
        }
        n
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use crate::color::neon::gray16;
    use std::arch::aarch64::*;

    #[target_feature(enable = "neon")]
    pub unsafe fn interleaved(s: &[u8], d: &mut [u8], rgb: bool) -> usize {
        let n = d.len() / 16 * 16;
        for x in (0..n).step_by(16) {
            unsafe {
                let v = vld3q_u8(s.as_ptr().add(3 * x));
                let (b, r) = if rgb { (v.2, v.0) } else { (v.0, v.2) };
                vst1q_u8(d.as_mut_ptr().add(x), gray16(r, v.1, b));
            }
        }
        n
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn planar(p: [&[u8]; 3], d: &mut [u8]) -> usize {
        let n = d.len() / 16 * 16;
        for x in (0..n).step_by(16) {
            unsafe {
                let [b, g, r] = p.map(|q| vld1q_u8(q.as_ptr().add(x)));
                vst1q_u8(d.as_mut_ptr().add(x), gray16(r, g, b));
            }
        }
        n
    }
}
