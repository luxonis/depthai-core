// Ported from OpenCV 4.11.0 modules/core/src/arithm.simd.hpp, modules/core/src/copy.cpp, modules/core/src/count_non_zero.simd.hpp, modules/core/src/minmax.cpp, modules/core/src/matrix_operations.cpp, modules/core/src/mathfuncs.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{array, channels, dst, elem, export, no_overlap, require, src, values_mut, DaiImage, Elem, Error, Pixel, Result};
use crate::num::SaturateCast;
use crate::plane::PlaneMut;
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_BYTE: f64 = 0.15;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_BYTE: f64 = 0.05;

export! {
    fn dai_arith_bitwise(a: *const DaiImage, b: *const DaiImage, dst_img: *const DaiImage, op: i32) {
        if !matches!(op, 0 | 1 | 3) || (op == 3) != b.is_null() {
            return Err(Error::Arg);
        }
        let (pa, mut pd) = (src::<u8>(a, 1)?, dst::<u8>(dst_img, 1)?);
        require(pa.width() == pd.width() && pa.height() == pd.height())?;
        if op == 3 {
            no_overlap(&[pd.byte_range()], &[pa.byte_range()])?;
            return rows(&mut pd, |o, y| simd::dispatch(#[inline(always)] || o.iter_mut().zip(pa.row(y)).for_each(|(o, &x)| *o = !x)));
        }
        let pb = src::<u8>(b, 1)?;
        require(pb.width() == pa.width() && pb.height() == pa.height())?;
        no_overlap(&[pd.byte_range()], &[pa.byte_range(), pb.byte_range()])?;
        if op == 0 {
            rows(&mut pd, |o, y| simd::dispatch(#[inline(always)] || o.iter_mut().zip(pa.row(y)).zip(pb.row(y)).for_each(|((o, &x), &y)| *o = x & y)))
        } else {
            rows(&mut pd, |o, y| simd::dispatch(#[inline(always)] || o.iter_mut().zip(pa.row(y)).zip(pb.row(y)).for_each(|((o, &x), &y)| *o = x | y)))
        }
    }

    fn dai_arith_set(dst_img: *const DaiImage, value: *const f64, mask: *const DaiImage) {
        let v: [f64; 4] = array(value)?;
        if !mask.is_null() {
            let (mut d, m) = (dst::<f32>(dst_img, 1)?, src::<u8>(mask, 1)?);
            require(m.width() == d.width() && m.height() == d.height())?;
            no_overlap(&[d.byte_range()], &[m.byte_range()])?;
            let x = v[0] as f32;
            let work = par::serial((d.width() * d.height() * 4) as f64 * NS_PER_BYTE);
            par::rows_mut(&mut d, 1, work, |mut band, r| {
                for y in 0..band.height() {
                    let (o, k) = (band.row_mut(y), m.row(r.start + y));
                    simd::dispatch(#[inline(always)] || o.iter_mut().zip(k).for_each(|(o, &k)| *o = if k != 0 { x } else { *o }));
                }
            });
            return Ok(());
        }
        let ch = channels(dst_img)?;
        if ch > 4 && v.iter().any(|&x| x != v[0]) {
            return Err(Error::Arg);
        }
        match elem(dst_img)? {
            Elem::U8 => set::<u8>(dst::<u8>(dst_img, ch)?, v),
            Elem::U16 => set::<u16>(dst::<u16>(dst_img, ch)?, v),
            Elem::F32 => set::<f32>(dst::<f32>(dst_img, ch)?, v),
            _ => Err(Error::Type),
        }
    }

    fn dai_arith_copy_masked(src_img: *const DaiImage, dst_img: *const DaiImage, mask: *const DaiImage) {
        let ch = channels(src_img)?;
        if ch != 1 && ch != 3 {
            return Err(Error::Type);
        }
        let (s, mut d, m) = (src::<u8>(src_img, ch)?, dst::<u8>(dst_img, ch)?, src::<u8>(mask, 1)?);
        require(s.width() == d.width() && s.height() == d.height() && m.width() == d.width() && m.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range(), m.byte_range()])?;
        rows(&mut d, |o, y| {
            let (i, m) = (s.row(y), m.row(y));
            if ch == 1 {
                simd::dispatch(#[inline(always)] || copy_row::<1>(o, i, m))
            } else {
                let k = super::neon::copy_px3(o, i, m);
                simd::dispatch(#[inline(always)] || copy_row::<3>(&mut o[3 * k..], &i[3 * k..], &m[k..]))
            }
        })
    }

    fn dai_arith_count_nonzero(src_img: *const DaiImage, count: *mut u64) {
        let s = src::<u8>(src_img, 1)?;
        values_mut(count, 1)?[0] = (0..s.height()).map(|y| s.row(y).iter().filter(|&&v| v != 0).count() as u64).sum();
        Ok(())
    }

    fn dai_arith_reduce_max_rows(src_img: *const DaiImage, dst_img: *const DaiImage) {
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<u8>(dst_img, 1)?);
        require(d.width() == s.width() && d.height() == 1)?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let o = d.row_mut(0);
        o.copy_from_slice(s.row(0));
        for y in 1..s.height() {
            simd::dispatch(
                #[inline(always)]
                || o.iter_mut().zip(s.row(y)).for_each(|(o, &v)| *o = (*o).max(v)),
            );
        }
        Ok(())
    }

    fn dai_arith_patch_nans(img: *const DaiImage, value: f64) {
        let mut d = dst::<f32>(img, 1)?;
        let v = value as f32;
        for y in 0..d.height() {
            let row = d.row_mut(y);
            simd::dispatch(
                #[inline(always)]
                || row.iter_mut().for_each(|x| *x = if x.to_bits() & 0x7fff_ffff > 0x7f80_0000 { v } else { *x }),
            );
        }
        Ok(())
    }
}

fn rows(d: &mut PlaneMut<u8>, f: impl Fn(&mut [u8], usize) + Sync) -> Result {
    let work = par::serial((d.width() * d.height() * d.channels()) as f64 * NS_PER_BYTE);
    par::rows_mut(d, 1, work, |mut band, r| {
        for y in 0..band.height() {
            f(band.row_mut(y), r.start + y);
        }
    });
    Ok(())
}

fn set<T: Pixel>(mut d: PlaneMut<T>, v: [f64; 4]) -> Result
where
    f64: SaturateCast<T>,
{
    let (ch, es) = (d.channels(), std::mem::size_of::<T>());
    let px: Vec<T> = (0..ch).map(|c| v[c.min(3)].sat()).collect();
    let pat = unsafe { std::slice::from_raw_parts(px.as_ptr() as *const u8, ch * es) };
    let work = par::serial((d.width() * d.height() * ch * es) as f64 * NS_PER_BYTE);
    let mut b = unsafe { PlaneMut::from_raw(d.as_mut_ptr() as *mut u8, d.stride() * es as isize, d.width(), d.height(), ch * es) };
    par::rows_mut(&mut b, 1, work, |mut band, _| {
        for y in 0..band.height() {
            let row = band.row_mut(y);
            if pat.iter().all(|&x| x == pat[0]) {
                row.fill(pat[0]);
            } else {
                row.chunks_exact_mut(pat.len()).for_each(|p| p.copy_from_slice(pat));
            }
        }
    });
    Ok(())
}

#[inline(always)]
fn copy_row<const PX: usize>(o: &mut [u8], i: &[u8], m: &[u8]) {
    const N: usize = 512;
    let mut keep = [0u8; N * 4];
    for ((o, i), m) in o.chunks_mut(N * PX).zip(i.chunks(N * PX)).zip(m.chunks(N)) {
        let k = &mut keep[..m.len() * PX];
        for (k, &m) in k.chunks_exact_mut(PX).zip(m) {
            k.fill(if m != 0 { 0xff } else { 0 });
        }
        for ((o, &i), &k) in o.iter_mut().zip(i).zip(k.iter()) {
            *o = (i & k) | (*o & !k);
        }
    }
}
