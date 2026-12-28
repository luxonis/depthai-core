use crate::abi::{dst, export, no_overlap, require, src, DaiImage};
use crate::{par, simd};

const MAX_SHIFT: usize = 2048;
#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 1.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.4;

export! {
    fn dai_depth_left_right_check(disparity: *const DaiImage, secondary: *const DaiImage, threshold: u32, right_to_left: i32) {
        let (mut d, s) = (dst::<u16>(disparity, 1)?, src::<u16>(secondary, 1)?);
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let t = threshold.wrapping_mul(16);
        let (w, lim, r2l) = (d.width(), t.min(0x8000).max(t.saturating_sub(0xFFFF_0000)) as u16, right_to_left != 0);
        let work = (w * d.height()) as f64 * NS_PER_PX;
        par::rows_mut(&mut d, 1, work, |mut band, rows| {
            let (mut padded, mut other) = (vec![0u16; w + 2 * w.min(MAX_SHIFT)], vec![0u16; w]);
            simd::dispatch(#[inline(always)] || for (i, y) in rows.enumerate() {
                check_row(band.row_mut(i), s.row(y), &mut padded, &mut other, lim, r2l);
            });
        });
        Ok(())
    }
}

#[inline(always)]
fn check_row(row: &mut [u16], secondary: &[u16], padded: &mut [u16], other: &mut [u16], lim: u16, r2l: bool) {
    let (w, pad) = (row.len(), (padded.len() - row.len()) / 2);
    padded[pad + 1..pad + w].copy_from_slice(&secondary[1..]);
    let p = pad as i16;
    if r2l {
        other.iter_mut().zip(row.iter()).for_each(|(o, &a)| *o = (a as i16 / 16).max(-p).min(p) as u16);
    } else {
        other.iter_mut().zip(row.iter()).for_each(|(o, &a)| *o = (a as i16 / 16).wrapping_neg().max(-p).min(p) as u16);
    }
    let at = unsafe { padded.as_ptr().add(pad) };
    let get = |x: usize, o: u16| unsafe { *at.add(x).offset(o as i16 as isize) };
    let mut quads = other.chunks_exact_mut(4);
    for (x, q) in (0..).step_by(4).zip(&mut quads) {
        let v: [u16; 4] = std::array::from_fn(|j| get(x + j, q[j]));
        q.copy_from_slice(&v);
    }
    let rest = quads.into_remainder();
    for (x, o) in (w - rest.len()..).zip(rest) {
        *o = get(x, *o);
    }
    for (a, &b) in row.iter_mut().zip(other.iter()) {
        let (x, y) = (*a as i16, b as i16);
        let half = (x & y).wrapping_add((x ^ y) >> 1);
        let mean = half.wrapping_add((x ^ y) & (half >> 15) & 1);
        *a = if x.abs_diff(y) < lim { mean as u16 } else { 0 };
    }
}
