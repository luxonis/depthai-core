// Ported from OpenCV 4.11.0 modules/core/src/lut.cpp, modules/imgproc/src/colormap.cpp, license: notices/opencv-derived-LICENSE

use super::tables::COLORMAPS;
use crate::abi::{channels, dst, export, no_overlap, require, src, values, values_mut, DaiImage, Error};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 1.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.4;

export! {
    fn dai_lut_u8(src_img: *const DaiImage, dst_img: *const DaiImage, table: *const u8, table_len: u32) {
        let dch = channels(dst_img)?;
        if dch != 1 && dch != 3 {
            return Err(Error::Type);
        }
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<u8>(dst_img, dch)?);
        let t = values(table, table_len as usize)?;
        if t.len() != 256 * dch {
            return Err(Error::Arg);
        }
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        apply(s, &mut d, t);
        Ok(())
    }

    fn dai_lut_colormap(map: i32, rgb: i32, out: *mut u8) {
        let table = colormap(map, rgb).ok_or(Error::Arg)?;
        values_mut(out, 768)?.copy_from_slice(&table);
        Ok(())
    }
}

pub fn colormap(map: i32, rgb: i32) -> Option<[u8; 768]> {
    let mut t = *COLORMAPS.get(usize::try_from(map).ok()?)?;
    match rgb {
        0 => {}
        1 => t.chunks_exact_mut(3).for_each(|p| p.swap(0, 2)),
        _ => return None,
    }
    Some(t)
}

#[inline(always)]
pub(crate) fn paint3<S: Copy>(i: &[S], o: &mut [u8], color: impl Fn(S) -> u32) {
    let n8 = i.len() / 8 * 8;
    for (p, out) in i[..n8].chunks_exact(8).zip(o.chunks_exact_mut(24)) {
        let [c0, c1, c2, c3, c4, c5, c6, c7] = [0, 1, 2, 3, 4, 5, 6, 7].map(|k| color(p[k]) as u64);
        out[0..8].copy_from_slice(&(c0 | c1 << 24 | c2 << 48).to_le_bytes());
        out[8..16].copy_from_slice(&(c2 >> 16 | c3 << 8 | c4 << 32 | c5 << 56).to_le_bytes());
        out[16..24].copy_from_slice(&(c5 >> 8 | c6 << 16 | c7 << 40).to_le_bytes());
    }
    for (&v, out) in i[n8..].iter().zip(o[3 * n8..].chunks_exact_mut(3)) {
        out.copy_from_slice(&color(v).to_le_bytes()[..3]);
    }
}

fn apply(s: Plane<u8>, d: &mut PlaneMut<u8>, t: &[u8]) {
    let dch = d.channels();
    let work = (d.width() * d.height()) as f64 * NS_PER_PX;
    if dch == 1 {
        par::rows_mut(d, 1, work, |mut band, r| {
            for y in 0..band.height() {
                let (i, o) = (s.row(r.start + y), band.row_mut(y));
                simd::dispatch(
                    #[inline(always)]
                    || o.iter_mut().zip(i).for_each(|(o, &v)| *o = t[v as usize]),
                );
            }
        });
        return;
    }
    let colors: [u32; 256] = std::array::from_fn(|k| u32::from_le_bytes([t[3 * k], t[3 * k + 1], t[3 * k + 2], 0]));
    par::rows_mut(d, 1, work, |mut band, r| {
        for y in 0..band.height() {
            paint3(s.row(r.start + y), band.row_mut(y), |v: u8| colors[v as usize]);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colormap_tables() {
        let jet = colormap(2, 0).unwrap();
        let jet_rgb = colormap(2, 1).unwrap();
        assert_eq!(&jet[..3], &[jet_rgb[2], jet_rgb[1], jet_rgb[0]]);
        assert!(colormap(22, 0).is_none() && colormap(-1, 0).is_none() && colormap(0, 2).is_none());
    }
}
