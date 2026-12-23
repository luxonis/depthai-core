// Ported from OpenCV 4.11.0 modules/core/src/copy.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{channels, dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Pixel, Result};
use crate::border::{interpolate, Border};
use crate::plane::{Plane, PlaneMut};

export! {
    fn dai_arith_copy_make_border(src_img: *const DaiImage, dst_img: *const DaiImage, top: i32, left: i32, border: i32) {
        let border = Border::from_c(border).ok_or(Error::Arg)?;
        let ch = channels(src_img)?;
        if ch != 1 && ch != 3 {
            return Err(Error::Type);
        }
        match elem(src_img)? {
            Elem::U8 => run(src::<u8>(src_img, ch)?, dst::<u8>(dst_img, ch)?, top, left, border),
            Elem::S16 => run(src::<i16>(src_img, ch)?, dst::<i16>(dst_img, ch)?, top, left, border),
            _ => Err(Error::Type),
        }
    }
}

fn run<T: Pixel + Default>(s: Plane<T>, mut d: PlaneMut<T>, top: i32, left: i32, border: Border) -> Result {
    let (sw, sh, dw, dh) = (s.width(), s.height(), d.width(), d.height());
    require(top >= 0 && left >= 0 && dw >= sw && dh >= sh)?;
    let (top, left) = (top as usize, left as usize);
    require(left <= dw - sw && top <= dh - sh)?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    let ch = s.channels();
    let (l, r) = (left * ch, (left + sw) * ch);
    if border == Border::Constant {
        for y in 0..dh {
            let row = d.row_mut(y);
            if (top..top + sh).contains(&y) {
                row[..l].fill(T::default());
                row[l..r].copy_from_slice(s.row(y - top));
                row[r..].fill(T::default());
            } else {
                row.fill(T::default());
            }
        }
        return Ok(());
    }
    let tab: Vec<usize> = (0..dw - sw)
        .map(|i| if i < left { i as i32 - left as i32 } else { (sw + i - left) as i32 })
        .map(|x| interpolate(x, sw as i32, border) as usize)
        .collect();
    for y in 0..sh {
        let (i, row) = (s.row(y), d.row_mut(top + y));
        row[l..r].copy_from_slice(i);
        if ch == 1 {
            border_px::<T, 1>(row, i, &tab, left, r);
        } else {
            border_px::<T, 3>(row, i, &tab, left, r);
        }
    }
    for y in (0..top).chain(top + sh..dh) {
        let from = top + interpolate(y as i32 - top as i32, sh as i32, border) as usize;
        let (to, src_row) = d.rows2_mut(y, from);
        to.copy_from_slice(src_row);
    }
    Ok(())
}

#[inline(always)]
fn border_px<T: Copy, const CH: usize>(row: &mut [T], i: &[T], tab: &[usize], left: usize, r: usize) {
    for (k, &x) in tab.iter().enumerate() {
        let at = if k < left { k * CH } else { r + (k - left) * CH };
        let o: &mut [T; CH] = (&mut row[at..at + CH]).try_into().unwrap();
        *o = i[x * CH..x * CH + CH].try_into().unwrap();
    }
}
