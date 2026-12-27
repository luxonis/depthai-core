use crate::abi::{dst, export, no_overlap, require, src, DaiImage};
use crate::simd;

export! {
    fn dai_depth_range_mask(img: *const DaiImage, min: i32, max: i32) {
        let mut d = dst::<u16>(img, 1)?;
        if max < min {
            return Ok(());
        }
        for y in 0..d.height() {
            let row = d.row_mut(y);
            for v in row.iter_mut() {
                let x = *v as i32;
                *v = if x < min || x > max { 0 } else { *v };
            }
        }
        Ok(())
    }

    fn dai_depth_brightness_mask(reference: *const DaiImage, disparity: *const DaiImage, min: i32, max: i32) {
        let (r, mut d) = (src::<u8>(reference, 1)?, dst::<u16>(disparity, 1)?);
        require(r.width() == d.width() && r.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[r.byte_range()])?;
        let (lo, span) = (min.max(0), max.min(255).saturating_sub(min.max(0)));
        simd::dispatch(#[inline(always)] || for y in 0..d.height() {
            for (v, b) in d.row_mut(y).iter_mut().zip(r.row(y)) {
                *v = if (span < 0) | (b.wrapping_sub(lo as u8) > span as u8) { 0 } else { *v };
            }
        });
        Ok(())
    }
}
