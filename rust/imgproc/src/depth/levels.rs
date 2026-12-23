use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};

export! {
    fn dai_depth_scale(img: *const DaiImage, factor: i32) {
        let mut d = dst::<u16>(img, 1)?;
        if !(0..=32768).contains(&factor) {
            return Err(Error::Arg);
        }
        let f = factor as u32;
        for y in 0..d.height() {
            let row = d.row_mut(y);
            row.iter_mut().for_each(|v| *v = (*v as u32 * f) as u16);
        }
        Ok(())
    }

    fn dai_depth_combine_levels(img: *const DaiImage, low: *const DaiImage, num_disparities: i32) {
        let (mut d, l) = (dst::<u16>(img, 1)?, src::<u16>(low, 1)?);
        require(l.width() >= d.width() / 2 && l.height() >= d.height().div_ceil(2))?;
        no_overlap(&[d.byte_range()], &[l.byte_range()])?;
        if !(0..=65535).contains(&num_disparities) {
            return Err(Error::Arg);
        }
        let half = (num_disparities as u32).wrapping_sub(1).wrapping_mul(16);
        let lw = d.width() / 2;
        for y in 0..d.height() {
            let (row, lr) = (d.row_mut(y), l.row(y / 2));
            let (pairs, odd) = row.split_at_mut(2 * lw);
            for (pair, lv) in pairs.chunks_exact_mut(2).zip(lr) {
                let e = lv.wrapping_mul(2);
                let take = e as u32 > half;
                pair[0] = if take { e } else { pair[0] };
                pair[1] = if take { e } else { pair[1] };
            }
            if let Some(px) = odd.first_mut() {
                let after = if l.width() > lw {
                    Some(lr[lw])
                } else if lw > 0 && y / 2 + 1 < l.height() {
                    Some(l.row(y / 2 + 1)[0])
                } else {
                    None
                };
                if let Some(e) = after.map(|v| v.wrapping_mul(2)).filter(|&e| e as u32 > half) {
                    *px = e;
                }
            }
        }
        Ok(())
    }
}
