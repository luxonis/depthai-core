use crate::abi::{self, dst, export, no_overlap, require, src, values_mut, DaiImage};
use crate::par;

const TABLE: usize = 65536;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 0.6;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.3;

export! {
    fn dai_depth_disparity_table(fixed_numerator: f32, scale_factor: i32, table: *mut u16) {
        let t = values_mut(table, TABLE)?;
        let n = fixed_numerator * 16.0 * scale_factor as f32;
        t[0] = 0;
        for (d, v) in t.iter_mut().enumerate().skip(1) {
            *v = (n / d as f32) as u32 as u16;
        }
        Ok(())
    }

    fn dai_depth_disparity_to_depth_u16(disparity: *const DaiImage, depth: *const DaiImage, table: *const u16) {
        let (s, mut d) = (src::<u16>(disparity, 1)?, dst::<u16>(depth, 1)?);
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let t: &[u16; TABLE] = abi::table(table)?;
        let work = (d.width() * d.height()) as f64 * NS_PER_PX;
        par::rows_mut(&mut d, 1, work, |mut band, r| {
            for (j, y) in r.enumerate() {
                for (o, v) in band.row_mut(j).iter_mut().zip(s.row(y)) {
                    *o = t[*v as usize];
                }
            }
        });
        Ok(())
    }

    fn dai_depth_disparity_to_depth_f32(disparity: *const DaiImage, depth: *const DaiImage, multiplier: f32) {
        let (s, mut d) = (src::<f32>(disparity, 1)?, dst::<u16>(depth, 1)?);
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let work = (d.width() * d.height()) as f64 * NS_PER_PX;
        par::rows_mut(&mut d, 1, work, |mut band, r| {
            for (j, y) in r.enumerate() {
                let (o, i) = (band.row_mut(j), s.row(y));
                for (o, d) in o.iter_mut().zip(i) {
                    let v = multiplier / *d;
                    *o = if v > 65535.0 { 0 } else { v as u16 };
                }
            }
        });
        Ok(())
    }
}
