use crate::abi::{dst, export, no_overlap, require, src, DaiImage};
use crate::par;
use crate::plane::{Plane, PlaneMut};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 0.4;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 2.0;

export! {
    fn dai_color_yuv420sp_full_to_bgr(y: *const DaiImage, uv: *const DaiImage, dst_img: *const DaiImage, flags: i32) {
        let yp = src::<u8>(y, 1)?;
        let c = src::<u8>(uv, 2)?;
        let mut d = dst::<u8>(dst_img, 3)?;
        let (w, h) = (yp.width(), yp.height());
        require(c.width() == w.div_ceil(2) && c.height() == h.div_ceil(2) && d.width() == w && d.height() == h)?;
        no_overlap(&[d.byte_range()], &[yp.byte_range(), c.byte_range()])?;
        let bytes = w * h * 9 / 2;
        let work = (w * h) as f64 * NS_PER_PX;
        if flags & 2 != 0 {
            par::rows_mem_mut(&mut d, 2, work, bytes, |band, r| rows::<false>(yp, c, band, r.start));
        } else {
            par::rows_mem_mut(&mut d, 2, work, bytes, |band, r| rows::<true>(yp, c, band, r.start));
        }
        Ok(())
    }
}

fn rows<const BGR: bool>(yp: Plane<u8>, c: Plane<u8>, mut band: PlaneMut<u8>, start: usize) {
    for j in (0..band.height()).step_by(2) {
        let cr = c.row((start + j) / 2);
        if j + 1 < band.height() {
            let (o0, o1) = band.rows2_mut(j, j + 1);
            pair::<BGR>(&[yp.row(start + j), yp.row(start + j + 1)], cr, &mut [o0, o1]);
        } else {
            pair::<BGR>(&[yp.row(start + j)], cr, &mut [band.row_mut(j)]);
        }
    }
}

#[inline(always)]
fn pair<const BGR: bool>(y: &[&[u8]], c: &[u8], o: &mut [&mut [u8]]) {
    let w = y[0].len();
    assert!(c.len() >= w && y.iter().all(|r| r.len() == w) && o.iter().all(|r| r.len() >= 3 * w));
    #[cfg(target_arch = "aarch64")]
    let done = unsafe { neon::pair::<BGR>(y, c, o) };
    #[cfg(not(target_arch = "aarch64"))]
    let done = 0;
    for x in done..w {
        let (u, v) = (c[x & !1] as i32 - 128, c[(x & !1) + 1] as i32 - 128);
        for (yr, or) in y.iter().zip(o.iter_mut()) {
            let l = yr[x] as i32;
            let s = |t: i32| (l + t).clamp(0, 255) as u8;
            let (r, g, b) = (s(v + ((103 * v + 128) >> 8)), s(((73 * v - 88 * u + 128) >> 8) - v), s(u + ((198 * u + 128) >> 8)));
            or[3 * x..3 * x + 3].copy_from_slice(&if BGR { [b, g, r] } else { [r, g, b] });
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use std::arch::aarch64::*;

    #[target_feature(enable = "neon")]
    fn channel(lo: int16x8_t, hi: int16x8_t, d: int16x8_t) -> uint8x16_t {
        vqmovun_high_s16(vqmovun_s16(vaddq_s16(lo, vzip1q_s16(d, d))), vaddq_s16(hi, vzip2q_s16(d, d)))
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn pair<const BGR: bool>(y: &[&[u8]], c: &[u8], o: &mut [&mut [u8]]) -> usize {
        let w = y[0].len();
        let mut x = 0;
        while x + 16 <= w {
            let cuv = unsafe { vld2_u8(c.as_ptr().add(x)) };
            let u = vreinterpretq_s16_u16(vsubl_u8(cuv.0, vdup_n_u8(128)));
            let v = vreinterpretq_s16_u16(vsubl_u8(cuv.1, vdup_n_u8(128)));
            let dr = vaddq_s16(v, vrshrq_n_s16::<8>(vmulq_n_s16(v, 103)));
            let dg = vsubq_s16(vrshrq_n_s16::<8>(vmlsq_n_s16(vmulq_n_s16(v, 73), u, 88)), v);
            let db = vaddq_s16(u, vrshrq_n_s16::<8>(vmulq_n_s16(u, 198)));
            for (yr, or) in y.iter().zip(o.iter_mut()) {
                let l = unsafe { vld1q_u8(yr.as_ptr().add(x)) };
                let lo = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(l)));
                let hi = vreinterpretq_s16_u16(vmovl_high_u8(l));
                let (r, g, b) = (channel(lo, hi, dr), channel(lo, hi, dg), channel(lo, hi, db));
                let px = if BGR { uint8x16x3_t(b, g, r) } else { uint8x16x3_t(r, g, b) };
                unsafe { vst3q_u8(or.as_mut_ptr().add(3 * x), px) };
            }
            x += 16;
        }
        x
    }
}
