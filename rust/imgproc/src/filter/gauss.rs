// Ported from OpenCV 4.11.0 modules/imgproc/src/smooth.dispatch.cpp, modules/imgproc/src/filter.dispatch.cpp, modules/imgproc/src/filter.simd.hpp, license: notices/opencv-derived-LICENSE

use super::kernels::gaussian;
use super::sep::{self, ColU8, Kernel};
use crate::abi::{dst, export, no_overlap, require, src, zeros, DaiImage, Error};
use crate::border::{self, Border};

#[cfg(target_arch = "aarch64")]
const NS_PER_TAP: f64 = 0.2;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_TAP: f64 = 0.09;

export! {
    fn dai_filter_gaussian_u8(src_img: *const DaiImage, dst_img: *const DaiImage) {
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<u8>(dst_img, 1)?);
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let mut k = [0.0; 7];
        gaussian(2.0, &mut k);
        let kern = Kernel::new(&k.map(|v| v as f32));
        let work = (d.width() * d.height() * 14) as f64 * NS_PER_TAP;
        sep::run(&s, &mut d, &kern, 7, &ColU8(kern), work);
        Ok(())
    }

    fn dai_filter_gaussian_row_f64(src_img: *const DaiImage, dst_img: *const DaiImage, sigma: f64) {
        let (s, mut d) = (src::<f64>(src_img, 1)?, dst::<f64>(dst_img, 1)?);
        require(s.height() == 1 && d.height() == 1 && s.width() == d.width())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        if !(sigma > 0.0 && sigma.is_finite()) {
            return Err(Error::Arg);
        }
        let n = usize::try_from((sigma * 4.0 * 2.0 + 1.0).round_ties_even() as i64 | 1).map_err(|_| Error::Size)?;
        let mut k = zeros(n)?;
        gaussian(sigma, &mut k);
        let w = s.width();
        let mut ext = zeros(w.checked_add(n - 1).ok_or(Error::Size)?)?;
        ext[n / 2..n / 2 + w].copy_from_slice(s.row(0));
        for (x, o) in d.row_mut(0).iter_mut().enumerate() {
            let mut v = k[0] * ext[x];
            for j in 1..n {
                v += k[j] * ext[x + j];
            }
            *o = v + 0.0;
        }
        Ok(())
    }

    fn dai_filter_smooth121_f32(src_img: *const DaiImage, dst_img: *const DaiImage) {
        let (s, mut d) = (src::<f32>(src_img, 1)?, dst::<f32>(dst_img, 1)?);
        require(s.width() == d.width() && s.height() == d.height())?;
        no_overlap(&[d.byte_range()], &[s.byte_range()])?;
        let (w, h) = (s.width(), s.height());
        let at = |x: usize, dx: i32, len: usize| border::interpolate(x as i32 + dx, len as i32, Border::Reflect101) as usize;
        let mut rows = zeros::<f32>(w * h)?;
        for (y, r) in rows.chunks_exact_mut(w).enumerate() {
            let src = s.row(y);
            for (x, o) in r.iter_mut().enumerate() {
                *o = src[x] * 0.5 + (src[at(x, -1, w)] + src[at(x, 1, w)]) * 0.25;
            }
        }
        for y in 0..h {
            let (up, mid, down) = (&rows[at(y, -1, h) * w..][..w], &rows[y * w..][..w], &rows[at(y, 1, h) * w..][..w]);
            for (x, o) in d.row_mut(y).iter_mut().enumerate() {
                *o = (up[x] + down[x]) * 0.25 + mid[x] * 0.5 + 0.0;
            }
        }
        Ok(())
    }
}
