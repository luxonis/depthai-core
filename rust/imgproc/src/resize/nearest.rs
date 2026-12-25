// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::plan::{PlanRef, Rows};
use crate::plane::Plane;

pub(super) fn band(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    match p.channels() {
        1 => band_cn::<1>(p, s, out, r),
        2 => band_cn::<2>(p, s, out, r),
        _ => band_cn::<3>(p, s, out, r),
    }
}

fn band_cn<const CN: usize>(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
    let (xofs, yofs) = p.t.split_at(p.dw);
    let wide = if CN == 3 { xofs[..p.dw - 1].partition_point(|&sx| sx as usize + 1 < p.sw) } else { 0 };
    for (j, dy) in r.enumerate() {
        let srow = s.row(yofs[dy] as usize);
        #[cfg(not(target_arch = "aarch64"))]
        super::hgather::prefetch(srow);
        let o = out.row(j);
        assert!(srow.len() == p.sw * CN && o.len() == xofs.len() * CN);
        for (x, &sx) in xofs[..wide].iter().enumerate() {
            unsafe { o.as_mut_ptr().add(3 * x).cast::<u32>().write_unaligned(srow.as_ptr().add(3 * sx as usize).cast::<u32>().read_unaligned()) };
        }
        for (x, &sx) in xofs.iter().enumerate().skip(wide) {
            for c in 0..CN {
                unsafe { *o.get_unchecked_mut(x * CN + c) = *srow.get_unchecked(sx as usize * CN + c) };
            }
        }
    }
}
