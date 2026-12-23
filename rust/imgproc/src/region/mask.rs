// Ported from OpenCV 4.11.0 modules/imgproc/src/geometry.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{export, src, values_mut, DaiImage};
use crate::plane::Plane;

use super::scan;

export! {
    fn dai_region_bounding_rect(mask: *const DaiImage, rect: *mut i32) {
        let m = src::<u8>(mask, 1)?;
        values_mut(rect, 4)?.copy_from_slice(&bounding(&m));
        Ok(())
    }
}

fn bounding(m: &Plane<u8>) -> [i32; 4] {
    let w = m.width();
    let (mut x0, mut x1, mut rows) = (w, 0, None::<(usize, usize)>);
    for y in 0..m.height() {
        let row = m.row(y);
        x0 = scan::find_ne(&row[..x0], 0, 0);
        let from = x0.max(x1 + 1);
        let after = scan::run_left(&row[from..], w - from, 0);
        if after < w - from {
            x1 = w - 1 - after;
        }
        if after < w - from || scan::find_ne(&row[x0..from], 0, 0) < from - x0 {
            rows = Some((rows.map_or(y, |r| r.0), y));
        }
    }
    match rows {
        Some((y0, y1)) => [x0 as i32, y0 as i32, (x1 - x0 + 1) as i32, (y1 - y0 + 1) as i32],
        None => [0; 4],
    }
}
