// Ported from OpenCV 4.11.0 modules/imgproc/src/shapedescr.cpp, modules/imgproc/src/geometry.cpp, license: notices/opencv-derived-LICENSE

use super::points::{ints, read, Pt};
use crate::abi::{export, values_mut, DaiImage};
use crate::num::cv_floor_f32;

export! {
    fn dai_contour_area(contour: *const DaiImage, area: *mut f64) {
        values_mut(area, 1)?[0] = contour_area(ints(contour)?);
        Ok(())
    }

    fn dai_contour_bounding_rect(points: *const DaiImage, rect: *mut i32) {
        let r = match read(points)? {
            Pt::Int(p) => to_rect(min_max(p.iter().copied())),
            Pt::Float(p) => float_rect(p),
        };
        values_mut(rect, 4)?.copy_from_slice(&r);
        Ok(())
    }
}

fn contour_area(p: &[[i32; 2]]) -> f64 {
    let Some(&last) = p.last() else { return 0.0 };
    let mut prev = [last[0] as f32, last[1] as f32];
    let mut a = 0f64;
    for q in p {
        let q = [q[0] as f32, q[1] as f32];
        a += prev[0] as f64 * q[1] as f64 - prev[1] as f64 * q[0] as f64;
        prev = q;
    }
    (a * 0.5).abs()
}

fn toggle(v: i32) -> i32 {
    v ^ if v < 0 { 0x7fff_ffff } else { 0 }
}

fn min_max(mut p: impl Iterator<Item = [i32; 2]>) -> [i32; 4] {
    let Some(first) = p.next() else { return [0, 0, -1, -1] };
    let (mut lo, mut hi) = (first, first);
    for q in p {
        lo = [lo[0].min(q[0]), lo[1].min(q[1])];
        hi = [hi[0].max(q[0]), hi[1].max(q[1])];
    }
    [lo[0], lo[1], hi[0], hi[1]]
}

fn float_rect(p: &[[f32; 2]]) -> [i32; 4] {
    to_rect(min_max(p.iter().map(|q| q.map(|c| toggle(c.to_bits() as i32)))).map(|v| cv_floor_f32(f32::from_bits(toggle(v) as u32))))
}

fn to_rect([x0, y0, x1, y1]: [i32; 4]) -> [i32; 4] {
    [x0, y0, x1.wrapping_sub(x0).wrapping_add(1), y1.wrapping_sub(y0).wrapping_add(1)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn float_bounds_take_every_value_as_opencv() {
        assert_eq!(float_rect(&[[0.5, -0.5], [3.0, 2.25]]), [0, -1, 4, 4]);
        let min = i32::MIN;
        assert_eq!(float_rect(&[[0.0, 0.0], [2e9, 1.0]]), [0, 0, 2_000_000_001, 2]);
        assert_eq!(float_rect(&[[0.0, 0.0], [3e9, 1.0]]), [0, 0, min + 1, 2], "cvFloor(3e9) = INT_MIN on x86-64");
        assert_eq!(float_rect(&[[f32::NEG_INFINITY, 0.0], [1.0, 0.0]]), [min, 0, 1i32.wrapping_sub(min).wrapping_add(1), 1]);
        assert_eq!(float_rect(&[[0.0, 0.0], [f32::NAN, 1.0]]), [0, 0, min + 1, 2], "a positive NaN is the largest");
        assert_eq!(float_rect(&[[0.0, 0.0], [-f32::NAN, 1.0]]), [min, 0, 1i32.wrapping_sub(min), 2], "a negative NaN is the smallest");
    }
}
