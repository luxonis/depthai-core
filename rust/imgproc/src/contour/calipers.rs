// Ported from OpenCV 4.11.0 modules/imgproc/src/rotcalipers.cpp, modules/core/src/types.cpp, license: notices/opencv-derived-LICENSE

use std::f64::consts::PI;

use super::hull::{convex_hull, WORK};
use super::points::{ints, with_buf, SMALL};
use crate::abi::{array, export, values_mut, DaiImage, Error};

export! {
    fn dai_contour_min_area_rect(points: *const DaiImage, out: *mut f32) {
        values_mut(out, 5)?.copy_from_slice(&rect_of(ints(points)?)?);
        Ok(())
    }

    fn dai_contour_box_points(rect: *const f32, out: *mut f32) {
        let r: [f32; 5] = array(rect)?;
        values_mut(out, 8)?.copy_from_slice(&box_points(r));
        Ok(())
    }
}

fn rect_of(p: &[[i32; 2]]) -> Result<[f32; 5], Error> {
    with_buf::<usize, WORK, _>(3 * p.len() + 2, |work| {
        let idx = convex_hull(p, work);
        with_buf::<[f32; 2], SMALL, _>(idx.len(), |h| {
            for (d, &i) in h.iter_mut().zip(idx) {
                *d = p[i].map(|c| c as f32);
            }
            min_area_rect(h)
        })
    })
}

fn min_area_rect(h: &[[f32; 2]]) -> Result<[f32; 5], Error> {
    let mut r = [0f32; 5];
    match h.len() {
        0 => {}
        1 => r[..2].copy_from_slice(&h[0]),
        2 => {
            r[0] = (h[0][0] + h[1][0]) * 0.5;
            r[1] = (h[0][1] + h[1][1]) * 0.5;
            let (dx, dy) = ((h[1][0] - h[0][0]) as f64, (h[1][1] - h[0][1]) as f64);
            r[2] = (dx * dx + dy * dy).sqrt() as f32;
            r[4] = dy.atan2(dx) as f32;
        }
        _ => {
            let [o0, o1, o2] = calipers(h).ok_or(Error::Arg)?;
            r[0] = o0[0] + (o1[0] + o2[0]) * 0.5;
            r[1] = o0[1] + (o1[1] + o2[1]) * 0.5;
            r[2] = ((o1[0] as f64) * (o1[0] as f64) + (o1[1] as f64) * (o1[1] as f64)).sqrt() as f32;
            r[3] = ((o2[0] as f64) * (o2[0] as f64) + (o2[1] as f64) * (o2[1] as f64)).sqrt() as f32;
            r[4] = (o1[1] as f64).atan2(o1[0] as f64) as f32;
        }
    }
    r[4] = ((r[4] * 180.0) as f64 / PI) as f32;
    Ok(r)
}

fn cw(v: [f32; 2]) -> [f32; 2] {
    [v[1], -v[0]]
}

fn is_right(v1: [f32; 2], v2: [f32; 2]) -> bool {
    let t = cw(v1);
    t[0] * v2[0] + t[1] * v2[1] < 0.0
}

fn calipers(p: &[[f32; 2]]) -> Option<[[f32; 2]; 3]> {
    with_buf::<[f32; 2], SMALL, _>(p.len(), |vect| with_buf::<f32, SMALL, _>(p.len(), |inv| calipers_in(p, vect, inv)))
}

fn calipers_in(p: &[[f32; 2]], vect: &mut [[f32; 2]], inv: &mut [f32]) -> Option<[[f32; 2]; 3]> {
    let n = p.len();
    let (mut left, mut bottom, mut right, mut top) = (0, 0, 0, 0);
    let mut pt0 = p[0];
    let (mut left_x, mut right_x, mut top_y, mut bottom_y) = (pt0[0], pt0[0], pt0[1], pt0[1]);
    for i in 0..n {
        if pt0[0] < left_x {
            (left_x, left) = (pt0[0], i);
        }
        if pt0[0] > right_x {
            (right_x, right) = (pt0[0], i);
        }
        if pt0[1] > top_y {
            (top_y, top) = (pt0[1], i);
        }
        if pt0[1] < bottom_y {
            (bottom_y, bottom) = (pt0[1], i);
        }
        let pt = p[if i + 1 < n { i + 1 } else { 0 }];
        let (dx, dy) = ((pt[0] - pt0[0]) as f64, (pt[1] - pt0[1]) as f64);
        vect[i] = [dx as f32, dy as f32];
        inv[i] = (1.0 / (dx * dx + dy * dy).sqrt()) as f32;
        pt0 = pt;
    }
    let turns = |a: [f32; 2], b: [f32; 2]| a[0] as f64 * b[1] as f64 - a[1] as f64 * b[0] as f64 != 0.0;
    if !(0..n).any(|i| turns(vect[(i + n - 1) % n], vect[i])) {
        return None;
    }
    let mut seq = [bottom, right, top, left];
    let mut minarea = f32::MAX;
    let mut best = (0usize, 0f32, 0f32, 0f32, 0f32, 0usize);
    for _ in 0..n {
        let rot = [vect[seq[0]], cw(vect[seq[1]]), [-vect[seq[2]][0], -vect[seq[2]][1]], [-vect[seq[3]][1], vect[seq[3]][0]]];
        let mut main = 0;
        for i in 1..4 {
            if is_right(rot[i], rot[main]) {
                main = i;
            }
        }
        let k = seq[main];
        let (lx, ly) = (vect[k][0] * inv[k], vect[k][1] * inv[k]);
        let (base_a, base_b) = [(lx, ly), (ly, -lx), (-lx, -ly), (-ly, lx)][main];
        seq[main] = if seq[main] + 1 == n { 0 } else { seq[main] + 1 };
        let (dx, dy) = (p[seq[1]][0] - p[seq[3]][0], p[seq[1]][1] - p[seq[3]][1]);
        let width = dx * base_a + dy * base_b;
        let (dx, dy) = (p[seq[2]][0] - p[seq[0]][0], p[seq[2]][1] - p[seq[0]][1]);
        let height = -dx * base_b + dy * base_a;
        let area = width * height;
        if area <= minarea {
            minarea = area;
            best = (seq[3], base_a, width, base_b, height, seq[0]);
        }
    }
    let (a1, b1, a2, b2) = (best.1, best.3, -best.3, best.1);
    let c1 = a1 * p[best.0][0] + p[best.0][1] * b1;
    let c2 = a2 * p[best.5][0] + p[best.5][1] * b2;
    let idet = 1.0f32 / (a1 * b2 - a2 * b1);
    let px = (c1 * b2 - c2 * b1) * idet;
    let py = (a1 * c2 - a2 * c1) * idet;
    Some([[px, py], [a1 * best.2, b1 * best.2], [a2 * best.4, b2 * best.4]])
}

fn box_points(r: [f32; 5]) -> [f32; 8] {
    let [cx, cy, w, h, angle] = r;
    let angle = angle as f64 * PI / 180.0;
    let b = angle.cos() as f32 * 0.5;
    let a = angle.sin() as f32 * 0.5;
    let p0 = [cx - a * h - b * w, cy + b * h - a * w];
    let p1 = [cx + a * h - b * w, cy - b * h - a * w];
    [p0[0], p0[1], p1[0], p1[1], 2.0 * cx - p0[0], 2.0 * cy - p0[1], 2.0 * cx - p1[0], 2.0 * cy - p1[1]]
}
