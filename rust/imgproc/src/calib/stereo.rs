// Ported from OpenCV 4.11.0 modules/calib3d/src/stereo_geom.cpp, modules/calib3d/src/calibration_base.cpp, license: notices/opencv-derived-LICENSE

use super::doubles;
use super::rodrigues::{norm, rodrigues_to_matrix, rodrigues_to_vector};
use super::undistort_points::PinholePoints;
use crate::abi::array;
use crate::abi::{export, values_mut, Error};
use crate::mat3::Mat3;
use crate::num::{cpp_max as max, cpp_min as min};

const ITERATIONS: i32 = 5;

fn gemm31(a: &[f64; 9], b: &[f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i * 3] * b[0] + a[i * 3 + 1] * b[1] + a[i * 3 + 2] * b[2] + 0.0)
}

fn scale3(v: &[f64; 3], alpha: f64) -> [f64; 3] {
    if (alpha - 1.0).abs() < f64::EPSILON {
        *v
    } else {
        v.map(|x| x * alpha + 0.0)
    }
}

fn project_points(pts: &[[f32; 3]], r: &[f64; 9], f: f64) -> Vec<[f32; 2]> {
    pts.iter()
        .map(|p| {
            let [x, y, z] = std::array::from_fn(|i| r[i * 3] * p[0] as f64 + r[i * 3 + 1] * p[1] as f64 + r[i * 3 + 2] * p[2] as f64);
            let z = if z != 0.0 { 1.0 / z } else { 1.0 };
            [(x * z * f + 0.0) as f32, (y * z * f + 0.0) as f32]
        })
        .collect()
}

struct RectD {
    x: f64,
    y: f64,
    w: f64,
    h: f64,
}

fn undistort_rectangles(k: &[f64; 9], d: Option<&[f64]>, r: Option<&[f64; 9]>, p: Option<&[f64; 9]>, size: (i32, i32)) -> Option<(RectD, RectD)> {
    const N: i32 = 9;
    let m = PinholePoints::new(k, d, r, p)?;
    let (mut ix0, mut ix1, mut iy0, mut iy1) = (-(f32::MAX as f64), f32::MAX as f64, -(f32::MAX as f64), f32::MAX as f64);
    let (mut ox0, mut ox1, mut oy0, mut oy1) = (f32::MAX as f64, -(f32::MAX as f64), f32::MAX as f64, -(f32::MAX as f64));
    for y in 0..N {
        for x in 0..N {
            let u = x as f64 * (size.0 - 1) as f64 / (N - 1) as f64;
            let v = y as f64 * (size.1 - 1) as f64 / (N - 1) as f64;
            let (px, py) = m.point(u, v, ITERATIONS);
            ox0 = min(ox0, px);
            ox1 = max(ox1, px);
            oy0 = min(oy0, py);
            oy1 = max(oy1, py);
            if x == 0 {
                ix0 = max(ix0, px);
            }
            if x == N - 1 {
                ix1 = min(ix1, px);
            }
            if y == 0 {
                iy0 = max(iy0, py);
            }
            if y == N - 1 {
                iy1 = min(iy1, py);
            }
        }
    }
    Some((RectD { x: ix0, y: iy0, w: ix1 - ix0, h: iy1 - iy0 }, RectD { x: ox0, y: oy0, w: ox1 - ox0, h: oy1 - oy0 }))
}

pub struct StereoCamera<'a> {
    pub k: [f64; 9],
    pub d: Option<&'a [f64]>,
}

pub struct Rectification {
    pub r1: [f64; 9],
    pub r2: [f64; 9],
    pub p1: [f64; 12],
    pub p2: [f64; 12],
}

pub fn stereo_rectify(
    c1: &StereoCamera,
    c2: &StereoCamera,
    size: (i32, i32),
    rot: &[f64; 9],
    tr: &[f64; 3],
    alpha: f64,
    new_size: (i32, i32),
) -> Option<Rectification> {
    let om = scale3(&rodrigues_to_vector(rot), -0.5);
    let r_r = rodrigues_to_matrix(&om);
    let t = gemm31(&r_r, tr);
    let idx = if t[0].abs() > t[1].abs() { 0 } else { 1 };
    let (c, nt) = (t[idx], norm(&t));
    let mut uu = [0.0; 3];
    uu[idx] = if c > 0.0 { 1.0 } else { -1.0 };
    if nt.is_nan() || nt <= 0.0 {
        return None;
    }
    let mut ww = [t[1] * uu[2] - t[2] * uu[1], t[2] * uu[0] - t[0] * uu[2], t[0] * uu[1] - t[1] * uu[0]];
    let nw = norm(&ww);
    if nw > 0.0 {
        ww = scale3(&ww, (c.abs() / nt).acos() / nw);
    }
    let w_r = rodrigues_to_matrix(&ww);
    let r1 = Mat3(w_r).mul(&Mat3(r_r).transpose()).0;
    let r2 = Mat3(w_r).mul(&Mat3(r_r)).0;
    let t = gemm31(&r2, tr);

    let (nx, ny) = (size.0 as f64, size.1 as f64);
    let new_size = if new_size.0.wrapping_mul(new_size.1) != 0 { new_size } else { size };
    let ratio_x = new_size.0 as f64 / size.0 as f64 / 2.0;
    let ratio_y = new_size.1 as f64 / size.1 as f64 / 2.0;
    let ratio = if idx == 1 { ratio_x } else { ratio_y };
    let j = idx ^ 1;
    let mut fc_new = (c1.k[j * 3 + j] + c2.k[j * 3 + j]) * ratio;

    let mut cc = [[0.0f64; 2]; 2];
    for (k, cam) in [c1, c2].iter().enumerate() {
        let m = PinholePoints::new(&cam.k, cam.d, None, None)?;
        let pts3: Vec<[f32; 3]> = (0..4)
            .map(|i| {
                let jj = if i < 2 { 0.0 } else { 1.0 };
                let x = ((i % 2) as f64 * (nx - 1.0)) as f32;
                let y = (jj * (ny - 1.0)) as f32;
                let (ux, uy) = m.point(x as f64, y as f64, ITERATIONS);
                [ux as f32, uy as f32, 1.0]
            })
            .collect();
        let proj = project_points(&pts3, if k == 0 { &r1 } else { &r2 }, fc_new);
        let (mut sx, mut sy) = (0.0f64, 0.0f64);
        for p in &proj {
            sx += p[0] as f64;
            sy += p[1] as f64;
        }
        let (ax, ay) = (sx * (1.0 / 4.0), sy * (1.0 / 4.0));
        cc[k] = [(nx - 1.0) / 2.0 - ax, (ny - 1.0) / 2.0 - ay];
    }
    let (cx0, cy0) = ((cc[0][0] + cc[1][0]) * 0.5, (cc[0][1] + cc[1][1]) * 0.5);
    let mut pp = [0.0f64; 12];
    pp[0] = fc_new;
    pp[5] = fc_new;
    pp[2] = cx0;
    pp[6] = cy0;
    pp[10] = 1.0;
    let p1 = pp;
    pp[idx * 4 + 3] = t[idx] * fc_new;
    let p2 = pp;
    let (nw_, nh_) = (new_size.0 as f64, new_size.1 as f64);
    let (cx, cy) = (nw_ * cx0 / nx, nh_ * cy0 / ny);
    let mut s = 1.0;
    let alpha = if alpha > 1.0 { 1.0 } else { alpha };
    if alpha >= 0.0 {
        let first3 = |p: &[f64; 12]| [p[0], p[1], p[2], p[4], p[5], p[6], p[8], p[9], p[10]];
        let (inner1, outer1) = undistort_rectangles(&c1.k, c1.d, Some(&r1), Some(&first3(&p1)), size)?;
        let (inner2, outer2) = undistort_rectangles(&c2.k, c2.d, Some(&r2), Some(&first3(&p2)), size)?;
        let fit = |r: &RectD| [cx / (cx0 - r.x), cy / (cy0 - r.y), (nw_ - 1.0 - cx) / (r.x + r.w - cx0), (nh_ - 1.0 - cy) / (r.y + r.h - cy0)];
        let (a, b) = (fit(&inner1), fit(&inner2));
        let mut s0 = max(max(max(a[0], a[1]), a[2]), a[3]);
        s0 = max(max(max(max(b[0], b[1]), b[2]), b[3]), s0);
        let (a, b) = (fit(&outer1), fit(&outer2));
        let mut s1 = min(min(min(a[0], a[1]), a[2]), a[3]);
        s1 = min(min(min(min(b[0], b[1]), b[2]), b[3]), s1);
        s = s0 * (1.0 - alpha) + s1 * alpha;
    }
    fc_new *= s;
    pp[0] = fc_new;
    pp[5] = fc_new;
    pp[2] = cx;
    pp[6] = cy;
    pp[idx * 4 + 3] *= s;
    let p2 = pp;
    pp[idx * 4 + 3] = 0.0;
    let p1 = pp;
    Some(Rectification { r1, r2, p1, p2 })
}

pub fn optimal_new_camera_matrix(k: &[f64; 9], d: Option<&[f64]>, size: (i32, i32), alpha: f64) -> Option<[f64; 9]> {
    let (nw, nh) = (size.0 as f64, size.1 as f64);
    let mut m = *k;
    let (inner, outer) = undistort_rectangles(k, d, None, None, size)?;
    let fx0 = (nw - 1.0) / inner.w;
    let fy0 = (nh - 1.0) / inner.h;
    let cx0 = -fx0 * inner.x;
    let cy0 = -fy0 * inner.y;
    let fx1 = (nw - 1.0) / outer.w;
    let fy1 = (nh - 1.0) / outer.h;
    let cx1 = -fx1 * outer.x;
    let cy1 = -fy1 * outer.y;
    m[0] = fx0 * (1.0 - alpha) + fx1 * alpha;
    m[4] = fy0 * (1.0 - alpha) + fy1 * alpha;
    m[2] = cx0 * (1.0 - alpha) + cx1 * alpha;
    m[5] = cy0 * (1.0 - alpha) + cy1 * alpha;
    Some(m)
}

export! {
    fn dai_calib_stereo_rectify(
        k1: *const f64,
        d1: *const f64,
        n_d1: i32,
        k2: *const f64,
        d2: *const f64,
        n_d2: i32,
        width: i32,
        height: i32,
        rotation: *const f64,
        translation: *const f64,
        alpha: f64,
        new_width: i32,
        new_height: i32,
        r1: *mut f64,
        r2: *mut f64,
        p1: *mut f64,
        p2: *mut f64
    ) {
        if width <= 0 || height <= 0 || new_width < 0 || new_height < 0 {
            return Err(Error::Arg);
        }
        let c1 = StereoCamera { k: array(k1)?, d: doubles(d1, n_d1)? };
        let c2 = StereoCamera { k: array(k2)?, d: doubles(d2, n_d2)? };
        let rot: [f64; 9] = array(rotation)?;
        let t: [f64; 3] = array(translation)?;
        let r = stereo_rectify(&c1, &c2, (width, height), &rot, &t, alpha, (new_width, new_height)).ok_or(Error::Arg)?;
        values_mut(r1, 9)?.copy_from_slice(&r.r1);
        values_mut(r2, 9)?.copy_from_slice(&r.r2);
        values_mut(p1, 12)?.copy_from_slice(&r.p1);
        values_mut(p2, 12)?.copy_from_slice(&r.p2);
        Ok(())
    }

    fn dai_calib_get_optimal_new_camera_matrix(camera: *const f64, dist: *const f64, n_dist: i32, width: i32, height: i32, alpha: f64, out_m: *mut f64) {
        if width <= 0 || height <= 0 {
            return Err(Error::Arg);
        }
        let m = optimal_new_camera_matrix(&array(camera)?, doubles(dist, n_dist)?, (width, height), alpha).ok_or(Error::Arg)?;
        values_mut(out_m, 9)?.copy_from_slice(&m);
        Ok(())
    }
}
