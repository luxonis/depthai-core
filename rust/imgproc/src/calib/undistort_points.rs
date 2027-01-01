// Ported from OpenCV 4.11.0 modules/calib3d/src/undistort.dispatch.cpp, modules/calib3d/src/fisheye.cpp, modules/calib3d/src/distortion_model.hpp, license: notices/opencv-derived-LICENSE

use super::doubles;
use super::undistort_map::split_distortion;
use crate::abi::{array, dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Pixel, Result};
use crate::linalg::Real;
use crate::mat3::Mat3;
use crate::par;
use crate::plane::{Plane, PlaneMut};

const LANES: usize = 4;
const BLOCK: usize = 32;
const NS_PER_ITER: f64 = 4.6;

#[inline(always)]
fn mul_xy1(m: &[f64; 9], x: f64, y: f64) -> [f64; 3] {
    std::array::from_fn(|r| 0.0 + m[r * 3] * x + m[r * 3 + 1] * y + m[r * 3 + 2])
}

fn inverse_tilt(tau_x: f64, tau_y: f64) -> [f64; 9] {
    let (ctx, stx, cty, sty) = (tau_x.cos(), tau_x.sin(), tau_y.cos(), tau_y.sin());
    let rot_x = [1.0, 0.0, 0.0, 0.0, ctx, stx, 0.0, -stx, ctx];
    let rot_y = [cty, 0.0, -sty, 0.0, 1.0, 0.0, sty, 0.0, cty];
    let rxy = Mat3(rot_y).mul(&Mat3(rot_x)).0;
    let inv = 1.0 / rxy[8];
    let inv_proj_z = [inv, 0.0, inv * rxy[2], 0.0, inv, inv * rxy[5], 0.0, 0.0, 1.0];
    let t = [rxy[0], rxy[3], rxy[6], rxy[1], rxy[4], rxy[7], rxy[2], rxy[5], rxy[8]];
    Mat3(t).mul(&Mat3(inv_proj_z)).0
}

pub struct PinholePoints {
    cx: f64,
    cy: f64,
    ifx: f64,
    ify: f64,
    k: Option<[f64; 14]>,
    inv_tilt: [f64; 9],
    rr: [f64; 9],
}

impl PinholePoints {
    pub fn new(a: &[f64; 9], dist: Option<&[f64]>, r: Option<&[f64; 9]>, p: Option<&[f64; 9]>) -> Option<PinholePoints> {
        let mut inv_tilt = Mat3::IDENTITY.0;
        let k = match dist {
            Some(d) => {
                split_distortion(d)?;
                let mut k = [0.0; 14];
                k[..d.len()].copy_from_slice(d);
                inv_tilt = inverse_tilt(k[12], k[13]);
                Some(k)
            }
            None => None,
        };
        let mut rr = *r.unwrap_or(&Mat3::IDENTITY.0);
        if let Some(p) = p {
            rr = Mat3(*p).mul(&Mat3(rr)).0;
        }
        Some(PinholePoints { cx: a[2], cy: a[5], ifx: 1.0 / a[0], ify: 1.0 / a[4], k, inv_tilt, rr })
    }

    pub fn point(&self, u: f64, v: f64, max_count: i32) -> (f64, f64) {
        let (x, y) = self.lanes::<1>([u], [v], max_count);
        (x[0], y[0])
    }

    #[inline(always)]
    pub fn lanes<const L: usize>(&self, u: [f64; L], v: [f64; L], max_count: i32) -> ([f64; L], [f64; L]) {
        let mut x: [f64; L] = std::array::from_fn(|i| (u[i] - self.cx) * self.ifx);
        let mut y: [f64; L] = std::array::from_fn(|i| (v[i] - self.cy) * self.ify);
        if let Some(k) = &self.k {
            let mut x0 = [0.0; L];
            let mut y0 = [0.0; L];
            for i in 0..L {
                let t = mul_xy1(&self.inv_tilt, x[i], y[i]);
                let inv_proj = if t[2] != 0.0 { 1.0 / t[2] } else { 1.0 };
                x0[i] = inv_proj * t[0];
                y0[i] = inv_proj * t[1];
            }
            x = x0;
            y = y0;
            let mut done = [false; L];
            for _ in 0..max_count {
                for i in 0..L {
                    let (xx, yy) = (x[i], y[i]);
                    let r2 = xx * xx + yy * yy;
                    let icdist = (1.0 + ((k[7] * r2 + k[6]) * r2 + k[5]) * r2) / (1.0 + ((k[4] * r2 + k[1]) * r2 + k[0]) * r2);
                    let dx = 2.0 * k[2] * xx * yy + k[3] * (r2 + 2.0 * xx * xx) + k[8] * r2 + k[9] * r2 * r2;
                    let dy = k[2] * (r2 + 2.0 * yy * yy) + 2.0 * k[3] * xx * yy + k[10] * r2 + k[11] * r2 * r2;
                    let stop = icdist < 0.0;
                    let (nx, ny) =
                        if stop { ((u[i] - self.cx) * self.ifx, (v[i] - self.cy) * self.ify) } else { ((x0[i] - dx) * icdist, (y0[i] - dy) * icdist) };
                    x[i] = if done[i] { xx } else { nx };
                    y[i] = if done[i] { yy } else { ny };
                    done[i] |= stop;
                }
                if done.iter().all(|&d| d) {
                    break;
                }
            }
        }
        let rr = &self.rr;
        for i in 0..L {
            let (xx, yy) = (x[i], y[i]);
            let a = rr[0] * xx + rr[1] * yy + rr[2];
            let b = rr[3] * xx + rr[4] * yy + rr[5];
            let ww = 1.0 / (rr[6] * xx + rr[7] * yy + rr[8]);
            x[i] = a * ww;
            y[i] = b * ww;
        }
        (x, y)
    }
}

fn fisheye_point(a: &[f64; 9], k: &[f64; 4], u: f64, v: f64) -> (f64, f64) {
    const MAX_COUNT: i32 = 10;
    const EPSILON: f64 = 1e-8;
    let pw = [(u - a[2]) / a[0], (v - a[5]) / a[4]];
    let theta_d = clamp_pi2((pw[0] * pw[0] + pw[1] * pw[1]).sqrt());
    let (mut converged, mut theta, mut scale) = (false, theta_d, 0.0);
    if theta_d.abs() > EPSILON {
        for _ in 0..MAX_COUNT {
            let t2 = theta * theta;
            let t4 = t2 * t2;
            let t6 = t4 * t2;
            let t8 = t6 * t2;
            let (a, b, cc, d) = (k[0] * t2, k[1] * t4, k[2] * t6, k[3] * t8);
            let fix = (theta * (1.0 + a + b + cc + d) - theta_d) / (1.0 + 3.0 * a + 5.0 * b + 7.0 * cc + 9.0 * d);
            theta -= fix;
            if fix.abs() < EPSILON {
                converged = true;
                break;
            }
        }
        scale = theta.tan() / theta_d;
    } else {
        converged = true;
    }
    let flipped = (theta_d < 0.0 && theta > 0.0) || (theta_d > 0.0 && theta < 0.0);
    if converged && !flipped {
        let pr = mul_xy1(&Mat3::IDENTITY.0, pw[0] * scale, pw[1] * scale);
        (pr[0] / pr[2], pr[1] / pr[2])
    } else {
        (-1_000_000.0, -1_000_000.0)
    }
}

#[inline(always)]
fn clamp_pi2(t: f64) -> f64 {
    let lo = -std::f64::consts::FRAC_PI_2;
    let hi = std::f64::consts::FRAC_PI_2;
    let m = if lo < t { t } else { lo };
    if hi < m {
        hi
    } else {
        m
    }
}

fn point_rows<'a, T: Pixel>(src_pts: *const DaiImage, dst_pts: *const DaiImage) -> Result<(Plane<'a, T>, PlaneMut<'a, T>)> {
    let (s, mut d) = (src::<T>(src_pts, 2)?, dst::<T>(dst_pts, 2)?);
    require(s.height() == 1 && d.height() == 1 && s.width() == d.width())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    let n = s.width();
    Ok(unsafe { (Plane::from_raw(s.as_ptr(), 2, 1, n, 2), PlaneMut::from_raw(d.as_mut_ptr(), 2, 1, n, 2)) })
}

fn pinhole_block<T: Real>(m: &PinholePoints, input: &[T], out: &mut [T], max_count: i32) {
    let k = input.len() / 2;
    let (mut u, mut v) = ([0.0; BLOCK], [0.0; BLOCK]);
    let (mut x, mut y) = ([0.0; BLOCK], [0.0; BLOCK]);
    for j in 0..k {
        (u[j], v[j]) = (input[2 * j].f64(), input[2 * j + 1].f64());
    }
    for i in (0..k).step_by(LANES) {
        let (lx, ly) = m.lanes::<LANES>(std::array::from_fn(|j| u[(i + j).min(k - 1)]), std::array::from_fn(|j| v[(i + j).min(k - 1)]), max_count);
        x[i..i + LANES].copy_from_slice(&lx);
        y[i..i + LANES].copy_from_slice(&ly);
    }
    for j in 0..k {
        (out[2 * j], out[2 * j + 1]) = (T::of(x[j]), T::of(y[j]));
    }
}

fn pinhole<T: Real + Pixel>(m: &PinholePoints, src_pts: *const DaiImage, dst_pts: *const DaiImage, max_count: i32) -> Result {
    let (s, mut d) = point_rows::<T>(src_pts, dst_pts)?;
    let iters = if m.k.is_some() { max_count as f64 } else { 1.0 };
    par::rows_mut(&mut d, BLOCK, s.height() as f64 * iters * NS_PER_ITER, |mut band, r| {
        let (input, out) =
            unsafe { (std::slice::from_raw_parts(s.rows(r.clone()).as_ptr(), 2 * r.len()), std::slice::from_raw_parts_mut(band.as_mut_ptr(), 2 * r.len())) };
        input.chunks(2 * BLOCK).zip(out.chunks_mut(2 * BLOCK)).for_each(|(i, o)| pinhole_block(m, i, o, max_count))
    });
    Ok(())
}

fn fisheye<T: Real + Pixel>(a: &[f64; 9], k: &[f64; 4], src_pts: *const DaiImage, dst_pts: *const DaiImage) -> Result {
    let (s, mut d) = point_rows::<T>(src_pts, dst_pts)?;
    for i in 0..s.height() {
        let p = s.row(i);
        let (x, y) = fisheye_point(a, k, p[0].f64(), p[1].f64());
        d.row_mut(i).copy_from_slice(&[T::of(x), T::of(y)]);
    }
    Ok(())
}

export! {
    fn dai_calib_undistort_points(src_pts: *const DaiImage, dst_pts: *const DaiImage, camera: *const f64, dist: *const f64, n_dist: i32, max_count: i32) {
        require(max_count > 0 && max_count <= 1000)?;
        let m = PinholePoints::new(&array(camera)?, doubles(dist, n_dist)?, None, None).ok_or(Error::Arg)?;
        match elem(src_pts)? {
            Elem::F32 => pinhole::<f32>(&m, src_pts, dst_pts, max_count),
            Elem::F64 => pinhole::<f64>(&m, src_pts, dst_pts, max_count),
            _ => Err(Error::Type),
        }
    }

    fn dai_calib_fisheye_undistort_points(src_pts: *const DaiImage, dst_pts: *const DaiImage, camera: *const f64, dist: *const f64) {
        let (a, k): ([f64; 9], [f64; 4]) = (array(camera)?, array(dist)?);
        match elem(src_pts)? {
            Elem::F32 => fisheye::<f32>(&a, &k, src_pts, dst_pts),
            Elem::F64 => fisheye::<f64>(&a, &k, src_pts, dst_pts),
            _ => Err(Error::Type),
        }
    }
}
