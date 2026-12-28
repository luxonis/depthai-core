use std::sync::atomic::{AtomicU64, Ordering};

use crate::abi::{byte_span, dst, export, no_overlap, require, src, table, values_mut, DaiImage, Error, Result};
use crate::par;
use crate::plane::PlaneMut;
use crate::simd;

const PARAMS: usize = 100;
const BLOCK: usize = 64;
const LANES: usize = 8;
const TINY: f32 = 1e-8;
const NS_PER_POINT: f64 = 4.0;
const NS_PER_ITERATIVE_POINT: f64 = 300.0;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Model {
    Pinhole,
    Perspective,
    Fisheye,
    Equirectangular,
    Cylindrical,
}

impl Model {
    fn from_code(code: i32) -> Result<Model> {
        [Model::Pinhole, Model::Perspective, Model::Fisheye, Model::Equirectangular, Model::Cylindrical]
            .get(usize::try_from(code).map_err(|_| Error::Arg)?)
            .copied()
            .ok_or(Error::Arg)
    }
}

type M3 = [f32; 9];

struct Remap {
    from_inv: M3,
    from_k_inv: M3,
    from_c: [f32; 12],
    from_tilt: M3,
    from_inv_tilt: M3,
    rotation: M3,
    to_k: M3,
    to_c: [f32; 12],
    to_tilt: M3,
    to_m: M3,
    from_size: [f32; 2],
    to_size: [f32; 2],
    from: Model,
    to: Model,
    same: bool,
    normalized: bool,
    to_tilted: bool,
    from_tilted: bool,
}

#[inline(always)]
fn mv(m: &M3, x: f32, y: f32, z: f32) -> [f32; 3] {
    [0.0 + m[0] * x + m[1] * y + m[2] * z, 0.0 + m[3] * x + m[4] * y + m[5] * z, 0.0 + m[6] * x + m[7] * y + m[8] * z]
}

#[cfg(all(target_os = "linux", target_env = "gnu"))]
#[inline(always)]
fn hypot(a: f32, b: f32) -> f32 {
    if a.is_infinite() || b.is_infinite() {
        f32::INFINITY
    } else {
        ((a as f64) * (a as f64) + (b as f64) * (b as f64)).sqrt() as f32
    }
}

#[cfg(not(all(target_os = "linux", target_env = "gnu")))]
#[inline(always)]
fn hypot(a: f32, b: f32) -> f32 {
    a.hypot(b)
}

impl Remap {
    fn new(p: &[f32; PARAMS], from: Model, to: Model, flags: i32) -> Remap {
        let m = |o: usize| -> M3 { std::array::from_fn(|i| p[o + i]) };
        let c = |o: usize| -> [f32; 12] { std::array::from_fn(|i| p[o + i]) };
        Remap {
            from_inv: m(0),
            from_k_inv: m(9),
            from_c: c(18),
            from_tilt: m(30),
            from_inv_tilt: m(39),
            rotation: m(48),
            to_k: m(57),
            to_c: c(66),
            to_tilt: m(78),
            to_m: m(87),
            from_size: [p[96], p[97]],
            to_size: [p[98], p[99]],
            from,
            to,
            same: flags & 1 != 0,
            normalized: flags & 2 != 0,
            to_tilted: flags & 4 != 0,
            from_tilted: flags & 8 != 0,
        }
    }

    fn iterative(&self) -> bool {
        !self.same && matches!(self.from, Model::Perspective | Model::Fisheye)
    }

    #[inline(always)]
    fn undistort_perspective<const TILTED: bool>(&self, x: &mut [f32; LANES], y: &mut [f32; LANES], count: usize) {
        let c = &self.from_c;
        let (k1, k2, p1, p2, k3, k4, k5, k6) = (c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
        let (s1, s2, s3, s4) = (c[8], c[9], c[10], c[11]);
        let (mut u, mut v, mut x0, mut y0) = ([0f32; LANES], [0f32; LANES], [0f32; LANES], [0f32; LANES]);
        for i in 0..LANES {
            let s = mv(&self.from_k_inv, x[i], y[i], 1.0);
            (u[i], v[i]) = (s[0] / s[2], s[1] / s[2]);
            let untilted = mv(&self.from_inv_tilt, u[i], v[i], 1.0);
            let inv_proj = if untilted[2].abs() > TINY { 1.0 / untilted[2] } else { 1.0 };
            (x0[i], y0[i]) = (inv_proj * untilted[0], inv_proj * untilted[1]);
        }
        *x = x0;
        *y = y0;
        let (mut error, mut prev_error, mut alpha) = ([f32::MAX; LANES], [f32::MAX; LANES], [1.0f32; LANES]);
        let mut active: [bool; LANES] = std::array::from_fn(|i| i < count);
        for _ in 0..50 {
            for i in 0..LANES {
                let converged = error[i] < 1e-8;
                active[i] &= !converged;
            }
            if !active.contains(&true) {
                break;
            }
            for i in 0..LANES {
                let (xx, yy) = (x[i], y[i]);
                let r2 = xx * xx + yy * yy;
                let icdist = (1.0 + ((k6 * r2 + k5) * r2 + k4) * r2) / (1.0 + ((k3 * r2 + k2) * r2 + k1) * r2);
                let dx = 2.0 * p1 * xx * yy + p2 * (r2 + 2.0 * xx * xx) + s1 * r2 + s2 * r2 * r2;
                let dy = p1 * (r2 + 2.0 * yy * yy) + 2.0 * p2 * xx * yy + s3 * r2 + s4 * r2 * r2;
                let nx = (1.0 - alpha[i]) * xx + alpha[i] * (x0[i] - dx) * icdist;
                let ny = (1.0 - alpha[i]) * yy + alpha[i] * (y0[i] - dy) * icdist;
                let r2 = nx * nx + ny * ny;
                let r4 = r2 * r2;
                let r6 = r4 * r2;
                let a1 = 2.0 * nx * ny;
                let a2 = r2 + 2.0 * nx * nx;
                let a3 = r2 + 2.0 * ny * ny;
                let cdist = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
                let icdist2 = 1.0 / (1.0 + k4 * r2 + k5 * r4 + k6 * r6);
                let xd0 = nx * cdist * icdist2 + p1 * a1 + p2 * a2 + s1 * r2 + s2 * r4;
                let yd0 = ny * cdist * icdist2 + p1 * a3 + p2 * a1 + s3 * r2 + s4 * r4;
                let (xd, yd) = if TILTED {
                    let tilted = mv(&self.from_tilt, xd0, yd0, 1.0);
                    let inv_proj = if tilted[2].abs() > TINY { 1.0 / tilted[2] } else { 1.0 };
                    (inv_proj * tilted[0], inv_proj * tilted[1])
                } else if xd0.is_finite() && yd0.is_finite() {
                    (xd0, yd0)
                } else {
                    (f32::NAN, f32::NAN)
                };
                let e = hypot(xd - u[i], yd - v[i]);
                let (negative, worse) = (icdist < 0.0, e > prev_error[i]);
                let (stop, step) = (active[i] && negative, active[i] && !negative);
                let better = step && !worse;
                let (bx, by) = if better { (nx, ny) } else { (xx, yy) };
                (x[i], y[i]) = if stop { (u[i], v[i]) } else { (bx, by) };
                error[i] = if step { e } else { error[i] };
                alpha[i] = if step && worse { alpha[i] * 0.5 } else { alpha[i] };
                prev_error[i] = if better { e } else { prev_error[i] };
                active[i] &= !stop;
            }
        }
    }

    fn undistort_fisheye(&self, s: [f32; 3]) -> (f32, f32) {
        let (x, y) = (s[0], s[1]);
        let rd = (x * x + y * y).sqrt();
        if rd < TINY {
            return (x, y);
        }
        let (k1, k2, k3, k4) = (self.from_c[0], self.from_c[1], self.from_c[2], self.from_c[3]);
        let mut theta = rd;
        for _ in 0..40 {
            let th2 = theta * theta;
            let th4 = th2 * th2;
            let th6 = th4 * th2;
            let th8 = th4 * th4;
            let model = theta * (1.0 + k1 * th2 + k2 * th4 + k3 * th6 + k4 * th8) - rd;
            let deriv = 1.0 + 3.0 * k1 * th2 + 5.0 * k2 * th4 + 7.0 * k3 * th6 + 9.0 * k4 * th8;
            if deriv.abs() < TINY {
                break;
            }
            let step = model / deriv;
            theta -= step;
            if step.abs() < 1e-8 {
                break;
            }
        }
        let scale = theta.tan() / rd;
        (x * scale, y * scale)
    }

    #[inline(always)]
    fn distort_perspective(&self, x: f32, y: f32) -> (f32, f32) {
        let c = &self.to_c;
        let (k1, k2, p1, p2, k3, k4, k5, k6) = (c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
        let (s1, s2, s3, s4) = (c[8], c[9], c[10], c[11]);
        let r2 = x * x + y * y;
        let r4 = r2 * r2;
        let r6 = r4 * r2;
        let num = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
        let den = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
        let den = if den.abs() < TINY { TINY.copysign(if den == 0.0 { 1.0 } else { den }) } else { den };
        let radial = num / den;
        let x_tan = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let y_tan = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        let xd = x * radial + (x_tan + (s1 * r2 + s2 * r4));
        let yd = y * radial + (y_tan + (s3 * r2 + s4 * r4));
        (xd, yd)
    }

    #[inline(always)]
    fn tilt(&self, x: f32, y: f32) -> (f32, f32) {
        let t = mv(&self.to_tilt, x, y, 1.0);
        if t[2].abs() < TINY {
            (t[0], t[1])
        } else {
            (t[0] / t[2], t[1] / t[2])
        }
    }

    fn distort_fisheye(&self, x: f32, y: f32) -> (f32, f32) {
        let r = (x * x + y * y).sqrt();
        if r == 0.0 {
            return (x, y);
        }
        let (k1, k2, k3, k4) = (self.to_c[0], self.to_c[1], self.to_c[2], self.to_c[3]);
        let theta = r.atan();
        let theta2 = theta * theta;
        let theta4 = theta2 * theta2;
        let theta6 = theta4 * theta2;
        let theta8 = theta4 * theta4;
        let scale = theta * (1.0 + k1 * theta2 + k2 * theta4 + k3 * theta6 + k4 * theta8) / r;
        (x * scale, y * scale)
    }

    fn panorama_ray(&self, s: [f32; 3]) -> [f32; 3] {
        let (longitude, latitude) = (s[0] / s[2], s[1] / s[2]);
        if self.from == Model::Cylindrical {
            [longitude.sin(), latitude, longitude.cos()]
        } else {
            [latitude.cos() * longitude.sin(), latitude.sin(), latitude.cos() * longitude.cos()]
        }
    }

    fn panorama_pixel(&self, r: [f32; 3]) -> (f32, f32) {
        let radius = hypot(r[0], r[2]);
        if radius == 0.0 {
            return (f32::NAN, f32::NAN);
        }
        let longitude = r[0].atan2(r[2]);
        let latitude = if self.to == Model::Cylindrical { r[1] / radius } else { r[1].atan2(radius) };
        let p = mv(&self.to_k, longitude, latitude, 1.0);
        (p[0] / p[2], p[1] / p[2])
    }

    #[inline(always)]
    fn block<const B: usize>(&self, src: &[f32], dst: &mut [f32]) -> Option<usize> {
        let n = (src.len() / 2).min(B);
        let (mut x, mut y, mut z) = ([0f32; B], [0f32; B], [1f32; B]);
        let mut bad = [false; B];
        for (i, p) in src.chunks_exact(2).enumerate() {
            (x[i], y[i]) = (p[0], p[1]);
        }
        if self.normalized {
            for i in 0..n {
                (x[i], y[i]) = (x[i] * self.from_size[0], y[i] * self.from_size[1]);
            }
        }
        for i in 0..n {
            let v = mv(&self.from_inv, x[i], y[i], 1.0);
            bad[i] = v[2].abs() < 1e-6;
            (x[i], y[i]) = (v[0] / v[2], v[1] / v[2]);
        }
        if !self.same {
            self.rays(&mut x[..n], &mut y[..n], &mut z[..n]);
            for i in 0..n {
                [x[i], y[i], z[i]] = mv(&self.rotation, x[i], y[i], z[i]);
            }
            self.pixels(n, &mut x, &mut y, &z, &mut bad);
        }
        for i in 0..n {
            let v = mv(&self.to_m, x[i], y[i], 1.0);
            bad[i] |= v[2].abs() < 1e-6;
            (x[i], y[i]) = (v[0] / v[2], v[1] / v[2]);
        }
        if self.normalized {
            for i in 0..n {
                (x[i], y[i]) = (x[i] / self.to_size[0], y[i] / self.to_size[1]);
            }
        }
        for (i, p) in dst.chunks_exact_mut(2).enumerate() {
            (p[0], p[1]) = (x[i], y[i]);
        }
        bad[..n].iter().position(|&b| b)
    }

    #[inline(always)]
    fn rays(&self, x: &mut [f32], y: &mut [f32], z: &mut [f32]) {
        let each = |f: &dyn Fn([f32; 3]) -> [f32; 3], x: &mut [f32], y: &mut [f32], z: &mut [f32]| {
            for ((x, y), z) in x.iter_mut().zip(y.iter_mut()).zip(z.iter_mut()) {
                [*x, *y, *z] = f(mv(&self.from_k_inv, *x, *y, 1.0));
            }
        };
        match self.from {
            Model::Pinhole => {
                for ((x, y), z) in x.iter_mut().zip(y.iter_mut()).zip(z.iter_mut()) {
                    let s = mv(&self.from_k_inv, *x, *y, 1.0);
                    (*x, *y, *z) = (s[0] / s[2], s[1] / s[2], 1.0);
                }
            }
            Model::Perspective => {
                for ((x, y), z) in x.chunks_mut(LANES).zip(y.chunks_mut(LANES)).zip(z.chunks_mut(LANES)) {
                    let (mut lx, mut ly) = ([0f32; LANES], [0f32; LANES]);
                    lx[..x.len()].copy_from_slice(x);
                    ly[..y.len()].copy_from_slice(y);
                    if self.from_tilted {
                        self.undistort_perspective::<true>(&mut lx, &mut ly, x.len());
                    } else {
                        self.undistort_perspective::<false>(&mut lx, &mut ly, x.len());
                    }
                    x.copy_from_slice(&lx[..x.len()]);
                    y.copy_from_slice(&ly[..y.len()]);
                    z.fill(1.0);
                }
            }
            Model::Fisheye => each(
                &|s| {
                    let (u, v) = self.undistort_fisheye(s);
                    [u, v, 1.0]
                },
                x,
                y,
                z,
            ),
            Model::Equirectangular | Model::Cylindrical => each(&|s| self.panorama_ray(s), x, y, z),
        }
    }

    #[inline(always)]
    fn pixels<const B: usize>(&self, n: usize, x: &mut [f32; B], y: &mut [f32; B], z: &[f32; B], bad: &mut [bool; B]) {
        match self.to {
            Model::Equirectangular | Model::Cylindrical => {
                for i in 0..n {
                    (x[i], y[i]) = self.panorama_pixel([x[i], y[i], z[i]]);
                }
                return;
            }
            Model::Pinhole => {
                for i in 0..n {
                    (x[i], y[i]) = (x[i] / z[i], y[i] / z[i]);
                }
            }
            Model::Perspective => {
                for i in 0..n {
                    bad[i] |= z[i] > 0.0 && z[i].abs() < 1e-6;
                    (x[i], y[i]) = self.distort_perspective(x[i] / z[i], y[i] / z[i]);
                }
                if self.to_tilted {
                    for i in 0..n {
                        (x[i], y[i]) = self.tilt(x[i], y[i]);
                    }
                }
            }
            Model::Fisheye => {
                for i in 0..n {
                    bad[i] |= z[i] > 0.0 && z[i].abs() < 1e-6;
                    (x[i], y[i]) = self.distort_fisheye(x[i] / z[i], y[i] / z[i]);
                }
            }
        }
        for i in 0..n {
            let p = mv(&self.to_k, x[i], y[i], 1.0);
            (x[i], y[i]) = if z[i] <= 0.0 { (f32::NAN, f32::NAN) } else { (p[0] / p[2], p[1] / p[2]) };
        }
    }

    fn rows(&self, src: &[f32], dst: &mut [f32]) -> Option<usize> {
        simd::dispatch(
            #[inline(always)]
            || {
                for (b, (s, d)) in src.chunks(2 * BLOCK).zip(dst.chunks_mut(2 * BLOCK)).enumerate() {
                    if let Some(i) = self.block::<BLOCK>(s, d) {
                        return Some(b * BLOCK + i);
                    }
                }
                None
            },
        )
    }
}

export! {
    fn dai_points_remap(src_pts: *const DaiImage, dst_pts: *const DaiImage, params: *const f32, from_model: i32, to_model: i32, flags: i32, first_bad: *mut u64) {
        let (s, mut d) = (src::<f32>(src_pts, 2)?, dst::<f32>(dst_pts, 2)?);
        require(s.height() == 1 && d.height() == 1 && s.width() == d.width())?;
        no_overlap(&[d.byte_range(), byte_span(first_bad, 1)], &[s.byte_range(), byte_span(params, PARAMS)])?;
        let first_bad = values_mut(first_bad, 1)?;
        let remap = Remap::new(table::<f32, PARAMS>(params)?, Model::from_code(from_model)?, Model::from_code(to_model)?, flags);
        let (n, s) = (s.width(), s.row(0));
        let per_point = if remap.iterative() { NS_PER_ITERATIVE_POINT } else { NS_PER_POINT };
        let found = AtomicU64::new(u64::MAX);
        let mut points = unsafe { PlaneMut::from_raw(d.as_mut_ptr(), 2, 1, n, 2) };
        par::rows_mut(&mut points, BLOCK, n as f64 * per_point, |mut band, r| {
            let out = unsafe { std::slice::from_raw_parts_mut(band.as_mut_ptr(), 2 * r.len()) };
            if let Some(i) = remap.rows(&s[2 * r.start..2 * r.end], out) {
                found.fetch_min((r.start + i) as u64, Ordering::Relaxed);
            }
        });
        first_bad[0] = found.into_inner();
        Ok(())
    }
}
