// Ported from OpenCV 4.11.0 modules/calib3d/src/undistort.dispatch.cpp, modules/calib3d/src/undistort.simd.hpp, modules/calib3d/src/distortion_model.hpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::doubles;
use crate::abi::array;
use crate::abi::{dst, export, no_overlap, require, DaiImage, Error, Pixel, Result};
use crate::mat3::Mat3;
use crate::num::cv_round;
use crate::plane::PlaneMut;
use crate::{par, simd};

const BITS: i32 = crate::interp::INTER_BITS as i32;
const TAB: i32 = 1 << BITS;
const BLOCK: usize = 32;
const NS_PER_PX: f64 = 6.5;

pub struct UndistortModel {
    pub ir: [f64; 9],
    pub tilt: [f64; 9],
    pub fx: f64,
    pub fy: f64,
    pub u0: f64,
    pub v0: f64,
    pub k: [f64; 12],
    no_dist: bool,
    no_tilt: bool,
    short_dist: bool,
}

fn tilt_matrix(tau_x: f64, tau_y: f64) -> [f64; 9] {
    let (ctx, stx, cty, sty) = (tau_x.cos(), tau_x.sin(), tau_y.cos(), tau_y.sin());
    let rot_x = [1.0, 0.0, 0.0, 0.0, ctx, stx, 0.0, -stx, ctx];
    let rot_y = [cty, 0.0, -sty, 0.0, 1.0, 0.0, sty, 0.0, cty];
    let rxy = Mat3(rot_y).mul(&Mat3(rot_x)).0;
    let proj_z = [rxy[8], 0.0, -rxy[2], 0.0, rxy[8], -rxy[5], 0.0, 0.0, 1.0];
    Mat3(proj_z).mul(&Mat3(rxy)).0
}

pub fn split_distortion(d: &[f64]) -> Option<([f64; 12], f64, f64)> {
    if ![0, 4, 5, 8, 12, 14].contains(&d.len()) {
        return None;
    }
    let mut k = [0.0; 12];
    k[..d.len().min(12)].copy_from_slice(&d[..d.len().min(12)]);
    let tau = |i: usize| if d.len() == 14 { d[i] } else { 0.0 };
    Some((k, tau(12), tau(13)))
}

impl UndistortModel {
    pub fn new(camera: &[f64; 9], dist: &[f64], r: Option<&[f64; 9]>, ar: &[f64; 9]) -> Option<UndistortModel> {
        let (k, tau_x, tau_y) = split_distortion(dist)?;
        let ar = *ar;
        let r = Mat3(*r.unwrap_or(&Mat3::IDENTITY.0));
        let ir = Mat3(ar).mul(&r).inverse().map_or([0.0; 9], |m| m.0);
        let tilt = tilt_matrix(tau_x, tau_y);
        let no_dist = k.iter().all(|v| v.to_bits() == 0);
        let no_tilt = tilt.map(f64::to_bits) == Mat3::IDENTITY.0.map(f64::to_bits);
        let short_dist = !no_dist && k[5..8].iter().all(|&v| v == 0.0) && k[8..].iter().all(|v| v.to_bits() == 0);
        Some(UndistortModel { ir, tilt, fx: camera[0], fy: camera[4], u0: camera[2], v0: camera[5], k, no_dist, no_tilt, short_dist })
    }

    #[inline(always)]
    pub fn eval(&self, hx: f64, hy: f64, hw: f64) -> (f64, f64) {
        let [k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4] = self.k;
        let m = &self.tilt;
        let w = 1.0 / hw;
        let (x, y) = (hx * w, hy * w);
        let (x2, y2) = (x * x, y * y);
        let r2 = x2 + y2;
        let xy2 = 2.0 * x * y;
        let kr = (1.0 + ((k3 * r2 + k2) * r2 + k1) * r2) / (1.0 + ((k6 * r2 + k5) * r2 + k4) * r2);
        let xd = x * kr + p1 * xy2 + p2 * (r2 + 2.0 * x2) + s1 * r2 + s2 * r2 * r2;
        let yd = y * kr + p1 * (r2 + 2.0 * y2) + p2 * xy2 + s3 * r2 + s4 * r2 * r2;
        let t0 = m[0] * xd + m[1] * yd + m[2];
        let t1 = m[3] * xd + m[4] * yd + m[5];
        let t2 = m[6] * xd + m[7] * yd + m[8];
        let inv = if t2 != 0.0 { 1.0 / t2 } else { 1.0 };
        (self.fx * inv * t0 + self.u0, self.fy * inv * t1 + self.v0)
    }

    #[inline(always)]
    fn eval_block(&self, hx: &[f64], hy: &[f64], hw: &[f64], u: &mut [f64], v: &mut [f64], s: &mut [[f64; BLOCK]; 5]) {
        let n = u.len();
        let (hx, hy, hw) = (&hx[..n], &hy[..n], &hw[..n]);
        let [x, y, a, b, c] = s;
        let (x, y) = (&mut x[..n], &mut y[..n]);
        for k in 0..n {
            let w = 1.0 / hw[k];
            x[k] = hx[k] * w;
            y[k] = hy[k] * w;
        }
        let mut finite = true;
        if self.no_dist {
            for k in 0..n {
                let r2 = x[k] * x[k] + y[k] * y[k];
                finite &= (r2 * r2).is_finite();
            }
        } else if self.short_dist {
            finite = self.distort_short(x, y, a, b);
        } else {
            self.distort(x, y, a, b, c);
        }
        if self.no_tilt {
            for k in 0..n {
                finite &= x[k].is_finite() & y[k].is_finite();
                u[k] = self.fx * x[k] + self.u0;
                v[k] = self.fy * y[k] + self.v0;
            }
            if finite {
                return;
            }
        } else if finite {
            self.project_tilted(x, y, u, v, a);
            return;
        }
        for k in 0..n {
            (u[k], v[k]) = self.eval(hx[k], hy[k], hw[k]);
        }
    }

    #[inline(always)]
    fn distort(&self, x: &mut [f64], y: &mut [f64], num: &mut [f64; BLOCK], den: &mut [f64; BLOCK], r2s: &mut [f64; BLOCK]) {
        let [k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4] = self.k;
        let n = x.len();
        for k in 0..n {
            let r2 = x[k] * x[k] + y[k] * y[k];
            r2s[k] = r2;
            num[k] = 1.0 + ((k3 * r2 + k2) * r2 + k1) * r2;
            den[k] = 1.0 + ((k6 * r2 + k5) * r2 + k4) * r2;
        }
        for k in 0..n {
            let (xx, yy, r2, kr) = (x[k], y[k], r2s[k], num[k] / den[k]);
            let (x2, y2) = (xx * xx, yy * yy);
            let xy2 = 2.0 * xx * yy;
            x[k] = xx * kr + p1 * xy2 + p2 * (r2 + 2.0 * x2) + s1 * r2 + s2 * r2 * r2;
            y[k] = yy * kr + p1 * (r2 + 2.0 * y2) + p2 * xy2 + s3 * r2 + s4 * r2 * r2;
        }
    }

    #[inline(always)]
    fn distort_short(&self, x: &mut [f64], y: &mut [f64], num: &mut [f64; BLOCK], r2s: &mut [f64; BLOCK]) -> bool {
        let [k1, k2, p1, p2, k3, ..] = self.k;
        let n = x.len();
        let mut finite = true;
        for k in 0..n {
            let r2 = x[k] * x[k] + y[k] * y[k];
            finite &= r2.is_finite();
            r2s[k] = r2;
            num[k] = 1.0 + ((k3 * r2 + k2) * r2 + k1) * r2;
        }
        for k in 0..n {
            let (xx, yy, r2, kr) = (x[k], y[k], r2s[k], num[k]);
            let (x2, y2) = (xx * xx, yy * yy);
            let xy2 = 2.0 * xx * yy;
            x[k] = xx * kr + p1 * xy2 + p2 * (r2 + 2.0 * x2);
            y[k] = yy * kr + p1 * (r2 + 2.0 * y2) + p2 * xy2;
        }
        finite
    }

    #[inline(always)]
    fn project_tilted(&self, xd: &[f64], yd: &[f64], u: &mut [f64], v: &mut [f64], inv: &mut [f64; BLOCK]) {
        let m = &self.tilt;
        let n = xd.len();
        for k in 0..n {
            let t2 = m[6] * xd[k] + m[7] * yd[k] + m[8];
            inv[k] = if t2 != 0.0 { 1.0 / t2 } else { 1.0 };
        }
        for k in 0..n {
            let t0 = m[0] * xd[k] + m[1] * yd[k] + m[2];
            let t1 = m[3] * xd[k] + m[4] * yd[k] + m[5];
            u[k] = self.fx * inv[k] * t0 + self.u0;
            v[k] = self.fy * inv[k] * t1 + self.v0;
        }
    }

    #[inline(always)]
    pub fn row_start(&self, i: usize) -> [f64; 3] {
        let i = i as f64;
        let ir = &self.ir;
        [i * ir[1] + ir[2], i * ir[4] + ir[5], i * ir[7] + ir[8]]
    }

    #[inline(always)]
    pub fn row(&self, i: usize, width: usize, mut f: impl FnMut(usize, &[f64], &[f64])) {
        let [mut hx, mut hy, mut hw] = self.row_start(i);
        let (d0, d1, d2) = (self.ir[0], self.ir[3], self.ir[6]);
        let (mut bx, mut by, mut bw) = ([0.0; BLOCK], [0.0; BLOCK], [0.0; BLOCK]);
        let (mut u, mut v) = ([0.0; BLOCK], [0.0; BLOCK]);
        let mut s = [[0.0; BLOCK]; 5];
        let mut x = 0;
        while x < width {
            let n = BLOCK.min(width - x);
            for k in 0..n {
                (bx[k], by[k], bw[k]) = (hx, hy, hw);
                hx += d0;
                hy += d1;
                hw += d2;
            }
            self.eval_block(&bx[..n], &by[..n], &bw[..n], &mut u[..n], &mut v[..n], &mut s);
            f(x, &u[..n], &v[..n]);
            x += n;
        }
    }
}

const SPAN: usize = 64;
const NODES: usize = 6;
const SPANS: usize = BLOCK / (NODES + 2);
const FIT: f64 = 2e-4 * (TAB / 32) as f64;
const BEND: f64 = 1e-2 * (TAB / 32) as f64;
const MIN_DENOMINATOR: f64 = 0.05;
const MAX_NEAR: u8 = SPAN as u8 / 4;

/// Polynomials of degree 5 through 6 Chebyshev points of each 64 pixels; the error of such a fit is largest at both ends, where it is checked.
/// Pixels closer to a rounding limit than that error are calculated exactly.
struct Fit {
    at: [f64; NODES + 2],
    power: [[f64; NODES]; NODES],
    s: [f32; SPAN],
}

impl Fit {
    fn new() -> Fit {
        let mut at = [-1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        for (i, a) in at[2..].iter_mut().enumerate() {
            *a = ((2 * i + 1) as f64 * std::f64::consts::PI / (2 * NODES) as f64).cos();
        }
        let mut power = [[0.0; NODES]; NODES];
        for i in 0..NODES {
            let mut p = [0.0; NODES];
            p[0] = 1.0;
            for root in (0..NODES).filter(|&j| j != i).map(|j| at[2 + j]) {
                for k in (0..NODES).rev() {
                    p[k] = (if k > 0 { p[k - 1] } else { 0.0 } - root * p[k]) / (at[2 + i] - root);
                }
            }
            for k in 0..NODES {
                power[k][i] = p[k];
            }
        }
        let half = SPAN as f64 / 2.0;
        Fit { at, power, s: std::array::from_fn(|i| ((i as f64 - half) / half) as f32) }
    }

    /// Whole part and polynomial of the values in units of 1/256 pixel, or None where the row is not smooth enough.
    #[inline(always)]
    fn coefficients(&self, v: &[f64]) -> Option<(i32, [f32; NODES], f32)> {
        let mut c = [0.0; NODES];
        for (c, row) in c.iter_mut().zip(&self.power) {
            for k in 0..NODES {
                *c += row[k] * v[2 + k];
            }
            *c *= TAB as f64;
        }
        let (even, odd) = (c[0] + c[2] + c[4], c[1] + c[3] + c[5]);
        let error = (even - odd - v[0] * TAB as f64).abs().max((even + odd - v[1] * TAB as f64).abs());
        let size: f64 = c[1..].iter().map(|c| c.abs()).sum();
        if !(error < FIT && size < 128.0 * TAB as f64 && c[5].abs() < BEND && c[0].abs() < 1e6 * (TAB / 32) as f64) {
            return None;
        }
        let whole = c[0].round_ties_even();
        c[0] -= whole;
        Some((whole as i32, c.map(|c| c as f32), (1e-5 + 2.0 * error + 12.0 * f32::EPSILON as f64 * (size + 1.0)) as f32))
    }

    #[inline(always)]
    fn round(&self, (whole, c, margin): (i32, [f32; NODES], f32), out: &mut [i32; SPAN], near: &mut [u8; SPAN]) {
        for k in 0..SPAN {
            let s = self.s[k];
            let v = ((((c[5] * s + c[4]) * s + c[3]) * s + c[2]) * s + c[1]) * s + c[0];
            let r = v.round_ties_even();
            near[k] |= ((v - r).abs() > 0.5 - margin) as u8;
            out[k] = whole + unsafe { r.to_int_unchecked::<i32>() };
        }
    }
}

impl UndistortModel {
    /// None where the value is so close to a rounding limit that the sums of `row` decide.
    fn exact(&self, i: usize, x: usize) -> Option<(i32, i32)> {
        let [a, b, c] = self.row_start(i);
        let n = x as f64;
        let (u, v) = self.eval(a + n * self.ir[0], b + n * self.ir[3], c + n * self.ir[6]);
        let clear = |v: f64| ((v * TAB as f64) - (v * TAB as f64).round_ties_even()).abs() < 0.5 - 1e-6;
        (clear(u) && clear(v)).then(|| (cv_round(u * TAB as f64), cv_round(v * TAB as f64)))
    }

    /// The fit only sees 8 points of each span, so a pole between them must be excluded here: no change of sign of the homography's w in the row, and
    /// the distortion denominator stays away from 0 up to the largest radius, which is at an end of the row.
    fn without_pole(&self, i: usize, width: usize) -> bool {
        let [a, b, c] = self.row_start(i);
        let n = (width.div_ceil(SPAN) * SPAN) as f64;
        let end = [a + n * self.ir[0], b + n * self.ir[3], c + n * self.ir[6]];
        let r2 = |[x, y, w]: [f64; 3]| (x * x + y * y) / (w * w);
        let far = r2([a, b, c]).max(r2(end));
        let [_, _, _, _, _, k4, k5, k6, ..] = self.k;
        let denominator = |t: f64| 1.0 + ((k6 * t + k5) * t + k4) * t;
        let q = -k5 - k5.signum() * (k5 * k5 - 3.0 * k6 * k4).sqrt();
        c * end[2] > 0.0 && [far, q / (3.0 * k6), k4 / q].into_iter().all(|t| !(t > 0.0 && t <= far) || denominator(t) > MIN_DENOMINATOR)
    }

    /// Same output as `row` with `emit_fixed`; false where the row is not smooth enough, the output is then incomplete.
    #[inline(always)]
    fn fixed_row(&self, fit: &Fit, i: usize, xy: &mut [i16], frac: &mut [u16]) -> bool {
        let width = frac.len();
        let [a, b, c] = self.row_start(i);
        let (d0, d1, d2) = (self.ir[0], self.ir[3], self.ir[6]);
        let cheap = self.no_dist && self.no_tilt; // One division per pixel, faster than the fit
        if cheap || !self.without_pole(i, width) {
            return false;
        }
        let half = SPAN as f64 / 2.0;
        let (mut bx, mut by, mut bw) = ([0.0; BLOCK], [0.0; BLOCK], [0.0; BLOCK]);
        let (mut u, mut v) = ([0.0; BLOCK], [0.0; BLOCK]);
        let mut scratch = [[0.0; BLOCK]; 5];
        let (mut iu, mut iv) = ([0i32; SPAN], [0i32; SPAN]);
        for first in (0..width).step_by(SPANS * SPAN) {
            let n = (width - first).div_ceil(SPAN).min(SPANS) * (NODES + 2);
            for k in 0..n {
                let n = (first + k / (NODES + 2) * SPAN) as f64 + half + half * fit.at[k % (NODES + 2)];
                (bx[k], by[k], bw[k]) = (a + n * d0, b + n * d1, c + n * d2);
            }
            self.eval_block(&bx[..n], &by[..n], &bw[..n], &mut u[..n], &mut v[..n], &mut scratch);
            for (j, x) in (first..width.min(first + SPANS * SPAN)).step_by(SPAN).enumerate() {
                let n = SPAN.min(width - x);
                let nodes = (NODES + 2) * j..(NODES + 2) * (j + 1);
                let (Some(cu), Some(cv)) = (fit.coefficients(&u[nodes.clone()]), fit.coefficients(&v[nodes])) else {
                    return false;
                };
                let mut near = [0u8; SPAN];
                fit.round(cu, &mut iu, &mut near);
                fit.round(cv, &mut iv, &mut near);
                let close = near.iter().sum::<u8>();
                if close > MAX_NEAR {
                    return false;
                }
                if close != 0 {
                    for k in (0..n).filter(|&k| near[k] != 0) {
                        let Some(p) = self.exact(i, x + k) else { return false };
                        (iu[k], iv[k]) = p;
                    }
                }
                for (k, p) in xy[2 * x..2 * (x + n)].chunks_exact_mut(2).enumerate() {
                    p[0] = (iu[k] >> BITS) as i16;
                    p[1] = (iv[k] >> BITS) as i16;
                }
                for (k, f) in frac[x..x + n].iter_mut().enumerate() {
                    *f = fixed(iu[k], iv[k]);
                }
            }
        }
        true
    }
}

#[inline(always)]
fn fixed(iu: i32, iv: i32) -> u16 {
    ((iv & (TAB - 1)) * TAB + (iu & (TAB - 1))) as u16
}

#[inline(always)]
pub fn emit_float_xy(xy: &mut [f32], u: &[f64], v: &[f64]) {
    for k in 0..u.len() {
        xy[2 * k] = u[k] as f32;
        xy[2 * k + 1] = v[k] as f32;
    }
}

#[inline(always)]
pub fn emit_fixed(xy: &mut [i16], a: &mut [u16], u: &[f64], v: &[f64]) {
    let (mut iu, mut iv) = ([0i32; BLOCK], [0i32; BLOCK]);
    let n = u.len();
    for k in 0..n {
        iu[k] = cv_round(u[k] * TAB as f64);
        iv[k] = cv_round(v[k] * TAB as f64);
    }
    for (k, p) in xy[..2 * n].chunks_exact_mut(2).enumerate() {
        p[0] = (iu[k] >> BITS) as i16;
        p[1] = (iv[k] >> BITS) as i16;
    }
    for k in 0..n {
        a[k] = fixed(iu[k], iv[k]);
    }
}

fn model_from_c(camera: *const f64, dist: *const f64, n_dist: i32, rotation: *const f64, new_camera: *const f64) -> Result<UndistortModel> {
    let k: [f64; 9] = array(camera)?;
    let d = doubles(dist, n_dist)?.unwrap_or(&[]);
    let r: Option<[f64; 9]> = if rotation.is_null() { None } else { Some(array(rotation)?) };
    UndistortModel::new(&k, d, r.as_ref(), &array(new_camera)?).ok_or(Error::Arg)
}

fn opt<'a, T: Pixel>(p: *const DaiImage, channels: usize) -> Result<Option<PlaneMut<'a, T>>> {
    if p.is_null() {
        Ok(None)
    } else {
        dst::<T>(p, channels).map(Some)
    }
}

struct MapOut<'a> {
    x: Option<PlaneMut<'a, f32>>,
    y: Option<PlaneMut<'a, f32>>,
    xy: Option<PlaneMut<'a, f32>>,
    fixed: Option<(PlaneMut<'a, i16>, PlaneMut<'a, u16>)>,
}

impl MapOut<'_> {
    fn size(&self) -> Result<(usize, usize)> {
        let mut sizes = Vec::new();
        let mut ranges = Vec::new();
        let mut add = |w: usize, h: usize, r: (*const u8, *const u8)| {
            sizes.push((w, h));
            ranges.push(r);
        };
        if let Some(p) = &self.x {
            add(p.width(), p.height(), p.byte_range());
        }
        if let Some(p) = &self.y {
            add(p.width(), p.height(), p.byte_range());
        }
        if let Some(p) = &self.xy {
            add(p.width(), p.height(), p.byte_range());
        }
        if let Some((a, b)) = &self.fixed {
            add(a.width(), a.height(), a.byte_range());
            add(b.width(), b.height(), b.byte_range());
        }
        let first = *sizes.first().ok_or(Error::Null)?;
        require(sizes.iter().all(|&s| s == first))?;
        no_overlap(&ranges, &[])?;
        Ok(first)
    }

    #[inline(always)]
    fn rows(&self, m: &UndistortModel, width: usize, band: Range<usize>) {
        let (mut x, mut y, mut xy) = unsafe { (band_of(&self.x, &band), band_of(&self.y, &band), band_of(&self.xy, &band)) };
        let mut fixed = self.fixed.as_ref().map(|(a, f)| unsafe { (a.band(band.clone()), f.band(band.clone())) });
        if let (None, None, None, Some((a, f))) = (&x, &y, &xy, fixed.as_mut()) {
            let fit = Fit::new();
            for i in band.clone() {
                let (a, f) = (&mut a.row_mut(i - band.start)[..2 * width], &mut f.row_mut(i - band.start)[..width]);
                if !m.fixed_row(&fit, i, a, f) {
                    m.row(
                        i,
                        width,
                        #[inline(always)]
                        |at, u, v| emit_fixed(&mut a[2 * at..], &mut f[at..], u, v),
                    );
                }
            }
            return;
        }
        for i in band.clone() {
            let r = i - band.start;
            let mut rx = x.as_mut().map(|p| p.row_mut(r));
            let mut ry = y.as_mut().map(|p| p.row_mut(r));
            let mut rxy = xy.as_mut().map(|p| p.row_mut(r));
            let mut rf = fixed.as_mut().map(|(a, f)| (a.row_mut(r), f.row_mut(r)));
            m.row(
                i,
                width,
                #[inline(always)]
                |at, u, v| {
                    if let Some(rx) = rx.as_mut() {
                        emit_one(&mut rx[at..], u);
                    }
                    if let Some(ry) = ry.as_mut() {
                        emit_one(&mut ry[at..], v);
                    }
                    if let Some(rxy) = rxy.as_mut() {
                        emit_float_xy(&mut rxy[2 * at..], u, v);
                    }
                    if let Some((a, f)) = rf.as_mut() {
                        emit_fixed(&mut a[2 * at..], &mut f[at..], u, v);
                    }
                },
            );
        }
    }
}

unsafe fn band_of<'a, T>(p: &Option<PlaneMut<'a, T>>, r: &Range<usize>) -> Option<PlaneMut<'a, T>> {
    p.as_ref().map(|p| unsafe { p.band(r.clone()) })
}

#[inline(always)]
fn emit_one(out: &mut [f32], u: &[f64]) {
    for k in 0..u.len() {
        out[k] = u[k] as f32;
    }
}

export! {
    fn dai_calib_init_undistort_rectify_map(
        camera: *const f64,
        dist: *const f64,
        n_dist: i32,
        rotation: *const f64,
        new_camera: *const f64,
        map_x: *const DaiImage,
        map_y: *const DaiImage,
        fixed_xy: *const DaiImage,
        fixed_frac: *const DaiImage
    ) {
        let interleaved = !map_x.is_null() && map_y.is_null();
        let fixed = match (opt::<i16>(fixed_xy, 2)?, opt::<u16>(fixed_frac, 1)?) {
            (Some(a), Some(f)) => Some((a, f)),
            (None, None) => None,
            _ => return Err(Error::Null),
        };
        let out = MapOut {
            x: if interleaved { None } else { opt(map_x, 1)? },
            y: opt(map_y, 1)?,
            xy: if interleaved { opt(map_x, 2)? } else { None },
            fixed,
        };
        require(out.x.is_some() == out.y.is_some())?;
        let (w, h) = out.size()?;
        let m = model_from_c(camera, dist, n_dist, rotation, new_camera)?;
        par::rows(h, 1, (w * h) as f64 * NS_PER_PX, |band| simd::dispatch_avx512(#[inline(always)] || out.rows(&m, w, band)));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fitted_rows_equal_the_rows_calculated_at_every_pixel() {
        let mut seed = 11u64;
        let mut next = move |lo: f64, hi: f64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            lo + (hi - lo) * (seed % 1_000_003) as f64 / 1_000_003.0
        };
        let fit = Fit::new();
        let (mut fitted, mut rows) = (0, 0);
        for case in 0..200 {
            let f = next(300.0, 1500.0);
            let camera = [f, 0.0, next(500.0, 700.0), 0.0, f * next(0.99, 1.01), next(300.0, 500.0), 0.0, 0.0, 1.0];
            let zoom = next(0.6, 2.0);
            let new_camera = [f * zoom, 0.0, next(0.0, 900.0), 0.0, f * zoom, next(0.0, 600.0), 0.0, 0.0, 1.0];
            let (a, b) = (next(-0.05, 0.05), next(-0.05, 0.05));
            let r = [a.cos(), -a.sin(), b, a.sin(), a.cos(), -b, -b, b, 1.0];
            let limits = [0.3, 0.2, 0.002, 0.002, 0.05, 0.3, 0.2, 0.05, 0.002, 0.002, 0.002, 0.002, 0.01, 0.01];
            let dist: Vec<f64> = limits[..[4, 5, 8, 14][case % 4]].iter().map(|&l| next(-l, l)).collect();
            let m = UndistortModel::new(&camera, &dist, Some(&r), &new_camera).unwrap();
            let width = [1280, 1920, 65, 7, 641][case % 5];
            for i in (0..800).step_by(97) {
                let (mut xy, mut frac) = (vec![0i16; 2 * width], vec![0u16; width]);
                rows += 1;
                if !m.fixed_row(&fit, i, &mut xy, &mut frac) {
                    continue;
                }
                fitted += 1;
                let (mut exact_xy, mut exact_frac) = (vec![0i16; 2 * width], vec![0u16; width]);
                m.row(i, width, |at, u, v| emit_fixed(&mut exact_xy[2 * at..], &mut exact_frac[at..], u, v));
                assert!(xy == exact_xy && frac == exact_frac, "case {case} row {i}");
            }
        }
        assert!(fitted * 10 > rows * 8, "{fitted} of {rows} rows fitted");
    }

    fn is_fitted_and_equal(camera: [f64; 9], dist: &[f64], new_camera: [f64; 9], width: usize) -> (bool, bool) {
        let m = UndistortModel::new(&camera, dist, None, &new_camera).unwrap();
        let (mut xy, mut frac) = (vec![0i16; 2 * width], vec![0u16; width]);
        let fitted = m.fixed_row(&Fit::new(), 0, &mut xy, &mut frac);
        let (mut exact_xy, mut exact_frac) = (vec![0i16; 2 * width], vec![0u16; width]);
        m.row(0, width, |at, u, v| emit_fixed(&mut exact_xy[2 * at..], &mut exact_frac[at..], u, v));
        (fitted, xy == exact_xy && frac == exact_frac)
    }

    #[test]
    fn rows_with_a_pole_between_the_points_of_the_fit_are_not_fitted() {
        let camera = [32.0, 0.0, 0.0, 0.0, 32.0, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(is_fitted_and_equal(camera, &[-0.1, 0.0, 0.0, 0.0, 0.0, -0.1, 0.0, 0.0], camera, 64), (true, true));
        assert!(!is_fitted_and_equal(camera, &[-1.0, 0.0, 0.0, 0.0, 0.0, -1.0 + 1e-8, 0.0, 0.0], camera, 64).0);
        assert!(!is_fitted_and_equal(camera, &[-2.0, 1.0, 0.0, 0.0, 0.0, -2.0, 1.0 + 1e-8, 0.0], camera, 64).0);
    }

    #[test]
    fn rows_without_a_lens_or_with_all_pixels_near_a_rounding_limit_are_not_fitted() {
        let camera = |u0: f64| [512.0, 0.0, u0, 0.0, 512.0, 0.0, 0.0, 0.0, 1.0];
        let tiny = [1e-15, 0.0, 0.0, 0.0];
        assert!(is_fitted_and_equal(camera(0.0), &tiny, camera(0.0), 1024) == (true, true));
        let half = 0.5 / TAB as f64;
        assert!(!is_fitted_and_equal(camera(half), &tiny, camera(0.0), 1024).0);
        assert!(!is_fitted_and_equal(camera(half + 1e-7), &tiny, camera(0.0), 1024).0);
        assert!(!is_fitted_and_equal(camera(0.0), &[], camera(0.0), 1024).0);
    }
}
