// Ported from OpenCV 4.11.0 modules/calib3d/src/undistort.dispatch.cpp, modules/calib3d/src/undistort.simd.hpp, modules/calib3d/src/distortion_model.hpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::doubles;
use crate::abi::array;
use crate::abi::{dst, export, no_overlap, require, DaiImage, Error, Pixel, Result};
use crate::mat3::Mat3;
use crate::num::cv_round;
use crate::plane::PlaneMut;
use crate::{par, simd};

const BITS: i32 = 5;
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
