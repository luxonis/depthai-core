// Ported from OpenCV 4.11.0 modules/stitching/src/warpers.cpp, modules/stitching/include/opencv2/stitching/detail/warpers_inl.hpp, modules/core/src/lapack.cpp, modules/core/src/matmul.simd.hpp, license: notices/opencv-derived-LICENSE

use super::read;
use crate::abi::{dst, export, no_overlap, require, DaiImage, Error, Result};
use crate::mat3::{mul_f32, Mat3};
use crate::num::{cv_round_f32, saturate_cast};
use crate::{par, simd};
use std::f32::consts::PI;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: [f64; 3] = [2.0, 2.0, 3.0];
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: [f64; 3] = [0.5, 0.5, 0.7];
#[cfg(target_arch = "aarch64")]
const FIXED_NS_PER_PX: f64 = 1.0;
#[cfg(not(target_arch = "aarch64"))]
const FIXED_NS_PER_PX: f64 = 0.3;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Plane,
    Cylindrical,
    Spherical,
}

struct Projector {
    kind: Kind,
    scale: f32,
    k: [f32; 9],
    rinv: [f32; 9],
    r_kinv: [f32; 9],
    k_rinv: [f32; 9],
}

impl Projector {
    fn new(kind: i32, scale: f32, k: [f32; 9], r: [f32; 9]) -> Result<Projector> {
        let kind = match kind {
            0 => Kind::Plane,
            1 => Kind::Cylindrical,
            2 => Kind::Spherical,
            _ => return Err(Error::Arg),
        };
        if !(scale.is_finite() && scale > 0.0) || k.iter().chain(&r).any(|v| !v.is_finite()) {
            return Err(Error::Arg);
        }
        let kinv = Mat3::from_f32(&k).inverse().ok_or(Error::Arg)?.to_f32();
        let rinv = Mat3::from_f32(&r).transpose().to_f32();
        Ok(Projector { kind, scale, k, rinv, r_kinv: mul_f32(&r, &kinv), k_rinv: mul_f32(&k, &rinv) })
    }

    #[inline(always)]
    fn forward(&self, x: f32, y: f32) -> (f32, f32) {
        let m = &self.r_kinv;
        let x_ = m[0] * x + m[1] * y + m[2];
        let y_ = m[3] * x + m[4] * y + m[5];
        let z_ = m[6] * x + m[7] * y + m[8];
        match self.kind {
            Kind::Plane => (self.scale * (x_ / z_), self.scale * (y_ / z_)),
            Kind::Cylindrical => (self.scale * x_.atan2(z_), self.scale * y_ / (x_ * x_ + z_ * z_).sqrt()),
            Kind::Spherical => {
                let w = y_ / (x_ * x_ + y_ * y_ + z_ * z_).sqrt();
                (self.scale * x_.atan2(z_), self.scale * (PI - (if w.is_nan() { 0.0 } else { w }).acos()))
            }
        }
    }

    fn columns(&self, tl_x: i32, w: usize) -> (Vec<f32>, Vec<f32>) {
        let us = (0..w).map(|c| (tl_x as i64 + c as i64) as i32 as f32 / self.scale);
        match self.kind {
            Kind::Plane => (us.collect(), Vec::new()),
            Kind::Cylindrical | Kind::Spherical => us.map(|u| (u.sin(), u.cos())).unzip(),
        }
    }

    #[inline(always)]
    fn backward_row(&self, v: f32, ca: &[f32], cb: &[f32], xr: &mut [f32], yr: &mut [f32]) {
        let m = &self.k_rinv;
        let v = v / self.scale;
        #[inline(always)]
        fn project(x: f32, y: f32, z: f32, xo: &mut f32, yo: &mut f32) {
            let (qx, qy) = (x / z, y / z);
            (*xo, *yo) = if z > 0.0 { (qx, qy) } else { (-1.0, -1.0) };
        }
        match self.kind {
            Kind::Plane => {
                let (bx, by, bz) = (m[1] * v, m[4] * v, m[7] * v);
                for ((xo, yo), &u) in xr.iter_mut().zip(yr.iter_mut()).zip(ca) {
                    let (x, y, z) = (m[0] * u + bx + m[2], m[3] * u + by + m[5], m[6] * u + bz + m[8]);
                    (*xo, *yo) = (x / z, y / z);
                }
            }
            Kind::Cylindrical => {
                let (bx, by, bz) = (m[1] * v, m[4] * v, m[7] * v);
                for (((xo, yo), &s), &c) in xr.iter_mut().zip(yr.iter_mut()).zip(ca).zip(cb) {
                    project(m[0] * s + bx + m[2] * c, m[3] * s + by + m[5] * c, m[6] * s + bz + m[8] * c, xo, yo);
                }
            }
            Kind::Spherical => {
                let (sinv, cosv) = ((PI - v).sin(), (PI - v).cos());
                let (bx, by, bz) = (m[1] * cosv, m[4] * cosv, m[7] * cosv);
                for (((xo, yo), &s), &c) in xr.iter_mut().zip(yr.iter_mut()).zip(ca).zip(cb) {
                    let (x_, z_) = (sinv * s, sinv * c);
                    project(m[0] * x_ + bx + m[2] * z_, m[3] * x_ + by + m[5] * z_, m[6] * x_ + bz + m[8] * z_, xo, yo);
                }
            }
        }
    }

    fn roi(&self, w: i32, h: i32) -> Result<[i32; 4]> {
        let mut b = Bounds::new();
        match self.kind {
            Kind::Plane => {
                let (wf, hf) = ((w - 1) as f32, (h - 1) as f32);
                for (x, y) in [(0.0, 0.0), (0.0, hf), (wf, 0.0), (wf, hf)] {
                    b.add(self.forward(x, y));
                }
            }
            Kind::Cylindrical | Kind::Spherical => self.walk_border(w, h, &mut b),
        }
        if self.kind == Kind::Spherical {
            self.pole_rule(w, h, &mut b);
        }
        b.ints()
    }

    fn walk_border(&self, w: i32, h: i32, b: &mut Bounds) {
        let mut x = 0.0f32;
        while x < w as f32 {
            b.add(self.forward(x, 0.0));
            b.add(self.forward(x, (h - 1) as f32));
            x += 1.0;
        }
        for y in 0..h {
            b.add(self.forward(0.0, y as f32));
            b.add(self.forward((w - 1) as f32, y as f32));
        }
    }

    fn pole_rule(&self, w: i32, h: i32, b: &mut Bounds) {
        let (k, x, z) = (&self.k, self.rinv[1], self.rinv[7]);
        for (y, v) in [(self.rinv[4], (std::f64::consts::PI * self.scale as f64) as f32), (-self.rinv[4], 0.0)] {
            if y > 0.0 {
                let x_ = (k[0] * x + k[1] * y) / z + k[2];
                let y_ = k[4] * y / z + k[5];
                if x_ > 0.0 && x_ < w as f32 && y_ > 0.0 && y_ < h as f32 {
                    b.add((0.0, v));
                }
            }
        }
    }
}

struct Bounds {
    tl: (f32, f32),
    br: (f32, f32),
}

impl Bounds {
    fn new() -> Bounds {
        Bounds { tl: (f32::MAX, f32::MAX), br: (-f32::MAX, -f32::MAX) }
    }
    #[inline(always)]
    fn add(&mut self, (u, v): (f32, f32)) {
        self.tl = (if u < self.tl.0 { u } else { self.tl.0 }, if v < self.tl.1 { v } else { self.tl.1 });
        self.br = (if self.br.0 < u { u } else { self.br.0 }, if self.br.1 < v { v } else { self.br.1 });
    }
    fn ints(self) -> Result<[i32; 4]> {
        let c = |v: f32| if v > -2147483648.0 && v < 2147483648.0 { Ok(v as i32) } else { Err(Error::Arg) };
        Ok([c(self.tl.0)?, c(self.tl.1)?, c(self.br.0)?, c(self.br.1)?])
    }
}

#[inline(always)]
fn fixed_row(xs: &[f32], ys: &[f32], xy: &mut [i16], frac: &mut [u16], mask: &mut [u8], src_w: u32, src_h: u32) {
    for ((((&x, &y), q), f), m) in xs.iter().zip(ys).zip(xy.chunks_exact_mut(2)).zip(frac.iter_mut()).zip(mask.iter_mut()) {
        let (ix, iy) = (cv_round_f32(x * 32.0), cv_round_f32(y * 32.0));
        q[0] = saturate_cast::<i16, i32>(ix >> 5);
        q[1] = saturate_cast::<i16, i32>(iy >> 5);
        *f = ((iy & 31) * 32 + (ix & 31)) as u16;
        let (sx, sy) = (saturate_cast::<i16, i32>(cv_round_f32(x)), saturate_cast::<i16, i32>(cv_round_f32(y)));
        *m = if (sx as i32 as u32) < src_w && (sy as i32 as u32) < src_h { 255 } else { 0 };
    }
}

export! {
    fn dai_stitch_warp_roi(kind: i32, scale: f32, k: *const f32, r: *const f32, width: i32, height: i32, roi: *mut i32) {
        let p = Projector::new(kind, scale, read::<f32, 9>(k)?, read::<f32, 9>(r)?)?;
        require(width > 0 && height > 0)?;
        if roi.is_null() {
            return Err(Error::Null);
        }
        let out = p.roi(width, height)?;
        unsafe { std::ptr::write_unaligned(roi as *mut [i32; 4], out) };
        Ok(())
    }

    fn dai_stitch_build_maps(kind: i32, scale: f32, k: *const f32, r: *const f32, tl_x: i32, tl_y: i32,
                             xmap: *const DaiImage, ymap: *const DaiImage) {
        let p = Projector::new(kind, scale, read::<f32, 9>(k)?, read::<f32, 9>(r)?)?;
        let (xm, ym) = (dst::<f32>(xmap, 1)?, dst::<f32>(ymap, 1)?);
        require(xm.width() == ym.width() && xm.height() == ym.height())?;
        let (w, h) = (xm.width(), xm.height());
        require((tl_x as i64 + w as i64) <= i32::MAX as i64 + 1 && (tl_y as i64 + h as i64) <= i32::MAX as i64 + 1)?;
        no_overlap(&[xm.byte_range(), ym.byte_range()], &[])?;
        let (ca, cb) = p.columns(tl_x, w);
        par::rows(h, 1, (w * h) as f64 * NS_PER_PX[p.kind as usize], |rows| {
            let (mut xb, mut yb) = unsafe { (xm.band(rows.clone()), ym.band(rows.clone())) };
            for (i, row) in rows.enumerate() {
                let v = (tl_y as i64 + row as i64) as i32 as f32;
                p.backward_row(v, &ca, &cb, xb.row_mut(i), yb.row_mut(i));
            }
        });
        Ok(())
    }

    fn dai_stitch_warp_maps(kind: i32, scale: f32, k: *const f32, r: *const f32, tl_x: i32, tl_y: i32, src_w: i32, src_h: i32,
                            xy: *const DaiImage, frac: *const DaiImage, mask: *const DaiImage) {
        let p = Projector::new(kind, scale, read::<f32, 9>(k)?, read::<f32, 9>(r)?)?;
        let (qm, fm, mm) = (dst::<i16>(xy, 2)?, dst::<u16>(frac, 1)?, dst::<u8>(mask, 1)?);
        let (w, h) = (qm.width(), qm.height());
        require(fm.width() == w && fm.height() == h && mm.width() == w && mm.height() == h && src_w > 0 && src_h > 0)?;
        require((tl_x as i64 + w as i64) <= i32::MAX as i64 + 1 && (tl_y as i64 + h as i64) <= i32::MAX as i64 + 1)?;
        no_overlap(&[qm.byte_range(), fm.byte_range(), mm.byte_range()], &[])?;
        let (ca, cb) = p.columns(tl_x, w);
        const CHUNK: usize = 256;
        par::rows(h, 1, (w * h) as f64 * (NS_PER_PX[p.kind as usize] + FIXED_NS_PER_PX), |rows| {
            let (mut qb, mut fb, mut mb) = unsafe { (qm.band(rows.clone()), fm.band(rows.clone()), mm.band(rows.clone())) };
            simd::dispatch(
                #[inline(always)]
                || {
                    let (mut xs, mut ys) = ([0f32; CHUNK], [0f32; CHUNK]);
                    for (i, row) in rows.clone().enumerate() {
                        let v = (tl_y as i64 + row as i64) as i32 as f32;
                        let (qr, fr, mr) = (qb.row_mut(i), fb.row_mut(i), mb.row_mut(i));
                        for c0 in (0..w).step_by(CHUNK) {
                            let n = CHUNK.min(w - c0);
                            let cbc = if cb.is_empty() { &cb[..] } else { &cb[c0..c0 + n] };
                            p.backward_row(v, &ca[c0..c0 + n], cbc, &mut xs[..n], &mut ys[..n]);
                            fixed_row(&xs[..n], &ys[..n], &mut qr[2 * c0..2 * (c0 + n)], &mut fr[c0..c0 + n], &mut mr[c0..c0 + n], src_w as u32, src_h as u32);
                        }
                    }
                },
            );
        });
        Ok(())
    }
}
