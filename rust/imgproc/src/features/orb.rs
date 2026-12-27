// Ported from OpenCV 4.11.0 modules/features2d/src/orb.cpp, modules/core/src/mathfuncs_core.simd.hpp, license: notices/opencv-derived-LICENSE

use super::pattern::BIT_PATTERN_31;
use crate::abi::{export, no_overlap, require, src, values, values_mut, DaiImage, Result};
use crate::num::{cv_ceil_f32, cv_floor_f32, cv_round, cv_round_f32};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

const LEVELS: usize = 8;
const SCALE_FACTOR: f64 = 1.2f32 as f64;
const PATCH_SIZE: i32 = 31;
const HARRIS_K: f32 = 0.04;
const PATTERN_REACH: i32 = 18;

export! {
    fn dai_features_orb_level_features(nfeatures: i32, out: *mut i32) {
        require(nfeatures >= 0)?;
        let out = values_mut(out, LEVELS)?;
        let factor = (1.0 / SCALE_FACTOR) as f32;
        let mut desired = nfeatures as f32 * (1.0 - factor) / (1.0 - (factor as f64).powf(LEVELS as f64) as f32);
        let mut sum = 0;
        for n in &mut out[..LEVELS - 1] {
            *n = cv_round_f32(desired);
            sum += *n;
            desired *= factor;
        }
        out[LEVELS - 1] = (nfeatures - sum).max(0);
        Ok(())
    }

    fn dai_features_orb_harris(layer: *const DaiImage, xs: *const f32, ys: *const f32, n: u32, responses: *mut f32) {
        let p = src::<u8>(layer, 1)?;
        let centers = centers(&p, xs, ys, n, 4)?;
        per_point(values_mut(responses, n as usize)?, 1, NS_PER_HARRIS, #[inline(always)] |i, o| o[0] = harris(&p, centers[i]));
        Ok(())
    }

    fn dai_features_orb_angles(layer: *const DaiImage, xs: *const f32, ys: *const f32, n: u32, angles: *mut f32) {
        let p = src::<u8>(layer, 1)?;
        let centers = centers(&p, xs, ys, n, PATCH_SIZE / 2)?;
        let umax = umax();
        per_point(values_mut(angles, n as usize)?, 1, NS_PER_ANGLE, #[inline(always)] |i, o| o[0] = ic_angle(&p, centers[i], &umax));
        Ok(())
    }

    fn dai_features_orb_descriptors(blurred: *const DaiImage, xs: *const f32, ys: *const f32, angles: *const f32, n: u32, desc: *mut u8) {
        let p = src::<u8>(blurred, 1)?;
        let (centers, angles) = (centers(&p, xs, ys, n, PATTERN_REACH)?, values(angles, n as usize)?);
        let desc = values_mut(desc, 32 * n as usize)?;
        let range = desc.as_ptr_range();
        no_overlap(&[(range.start, range.end)], &[p.byte_range()])?;
        per_point(desc, 32, NS_PER_DESCRIPTOR, #[inline(always)] |i, o| descriptor(&p, centers[i], angles[i], o));
        Ok(())
    }
}

const NS_PER_HARRIS: f64 = 300.0;
const NS_PER_ANGLE: f64 = 400.0;
const NS_PER_DESCRIPTOR: f64 = 2000.0;

fn centers(p: &Plane<u8>, xs: *const f32, ys: *const f32, n: u32, reach: i32) -> Result<Vec<(usize, usize)>> {
    let at = |v: f32, len: usize| {
        let v = cv_round_f32(v);
        require(v >= reach && v < len as i32 - reach).map(|()| v as usize)
    };
    values(xs, n as usize)?.iter().zip(values(ys, n as usize)?).map(|(&x, &y)| Ok((at(x, p.width())?, at(y, p.height())?))).collect()
}

fn per_point<T: Send + Sync>(out: &mut [T], each: usize, ns_per_point: f64, f: impl Fn(usize, &mut [T]) + Sync) {
    let n = out.len() / each;
    let mut plane = unsafe { PlaneMut::from_raw(out.as_mut_ptr(), each as isize, each, n, 1) };
    par::rows_mut(&mut plane, 1, n as f64 * ns_per_point, |mut band, r| {
        simd::dispatch(
            #[inline(always)]
            || {
                for (j, i) in r.enumerate() {
                    f(i, band.row_mut(j));
                }
            },
        )
    });
}

#[inline(always)]
fn harris(p: &Plane<u8>, c: (usize, usize)) -> f32 {
    const BLOCK: usize = 7;
    let scale = 1.0f32 / ((1 << 2) as f32 * BLOCK as f32 * 255.0f32);
    let scale_sq_sq = scale * scale * scale * scale;
    let (x0, y0) = (c.0 - BLOCK / 2, c.1 - BLOCK / 2);
    let (mut a, mut b, mut cc) = (0i32, 0i32, 0i32);
    for i in 0..BLOCK {
        let (up, row, down) = (p.row(y0 + i - 1), p.row(y0 + i), p.row(y0 + i + 1));
        for j in 0..BLOCK {
            let x = x0 + j;
            let px = |r: &[u8], dx: isize| r[(x as isize + dx) as usize] as i32;
            let ix = (px(row, 1) - px(row, -1)) * 2 + (px(up, 1) - px(up, -1)) + (px(down, 1) - px(down, -1));
            let iy = (px(down, 0) - px(up, 0)) * 2 + (px(down, -1) - px(up, -1)) + (px(down, 1) - px(up, 1));
            a += ix * ix;
            b += iy * iy;
            cc += ix * iy;
        }
    }
    let (fa, fb, fc) = (a as f32, b as f32, cc as f32);
    (fa * fb - fc * fc - HARRIS_K * (fa + fb) * (fa + fb)) * scale_sq_sq
}

fn umax() -> [i32; 17] {
    let half = PATCH_SIZE / 2;
    let mut umax = [0i32; 17];
    let vmax = cv_floor_f32(half as f32 * 2.0f32.sqrt() / 2.0 + 1.0);
    let vmin = cv_ceil_f32(half as f32 * 2.0f32.sqrt() / 2.0);
    for v in 0..=vmax {
        umax[v as usize] = cv_round(((half * half - v * v) as f64).sqrt());
    }
    let mut v0 = 0usize;
    let mut v = half;
    while v >= vmin {
        while umax[v0] == umax[v0 + 1] {
            v0 += 1;
        }
        umax[v as usize] = v0 as i32;
        v0 += 1;
        v -= 1;
    }
    umax
}

#[inline(always)]
fn ic_angle(p: &Plane<u8>, c: (usize, usize), umax: &[i32; 17]) -> f32 {
    let half = (PATCH_SIZE / 2) as isize;
    let (cx, cy) = (c.0 as isize, c.1);
    let center = p.row(cy);
    let (mut m01, mut m10) = (0i32, 0i32);
    for u in -half..=half {
        m10 += u as i32 * center[(cx + u) as usize] as i32;
    }
    #[allow(clippy::needless_range_loop, reason = "the enumerate-take-skip chain stays a call in the SIMD body")]
    for v in 1..=half as usize {
        let (plus, minus) = (p.row(cy + v), p.row(cy - v));
        let d = umax[v] as isize;
        let mut v_sum = 0i32;
        for u in -d..=d {
            let (vp, vm) = (plus[(cx + u) as usize] as i32, minus[(cx + u) as usize] as i32);
            v_sum += vp - vm;
            m10 += u as i32 * (vp + vm);
        }
        m01 += v as i32 * v_sum;
    }
    fast_atan2(m01 as f32, m10 as f32)
}

#[inline(always)]
pub fn fast_atan2(y: f32, x: f32) -> f32 {
    let deg = (180.0 / std::f64::consts::PI) as f32;
    #[allow(clippy::excessive_precision, reason = "the literals of OpenCV")]
    let (p1, p3, p5, p7) = (0.9997878412794807_f32 * deg, -0.3258083974640975_f32 * deg, 0.1555786518463281_f32 * deg, -0.04432655554792128_f32 * deg);
    let eps = f64::EPSILON as f32;
    let (ax, ay) = (x.abs(), y.abs());
    let mut a = if ax >= ay {
        let c = ay / (ax + eps);
        let c2 = c * c;
        (((p7 * c2 + p5) * c2 + p3) * c2 + p1) * c
    } else {
        let c = ax / (ay + eps);
        let c2 = c * c;
        90.0 - (((p7 * c2 + p5) * c2 + p3) * c2 + p1) * c
    };
    if x < 0.0 {
        a = 180.0 - a;
    }
    if y < 0.0 {
        a = 360.0 - a;
    }
    a
}

#[inline(always)]
fn descriptor(p: &Plane<u8>, c: (usize, usize), angle_deg: f32, out: &mut [u8]) {
    const SIDE: usize = 2 * PATTERN_REACH as usize + 1;
    let angle = angle_deg * (std::f64::consts::PI / 180.0f32 as f64) as f32;
    let (sin, cos) = (angle as f64).sin_cos();
    let (a, b) = (cos as f32, sin as f32);
    let r = PATTERN_REACH as usize;
    let mut patch = [0u8; SIDE * SIDE];
    for (j, dst) in patch.chunks_exact_mut(SIDE).enumerate() {
        dst.copy_from_slice(&p.row(c.1 - r + j)[c.0 - r..c.0 + r + 1]);
    }
    let (px, py) = (&PATTERN_POINTS.0, &PATTERN_POINTS.1);
    let mut ofs = [0usize; 512];
    for k in 0..512 {
        let ix = cv_round_f32(px[k] * a - py[k] * b);
        let iy = cv_round_f32(px[k] * b + py[k] * a);
        ofs[k] = ((iy + PATTERN_REACH) as usize * SIDE + (ix + PATTERN_REACH) as usize).min(SIDE * SIDE - 1);
    }
    for (o, pairs) in out.iter_mut().zip(ofs.chunks_exact(16)) {
        let mut val = 0u8;
        for bit in 0..8 {
            val |= ((patch[pairs[2 * bit]] < patch[pairs[2 * bit + 1]]) as u8) << bit;
        }
        *o = val;
    }
}

const PATTERN_POINTS: ([f32; 512], [f32; 512]) = {
    let (mut x, mut y) = ([0f32; 512], [0f32; 512]);
    let mut i = 0;
    while i < 256 {
        let q = BIT_PATTERN_31[i];
        x[2 * i] = q[0] as f32;
        y[2 * i] = q[1] as f32;
        x[2 * i + 1] = q[2] as f32;
        y[2 * i + 1] = q[3] as f32;
        i += 1;
    }
    (x, y)
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotated_pattern_stays_in_reach() {
        for tenth in 0..3600 {
            let angle = (tenth as f32 / 10.0) * (std::f64::consts::PI / 180.0f32 as f64) as f32;
            let (sin, cos) = (angle as f64).sin_cos();
            let (a, b) = (cos as f32, sin as f32);
            for k in 0..512 {
                let (x, y) = (PATTERN_POINTS.0[k], PATTERN_POINTS.1[k]);
                assert!(cv_round_f32(x * a - y * b).abs() <= PATTERN_REACH);
                assert!(cv_round_f32(x * b + y * a).abs() <= PATTERN_REACH);
            }
        }
    }
}
