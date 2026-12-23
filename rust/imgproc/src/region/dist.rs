// Ported from OpenCV 4.11.0 modules/imgproc/src/distransform.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Result};
use crate::par;
use crate::plane::{Plane, PlaneMut};

const MAX_SIDE: usize = 65535;

export! {
    fn dai_region_distance_l1(src_img: *const DaiImage, dst_img: *const DaiImage) {
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<f32>(dst_img, 1)?);
        check(&s, &d)?;
        l1(&s, &mut d);
        Ok(())
    }

    fn dai_region_distance_l2_precise(src_img: *const DaiImage, dst_img: *const DaiImage) {
        let (s, mut d) = (src::<u8>(src_img, 1)?, dst::<f32>(dst_img, 1)?);
        check(&s, &d)?;
        l2_precise(&s, &mut d);
        Ok(())
    }
}

fn check(s: &Plane<u8>, d: &PlaneMut<f32>) -> Result {
    require(s.width() == d.width() && s.height() == d.height() && s.width() <= MAX_SIDE && s.height() <= MAX_SIDE)?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])
}

fn int_row<'a>(d: &'a mut PlaneMut<f32>, y: usize) -> &'a mut [u32] {
    let row = d.row_mut(y);
    unsafe { std::slice::from_raw_parts_mut(row.as_mut_ptr() as *mut u32, row.len()) }
}

const STEP: u32 = 1 << 16;
const DIST_MAX: u32 = u32::MAX - 2 * STEP;
const SCALE: f32 = 1.0 / 65536.0;

fn l1(s: &Plane<u8>, d: &mut PlaneMut<f32>) {
    let mut near = vec![DIST_MAX; s.width()];
    for y in 0..s.height() {
        let mut left = DIST_MAX;
        for ((o, &px), n) in int_row(d, y).iter_mut().zip(s.row(y)).zip(&mut near) {
            left = if px == 0 { 0 } else { ((*n).min(left) + STEP).min(DIST_MAX) };
            (*o, *n) = (left, left);
        }
    }
    near.fill(DIST_MAX);
    for y in (0..s.height()).rev() {
        let mut right = DIST_MAX;
        for (o, n) in int_row(d, y).iter_mut().zip(&mut near).rev() {
            right = (*o).min((*n).min(right) + STEP);
            *n = right;
            *o = (right as f32 * SCALE).to_bits();
        }
    }
}

fn sqr(i: usize, limit: usize) -> u32 {
    if i < limit {
        (i * i) as u32
    } else {
        u32::MAX
    }
}

#[cfg(target_arch = "aarch64")]
const L2_NS_PER_PX: f64 = 8.3;
#[cfg(not(target_arch = "aarch64"))]
const L2_NS_PER_PX: f64 = 9.8;

fn l2_precise(s: &Plane<u8>, d: &mut PlaneMut<f32>) {
    columns(s, d);
    let n = s.width();
    let inv: Vec<f32> = (0..n).map(|i| (0.5 / i as f64) as f32).collect();
    let work = (n * s.height()) as f64 * L2_NS_PER_PX;
    par::rows_mut(d, 1, work, |mut band, _| {
        let mut buf = Envelope { f: vec![0.0; n], z: vec![0.0; n + 1], v: vec![0; n] };
        for y in 0..band.height() {
            buf.row(band.row_mut(y), &inv);
        }
    });
}

fn columns(s: &Plane<u8>, d: &mut PlaneMut<f32>) {
    let (m, n) = (s.height(), s.width());
    let mut dist = vec![(m - 1) as u32; n];
    for y in (0..m).rev() {
        let below = int_row(d, y);
        for ((b, t), &px) in below.iter_mut().zip(dist.iter_mut()).zip(s.row(y)) {
            *t = if px == 0 { 0 } else { *t + 1 };
            *b = *t;
        }
    }
    dist.fill((m - 1) as u32);
    for y in 0..m {
        let row = int_row(d, y);
        for (r, t) in row.iter_mut().zip(dist.iter_mut()) {
            *t = (*t + 1).min(*r);
            *r = (sqr(*t as usize, m) as f32).to_bits();
        }
    }
}

struct Envelope {
    f: Vec<f32>,
    z: Vec<f32>,
    v: Vec<usize>,
}

impl Envelope {
    fn row(&mut self, d: &mut [f32], inv: &[f32]) {
        const INF: f32 = 1e15;
        let n = d.len();
        let sq = |i: usize| sqr(i, n);
        let (f, z, v) = (&mut self.f, &mut self.z, &mut self.v);
        v[0] = 0;
        z[0] = -INF;
        z[1] = INF;
        f[0] = d[0];
        let mut k = 0;
        for q in 1..n {
            let fq = d[q];
            f[q] = fq;
            loop {
                let p = v[k];
                let s = (fq - d[p] + (sq(q) - sq(p)) as f32) * inv[q - p];
                if s > z[k] {
                    k += 1;
                    v[k] = q;
                    z[k] = s;
                    z[k + 1] = INF;
                    break;
                }
                k -= 1;
            }
        }
        k = 0;
        for (q, out) in d.iter_mut().enumerate() {
            while z[k + 1] < q as f32 {
                k += 1;
            }
            let p = v[k];
            *out = (sq(q.abs_diff(p)) as f32 + f[p]).sqrt();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::abi::Elem;

    fn view<T>(p: *const T, w: usize, h: usize, elem: Elem) -> DaiImage {
        let stride = (w * std::mem::size_of::<T>()) as i64;
        DaiImage { data: p as *mut u8, stride, width: w as i32, height: h as i32, elem: elem as u8, channels: 1, reserved: [0; 6] }
    }

    #[test]
    fn sizes_must_match() {
        let (src, mut out) = (vec![1u8; 12], vec![0f32; 12]);
        let st = unsafe { dai_region_distance_l1(&view(src.as_ptr(), 4, 3, Elem::U8), &view(out.as_mut_ptr(), 3, 4, Elem::F32)) };
        assert_eq!(st, crate::abi::Error::Size as i32);
    }
}
