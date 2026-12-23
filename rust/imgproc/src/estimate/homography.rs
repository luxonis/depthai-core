// Ported from OpenCV 4.11.0 modules/calib3d/src/fundam.cpp, modules/calib3d/src/ptsetreg.cpp, modules/calib3d/src/precomp.hpp, modules/stitching/src/matchers.cpp, license: notices/opencv-derived-LICENSE

use super::dense;
use super::levmarq::lm_solver_run;
use crate::linalg::eigen;
use crate::mat3::Mat3;
use crate::num::cv_round;
use crate::rng::Rng;

pub type Pt = [f32; 2];

const MODEL_POINTS: usize = 4;
const RANSAC_THRESHOLD: f64 = 3.0;
const RANSAC_MAX_ITERS: i32 = 2000;
const RANSAC_CONFIDENCE: f64 = 0.995;
const SUBSET_ATTEMPTS: usize = 10000;

fn have_collinear_points(p: &[Pt]) -> bool {
    let i = p.len() - 1;
    for j in 0..i {
        let dx1 = (p[j][0] - p[i][0]) as f64;
        let dy1 = (p[j][1] - p[i][1]) as f64;
        for k in 0..j {
            let dx2 = (p[k][0] - p[i][0]) as f64;
            let dy2 = (p[k][1] - p[i][1]) as f64;
            if (dx2 * dy1 - dy2 * dx1).abs() <= f32::EPSILON as f64 * (dx1.abs() + dy1.abs() + dx2.abs() + dy2.abs()) {
                return true;
            }
        }
    }
    false
}

fn det_rows(p: &[Pt], t: &[usize; 3]) -> f64 {
    let a = |r: usize, c: usize| if c == 2 { 1.0 } else { p[t[r]][c] as f64 };
    a(0, 0) * (a(1, 1) * a(2, 2) - a(2, 1) * a(1, 2)) - a(0, 1) * (a(1, 0) * a(2, 2) - a(2, 0) * a(1, 2)) + a(0, 2) * (a(1, 0) * a(2, 1) - a(2, 0) * a(1, 1))
}

fn check_subset(ms1: &[Pt], ms2: &[Pt]) -> bool {
    if have_collinear_points(ms1) || have_collinear_points(ms2) {
        return false;
    }
    const TT: [[usize; 3]; 4] = [[0, 1, 2], [1, 2, 3], [0, 2, 3], [0, 1, 3]];
    let negative = TT.iter().filter(|t| det_rows(ms1, t) * det_rows(ms2, t) < 0.0).count();
    negative == 0 || negative == 4
}

fn scale_for(x: f64) -> f64 {
    if x.abs() > f32::EPSILON as f64 {
        1.0 / x
    } else {
        1.0
    }
}

pub fn run_kernel(m1: &[Pt], m2: &[Pt]) -> Option<[f64; 9]> {
    let count = m1.len();
    let n = count as f64;
    let (mut cm, mut c_m) = ([0.0f64; 2], [0.0f64; 2]);
    for i in 0..count {
        cm[0] += m2[i][0] as f64;
        cm[1] += m2[i][1] as f64;
        c_m[0] += m1[i][0] as f64;
        c_m[1] += m1[i][1] as f64;
    }
    for c in [&mut cm, &mut c_m] {
        c[0] /= n;
        c[1] /= n;
    }
    let (mut sm, mut s_m) = ([0.0f64; 2], [0.0f64; 2]);
    for i in 0..count {
        sm[0] += (m2[i][0] as f64 - cm[0]).abs();
        sm[1] += (m2[i][1] as f64 - cm[1]).abs();
        s_m[0] += (m1[i][0] as f64 - c_m[0]).abs();
        s_m[1] += (m1[i][1] as f64 - c_m[1]).abs();
    }
    if sm[0].abs() < f64::EPSILON || sm[1].abs() < f64::EPSILON || s_m[0].abs() < f64::EPSILON || s_m[1].abs() < f64::EPSILON {
        return None;
    }
    for s in [&mut sm, &mut s_m] {
        s[0] = n / s[0];
        s[1] = n / s[1];
    }
    let inv_hnorm = Mat3([1.0 / sm[0], 0.0, cm[0], 0.0, 1.0 / sm[1], cm[1], 0.0, 0.0, 1.0]);
    let hnorm2 = Mat3([s_m[0], 0.0, -c_m[0] * s_m[0], 0.0, s_m[1], -c_m[1] * s_m[1], 0.0, 0.0, 1.0]);
    let mut ltl = [0.0f64; 81];
    for i in 0..count {
        let x = (m2[i][0] as f64 - cm[0]) * sm[0];
        let y = (m2[i][1] as f64 - cm[1]) * sm[1];
        let bx = (m1[i][0] as f64 - c_m[0]) * s_m[0];
        let by = (m1[i][1] as f64 - c_m[1]) * s_m[1];
        let lx = [bx, by, 1.0, 0.0, 0.0, 0.0, -x * bx, -x * by, -x];
        let ly = [0.0, 0.0, 0.0, bx, by, 1.0, -y * bx, -y * by, -y];
        for j in 0..9 {
            for k in j..9 {
                ltl[j * 9 + k] += lx[j] * lx[k] + ly[j] * ly[k];
            }
        }
    }
    let (_, v) = eigen(ltl.to_vec(), 9);
    let h0 = Mat3(std::array::from_fn(|i| v[72 + i]));
    let h = inv_hnorm.mul(&h0).mul(&hnorm2);
    let mut out = h.0;
    let k = scale_for(out[8]);
    dense::scale_f64(&mut out, k);
    Some(out)
}

fn find_inliers(m1: &[Pt], m2: &[Pt], h: &[f64; 9], mask: &mut [u8]) -> usize {
    let hf = h.map(|v| v as f32);
    let t = (RANSAC_THRESHOLD * RANSAC_THRESHOLD) as f32;
    let mut nz = 0;
    for i in 0..m1.len() {
        let (mx, my) = (m1[i][0], m1[i][1]);
        let ww = 1.0f32 / (hf[6] * mx + hf[7] * my + hf[8]);
        let dx = (hf[0] * mx + hf[1] * my + hf[2]) * ww - m2[i][0];
        let dy = (hf[3] * mx + hf[4] * my + hf[5]) * ww - m2[i][1];
        let f = (dx * dx + dy * dy <= t) as u8;
        mask[i] = f;
        nz += f as usize;
    }
    nz
}

fn update_num_iters(ep: f64, max_iters: i32) -> i32 {
    let denom = 1.0 - (1.0 - ep).powf(MODEL_POINTS as f64);
    let (num, denom) = ((1.0 - RANSAC_CONFIDENCE).ln(), denom.ln());
    if -num >= max_iters as f64 * (-denom) {
        max_iters
    } else {
        cv_round(num / denom)
    }
}

fn get_subset(m1: &[Pt], m2: &[Pt], rng: &mut Rng, ms1: &mut [Pt; 4], ms2: &mut [Pt; 4]) -> bool {
    let count = m1.len() as i32;
    let mut idx = [0i32; MODEL_POINTS];
    for _ in 0..SUBSET_ATTEMPTS {
        for i in 0..MODEL_POINTS {
            let mut k = rng.uniform(count);
            while idx[..i].contains(&k) {
                k = rng.uniform(count);
            }
            idx[i] = k;
            ms1[i] = m1[k as usize];
            ms2[i] = m2[k as usize];
        }
        if check_subset(ms1, ms2) {
            return true;
        }
    }
    false
}

fn ransac(m1: &[Pt], m2: &[Pt], mask: &mut [u8]) -> Option<[f64; 9]> {
    let count = m1.len();
    let mut niters = RANSAC_MAX_ITERS;
    let mut rng = Rng::new(u64::MAX);
    let (mut ms1, mut ms2) = ([[0.0f32; 2]; 4], [[0.0f32; 2]; 4]);
    let mut cur = vec![0u8; count];
    let mut best: Option<[f64; 9]> = None;
    let mut max_good = 0usize;
    let mut iter = 0;
    while iter < niters && get_subset(m1, m2, &mut rng, &mut ms1, &mut ms2) {
        iter += 1;
        let Some(model) = run_kernel(&ms1, &ms2) else { continue };
        let good = find_inliers(m1, m2, &model, &mut cur);
        if good > max_good.max(MODEL_POINTS - 1) {
            mask.copy_from_slice(&cur);
            best = Some(model);
            max_good = good;
            niters = update_num_iters((count - good) as f64 / count as f64, niters);
        }
    }
    best
}

pub struct Refine<'a> {
    src: &'a [Pt],
    dst: &'a [Pt],
}

impl Refine<'_> {
    pub fn compute(&self, h: &[f64], err: &mut Vec<f64>, mut jac: Option<&mut Vec<f64>>) {
        let count = self.src.len();
        err.resize(count * 2, 0.0);
        if let Some(j) = jac.as_deref_mut() {
            j.resize(count * 18, 0.0);
        }
        for i in 0..count {
            let (mx, my) = (self.src[i][0] as f64, self.src[i][1] as f64);
            let mut ww = h[6] * mx + h[7] * my + h[8];
            ww = if ww.abs() > f64::EPSILON { 1.0 / ww } else { 0.0 };
            let xi = (h[0] * mx + h[1] * my + h[2]) * ww;
            let yi = (h[3] * mx + h[4] * my + h[5]) * ww;
            err[i * 2] = xi - self.dst[i][0] as f64;
            err[i * 2 + 1] = yi - self.dst[i][1] as f64;
            if let Some(j) = jac.as_deref_mut() {
                let jp = &mut j[i * 18..i * 18 + 18];
                jp[0] = mx * ww;
                jp[1] = my * ww;
                jp[2] = ww;
                jp[6] = -mx * ww * xi;
                jp[7] = -my * ww * xi;
                jp[8] = -ww * xi;
                jp[12] = mx * ww;
                jp[13] = my * ww;
                jp[14] = ww;
                jp[15] = -mx * ww * yi;
                jp[16] = -my * ww * yi;
                jp[17] = -ww * yi;
            }
        }
    }
}

pub fn find_homography(src: &[Pt], dst: &[Pt], mask: &mut [u8]) -> Option<[f64; 9]> {
    let mut h = ransac(src, dst, mask)?;
    let (s, d): (Vec<Pt>, Vec<Pt>) = (0..src.len()).filter(|&i| mask[i] != 0).map(|i| (src[i], dst[i])).unzip();
    if let Some(h2) = run_kernel(&s, &d) {
        h = h2;
    }
    lm_solver_run(&Refine { src: &s, dst: &d }, &mut h);
    let k = scale_for(h[8]);
    dense::scale_f64(&mut h, k);
    Some(h)
}

#[derive(Default)]
pub struct PairResult {
    pub h: Option<[f64; 9]>,
    pub mask: Vec<u8>,
    pub num_inliers: i32,
    pub confidence: f64,
}

const NUM_MATCHES_THRESH1: usize = 6;
const NUM_MATCHES_THRESH2: i32 = 6;
const MATCHES_CONFIDENCE_THRESH: f64 = 3.0;

pub fn match_pair(src: &[Pt], dst: &[Pt]) -> PairResult {
    let mut out = PairResult::default();
    let n = src.len();
    if n < NUM_MATCHES_THRESH1 {
        return out;
    }
    out.mask = vec![0; n];
    out.h = find_homography(src, dst, &mut out.mask);
    match out.h {
        Some(h) if Mat3(h).det().abs() >= f64::EPSILON => {}
        _ => return out,
    }
    out.num_inliers = out.mask.iter().filter(|&&m| m != 0).count() as i32;
    let conf = out.num_inliers as f64 / (8.0 + 0.3 * n as f64);
    out.confidence = if conf > MATCHES_CONFIDENCE_THRESH { 0.0 } else { conf };
    if out.num_inliers < NUM_MATCHES_THRESH2 {
        return out;
    }
    let (s, d): (Vec<Pt>, Vec<Pt>) = (0..n).filter(|&i| out.mask[i] != 0).map(|i| (src[i], dst[i])).unzip();
    let mut tmp = vec![0u8; s.len()];
    out.h = find_homography(&s, &d, &mut tmp);
    out
}
