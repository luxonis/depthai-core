// Ported from OpenCV 4.11.0 modules/calib3d/src/levmarq.cpp, modules/calib3d/src/compat_ptsetreg.cpp, license: notices/opencv-derived-LICENSE

use super::dense;
use super::homography::Refine;
use crate::linalg::{inverse_diagonal, solve_eig, solve_svd, Mat};
use crate::num::{cpp_max, cpp_min};

pub fn lm_solver_run(cb: &Refine, param: &mut [f64]) {
    const MAX_ITERS: i32 = 10;
    const RLO: f64 = 0.25;
    const RHI: f64 = 0.75;
    let eps = f32::EPSILON as f64;
    let lx = param.len();
    let mut x = param.to_vec();
    let (mut r, mut j) = (Vec::new(), Vec::new());
    cb.compute(&x, &mut r, Some(&mut j));
    let mut s = dense::norm_l2_sqr(&r);
    let (mut a, mut v) = (vec![0.0; lx * lx], vec![0.0; lx]);
    dense::mul_transposed(&j, r.len(), lx, &mut a);
    dense::gemm_at_vec(&j, r.len(), lx, &r, &mut v);
    let diag: Vec<f64> = (0..lx).map(|i| a[i * lx + i]).collect();
    let (mut lambda, mut lc) = (1.0f64, 0.75f64);
    let mut iter = 0;
    let mut rd = Vec::new();
    let mut temp_d = vec![0.0; lx];
    loop {
        let mut ap = a.clone();
        for (i, d) in diag.iter().enumerate() {
            ap[i * lx + i] += lambda * d;
        }
        let d = solve_eig(ap, &v);
        let mut xd: Vec<f64> = x.iter().zip(&d).map(|(p, q)| p - q).collect();
        cb.compute(&xd, &mut rd, None);
        let sd = dense::norm_l2_sqr(&rd);
        dense::gemm_two_v_minus_ax(&a, &d, &v, &mut temp_d);
        let ds = dense::dot(&d, &temp_d);
        let ratio = (s - sd) / if ds.abs() > f64::EPSILON { ds } else { 1.0 };
        if ratio > RHI {
            lambda *= 0.5;
            if lambda < lc {
                lambda = 0.0;
            }
        } else if ratio < RLO {
            let t = dense::dot(&d, &v);
            let mut nu = (sd - s) / if t.abs() > f64::EPSILON { t } else { 1.0 } + 2.0;
            nu = cpp_min(cpp_max(nu, 2.0), 10.0);
            if lambda == 0.0 {
                lambda = 1.0 / inverse_diagonal(a.clone(), lx).iter().fold(f64::EPSILON, |m, v| cpp_max(m, v.abs()));
                lc = lambda;
                nu *= 0.5;
            }
            lambda *= nu;
        }
        if sd < s {
            s = sd;
            std::mem::swap(&mut x, &mut xd);
            cb.compute(&x, &mut r, Some(&mut j));
            dense::mul_transposed(&j, r.len(), lx, &mut a);
            dense::gemm_at_vec(&j, r.len(), lx, &r, &mut v);
        }
        iter += 1;
        let proceed = iter < MAX_ITERS && dense::norm_inf(&d) >= eps && dense::norm_inf(&r) >= eps;
        if !proceed {
            break;
        }
    }
    param.copy_from_slice(&x);
}

const P: usize = 4;
const MAX_ITER: i32 = 1000;

pub struct Sparsity {
    pub edges: Vec<(usize, usize, std::ops::Range<usize>)>,
}

impl Sparsity {
    fn rows_of(&self, ca: usize, cb: usize) -> impl Iterator<Item = usize> + '_ {
        self.edges.iter().filter(move |(a, b, _)| (*a == ca || *b == ca) && (*a == cb || *b == cb)).flat_map(|(_, _, r)| r.clone())
    }

    fn mul_transposed(&self, j: &[f64], cols: usize, dst: &mut [f64]) {
        let cams = cols / P;
        for ca in 0..cams {
            for cb in ca..cams {
                let rows: Vec<usize> = self.rows_of(ca, cb).collect();
                let s = block_sums(j, cols, &rows, ca * P, cb * P);
                for i in 0..P {
                    for k in 0..P {
                        dst[(ca * P + i) * cols + cb * P + k] = s[i][k];
                    }
                }
            }
        }
        for i in 0..cols {
            for k in 0..i {
                dst[i * cols + k] = dst[k * cols + i];
            }
        }
    }

    fn gemm_at_vec(&self, j: &[f64], rows: usize, cols: usize, r: &[f64], v: &mut [f64]) {
        for (i, out) in v.iter_mut().enumerate() {
            let c = i / P;
            *out = dense::gemm_at_vec_col(j, rows, cols, r, i, self.rows_of(c, c));
        }
    }
}

#[inline(always)]
fn block_sums(j: &[f64], cols: usize, rows: &[usize], a: usize, b: usize) -> [[f64; 4]; 4] {
    let mut s = [[0.0f64; 4]; 4];
    for &r in rows {
        let row = &j[r * cols..(r + 1) * cols];
        let (x, y) = (&row[a..a + 4], &row[b..b + 4]);
        for (si, &xi) in s.iter_mut().zip(x) {
            for (sk, &yk) in si.iter_mut().zip(y) {
                *sk += xi * yk;
            }
        }
    }
    s
}

enum State {
    Started,
    CalcJ,
    CheckErr,
}

#[derive(PartialEq)]
pub enum Request {
    ErrAndJac,
    Err,
}

pub struct LevMarq {
    pub param: Vec<f64>,
    prev_param: Vec<f64>,
    pub j: Vec<f64>,
    pub err: Vec<f64>,
    jtj: Vec<f64>,
    jt_err: Vec<f64>,
    sparsity: Sparsity,
    prev_err_norm: f64,
    lambda_lg10: i32,
    iters: i32,
    state: State,
}

impl LevMarq {
    pub fn new(param: Vec<f64>, nerrs: usize, sparsity: Sparsity) -> LevMarq {
        let n = param.len();
        LevMarq {
            prev_param: vec![0.0; n],
            j: vec![0.0; nerrs * n],
            err: vec![0.0; nerrs],
            jtj: vec![0.0; n * n],
            jt_err: vec![0.0; n],
            sparsity,
            param,
            prev_err_norm: f64::MAX,
            lambda_lg10: -3,
            iters: 0,
            state: State::Started,
        }
    }

    pub fn update(&mut self) -> Option<Request> {
        match self.state {
            State::Started => {
                self.state = State::CalcJ;
                Some(Request::ErrAndJac)
            }
            State::CalcJ => {
                let n = self.param.len();
                let finite = self.j.iter().chain(&self.err).all(|v| v.is_finite());
                if finite {
                    self.sparsity.mul_transposed(&self.j, n, &mut self.jtj);
                    self.sparsity.gemm_at_vec(&self.j, self.err.len(), n, &self.err, &mut self.jt_err);
                } else {
                    dense::mul_transposed(&self.j, self.err.len(), n, &mut self.jtj);
                    dense::gemm_at_vec(&self.j, self.err.len(), n, &self.err, &mut self.jt_err);
                }
                self.prev_param.copy_from_slice(&self.param);
                self.step();
                self.prev_err_norm = dense::norm_l2(&self.err);
                self.state = State::CheckErr;
                Some(Request::Err)
            }
            State::CheckErr => {
                if dense::norm_l2(&self.err) > self.prev_err_norm {
                    self.lambda_lg10 += 1;
                    if self.lambda_lg10 <= 16 {
                        self.step();
                        return Some(Request::Err);
                    }
                }
                self.lambda_lg10 = (self.lambda_lg10 - 1).max(-16);
                self.iters += 1;
                if self.iters >= MAX_ITER || dense::norm_relative_l2(&self.param, &self.prev_param) < f64::EPSILON {
                    return None;
                }
                self.state = State::CalcJ;
                Some(Request::ErrAndJac)
            }
        }
    }

    fn step(&mut self) {
        let lambda = (self.lambda_lg10 as f64 * std::f64::consts::LN_10).exp();
        let n = self.param.len();
        let mut jtjn = self.jtj.clone();
        let mut diag: Vec<f64> = (0..n).map(|i| jtjn[i * n + i]).collect();
        dense::scale_f64(&mut diag, 1.0 + lambda);
        for (i, d) in diag.iter().enumerate() {
            jtjn[i * n + i] = *d;
        }
        let x = solve_svd(&Mat::from_vec(n, n, jtjn), &self.jt_err);
        for ((p, prev), d) in self.param.iter_mut().zip(&self.prev_param).zip(&x) {
            *p = prev - d;
        }
    }
}
