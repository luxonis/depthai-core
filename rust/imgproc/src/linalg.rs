// Ported from OpenCV 4.11.0 modules/core/src/lapack.cpp, modules/core/src/matrix_decomp.cpp, modules/core/include/opencv2/core/operations.hpp, license: notices/opencv-derived-LICENSE

use std::ops::{Add, AddAssign, Div, Mul, MulAssign, Neg, Sub, SubAssign};

use crate::mat3::Mat3;
use crate::rng::Rng;

pub trait Real:
    Copy + PartialOrd + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Div<Output = Self> + Neg<Output = Self> + AddAssign + SubAssign + MulAssign
{
    const ZERO: Self;
    const ONE: Self;
    const EPSILON: Self;
    const SVD_EPS: Self;
    const SVD_MIN: f64;
    fn f64(self) -> f64;
    fn of(v: f64) -> Self;
    fn abs(self) -> Self;
    fn sqrt(self) -> Self;
}

impl Real for f32 {
    const ZERO: f32 = 0.0;
    const ONE: f32 = 1.0;
    const EPSILON: f32 = f32::EPSILON;
    const SVD_EPS: f32 = f32::EPSILON * 2.0;
    const SVD_MIN: f64 = f32::MIN_POSITIVE as f64;
    #[inline(always)]
    fn f64(self) -> f64 {
        self as f64
    }
    #[inline(always)]
    fn of(v: f64) -> f32 {
        v as f32
    }
    #[inline(always)]
    fn abs(self) -> f32 {
        f32::abs(self)
    }
    #[inline(always)]
    fn sqrt(self) -> f32 {
        f32::sqrt(self)
    }
}

impl Real for f64 {
    const ZERO: f64 = 0.0;
    const ONE: f64 = 1.0;
    const EPSILON: f64 = f64::EPSILON;
    const SVD_EPS: f64 = f64::EPSILON * 10.0;
    const SVD_MIN: f64 = f64::MIN_POSITIVE;
    #[inline(always)]
    fn f64(self) -> f64 {
        self
    }
    #[inline(always)]
    fn of(v: f64) -> f64 {
        v
    }
    #[inline(always)]
    fn abs(self) -> f64 {
        f64::abs(self)
    }
    #[inline(always)]
    fn sqrt(self) -> f64 {
        f64::sqrt(self)
    }
}

pub struct Mat<T> {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<T>,
}

impl<T: Real> Mat<T> {
    pub fn zeros(rows: usize, cols: usize) -> Mat<T> {
        Mat { rows, cols, data: vec![T::ZERO; rows * cols] }
    }
    pub fn from_vec(rows: usize, cols: usize, data: Vec<T>) -> Mat<T> {
        assert_eq!(data.len(), rows * cols);
        Mat { rows, cols, data }
    }
    #[inline(always)]
    pub fn at(&self, r: usize, c: usize) -> T {
        self.data[r * self.cols + c]
    }
    pub fn transpose(&self) -> Mat<T> {
        let mut t = Mat::zeros(self.cols, self.rows);
        for r in 0..self.rows {
            for c in 0..self.cols {
                t.data[c * self.rows + r] = self.data[r * self.cols + c];
            }
        }
        t
    }
}

fn solve_small(a: &[f64], b: &[f64]) -> Option<Vec<f64>> {
    let (det, adjugate) = match *a {
        [s] => return (s != 0.0).then(|| vec![b[0] / s]),
        [s00, s01, s10, s11] => (s00 * s11 - s01 * s10, vec![s11, -s01, -s10, s00]),
        _ => {
            let m = Mat3(a.try_into().unwrap());
            (m.det(), m.adjugate().to_vec())
        }
    };
    let d = 1.0 / det;
    (det != 0.0).then(|| adjugate.chunks_exact(b.len()).map(|r| (1..b.len()).fold(r[0] * b[0], |s, k| s + r[k] * b[k]) * d).collect())
}

fn lu(a: &mut [f64], b: &mut [f64]) -> bool {
    let n = b.len();
    for i in 0..n {
        let k = (i + 1..n).fold(i, |k, j| if a[j * n + i].abs() > a[k * n + i].abs() { j } else { k });
        if a[k * n + i].abs() < f64::EPSILON * 100.0 {
            return false;
        }
        (i..n).for_each(|j| a.swap(i * n + j, k * n + j));
        b.swap(i, k);
        let d = -1.0 / a[i * n + i];
        for j in i + 1..n {
            let alpha = a[j * n + i] * d;
            for k in i + 1..n {
                a[j * n + k] += alpha * a[i * n + k];
            }
            b[j] += alpha * b[i];
        }
    }
    for i in (0..n).rev() {
        b[i] = (i + 1..n).fold(b[i], |s, k| s - a[i * n + k] * b[k]) / a[i * n + i];
    }
    true
}

pub fn solve_lu(mut a: Vec<f64>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    let x = if n <= 3 { solve_small(&a, &b) } else { lu(&mut a, &mut b).then_some(b) };
    x.unwrap_or_else(|| vec![0.0; n])
}

fn identity<T: Real>(n: usize) -> Vec<T> {
    (0..n * n).map(|i| if i % (n + 1) == 0 { T::ONE } else { T::ZERO }).collect()
}

#[inline(always)]
fn hypot<T: Real>(a: T, b: T) -> T {
    let (mut a, mut b) = (a.abs(), b.abs());
    if a > b {
        b = b / a;
        return a * (T::ONE + b * b).sqrt();
    }
    if b > T::ZERO {
        a = a / b;
        return b * (T::ONE + a * a).sqrt();
    }
    T::ZERO
}

#[inline(always)]
fn arg_max_abs<T: Real>(a: &[T], range: std::ops::Range<usize>, at: impl Fn(usize) -> usize) -> usize {
    let mut m = range.start;
    let mut mv = a[at(m)].abs();
    for i in range.start + 1..range.end {
        let v = a[at(i)].abs();
        if mv < v {
            mv = v;
            m = i;
        }
    }
    m
}

pub fn eigen<T: Real>(mut a: Vec<T>, n: usize) -> (Vec<T>, Vec<T>) {
    let mut v = identity(n);
    let mut w: Vec<T> = (0..n).map(|k| a[(n + 1) * k]).collect();
    let mut ind_r = vec![0usize; n];
    let mut ind_c = vec![0usize; n];
    let update = |a: &[T], ind_r: &mut [usize], ind_c: &mut [usize], k: usize| {
        if k + 1 < n {
            ind_r[k] = arg_max_abs(a, k + 1..n, |i| n * k + i);
        }
        if k > 0 {
            ind_c[k] = arg_max_abs(a, 0..k, |i| n * i + k);
        }
    };
    for k in 0..n {
        update(&a, &mut ind_r, &mut ind_c, k);
    }
    for _ in 0..n * n * 30 {
        let mut k = 0;
        let mut mv = a[ind_r[0]].abs();
        for i in 1..n - 1 {
            let val = a[n * i + ind_r[i]].abs();
            if mv < val {
                mv = val;
                k = i;
            }
        }
        let mut l = ind_r[k];
        for i in 1..n {
            let val = a[n * ind_c[i] + i].abs();
            if mv < val {
                mv = val;
                k = ind_c[i];
                l = i;
            }
        }
        let p = a[n * k + l];
        if p.abs() <= T::EPSILON {
            break;
        }
        let y = T::of((w[l] - w[k]).f64() * 0.5);
        let mut t = y.abs() + hypot(p, y);
        let mut s = hypot(p, t);
        let c = t / s;
        s = p / s;
        t = (p / t) * p;
        if y < T::ZERO {
            s = -s;
            t = -t;
        }
        a[n * k + l] = T::ZERO;
        w[k] -= t;
        w[l] += t;
        let rot = |x: &mut [T], i0: usize, i1: usize| {
            let (a0, b0) = (x[i0], x[i1]);
            x[i0] = a0 * c - b0 * s;
            x[i1] = a0 * s + b0 * c;
        };
        for i in 0..k {
            rot(&mut a, n * i + k, n * i + l);
        }
        for i in k + 1..l {
            rot(&mut a, n * k + i, n * i + l);
        }
        for i in l + 1..n {
            rot(&mut a, n * k + i, n * l + i);
        }
        for i in 0..n {
            rot(&mut v, n * k + i, n * l + i);
        }
        update(&a, &mut ind_r, &mut ind_c, k);
        update(&a, &mut ind_r, &mut ind_c, l);
    }
    for k in 0..n - 1 {
        let m = (k + 1..n).fold(k, |m, i| if w[m] < w[i] { i } else { m });
        w.swap(m, k);
        (0..n).for_each(|i| v.swap(n * m + i, n * k + i));
    }
    (w, v)
}

fn jacobi_svd<T: Real>(at: &mut [T], m: usize, n: usize) -> (Vec<f64>, Vec<T>) {
    let mut v = identity(n);
    let row_sq = |at: &[T], i: usize| at[i * m..(i + 1) * m].iter().fold(0.0, |s, t| s + t.f64() * t.f64());
    let mut w: Vec<f64> = (0..n).map(|i| row_sq(at, i)).collect();
    for _ in 0..m.max(30) {
        let mut changed = false;
        for i in 0..n - 1 {
            for j in i + 1..n {
                changed |= rotate_pair(at, &mut w, &mut v, m, n, i, j);
            }
        }
        if !changed {
            break;
        }
    }
    for (i, wi) in w.iter_mut().enumerate() {
        *wi = row_sq(at, i).sqrt();
    }
    for i in 0..n - 1 {
        let j = (i + 1..n).fold(i, |j, k| if w[j] < w[k] { k } else { j });
        w.swap(i, j);
        (0..m).for_each(|k| at.swap(i * m + k, j * m + k));
        (0..n).for_each(|k| v.swap(i * n + k, j * n + k));
    }
    let mut rng = Rng::new(0x1234_5678);
    for i in 0..n {
        let mut sd = w[i];
        for _ in 0..100 {
            if sd <= T::SVD_MIN {
                sd = random_orthogonal_row(at, m, i, &mut rng);
            }
        }
        let s = T::of(if sd > T::SVD_MIN { 1.0 / sd } else { 0.0 });
        at[i * m..(i + 1) * m].iter_mut().for_each(|v| *v *= s);
    }
    (w, v)
}

#[inline(always)]
fn two_rows<T>(a: &mut [T], len: usize, i: usize, j: usize) -> (&mut [T], &mut [T]) {
    let (lo, hi) = a.split_at_mut(j * len);
    (&mut lo[i * len..(i + 1) * len], &mut hi[..len])
}

#[inline(always)]
fn rotate_pair<T: Real>(at: &mut [T], w: &mut [f64], v: &mut [T], m: usize, n: usize, i: usize, j: usize) -> bool {
    let (a, b) = (w[i], w[j]);
    let (ai, aj) = two_rows(at, m, i, j);
    let mut p = 0f64;
    for (x, y) in ai.iter().zip(aj.iter()) {
        p += x.f64() * y.f64();
    }
    if p.abs() <= T::SVD_EPS.f64() * (a * b).sqrt() {
        return false;
    }
    p *= 2.0;
    let beta = a - b;
    let gamma = hypot(p, beta);
    let (c, s);
    if beta < 0.0 {
        let delta = (gamma - beta) * 0.5;
        s = T::of((delta / gamma).sqrt());
        c = T::of(p / (gamma * s.f64() * 2.0));
    } else {
        c = T::of(((gamma + beta) / (gamma * 2.0)).sqrt());
        s = T::of(p / (gamma * c.f64() * 2.0));
    }
    let (mut a, mut b) = (0f64, 0f64);
    for (x, y) in ai.iter_mut().zip(aj.iter_mut()) {
        let t0 = c * *x + s * *y;
        let t1 = -s * *x + c * *y;
        *x = t0;
        *y = t1;
        a += t0.f64() * t0.f64();
        b += t1.f64() * t1.f64();
    }
    w[i] = a;
    w[j] = b;
    let (vi, vj) = two_rows(v, n, i, j);
    for (x, y) in vi.iter_mut().zip(vj.iter_mut()) {
        let (x0, y0) = (*x, *y);
        *x = c * x0 + s * y0;
        *y = -s * x0 + c * y0;
    }
    true
}

fn random_orthogonal_row<T: Real>(at: &mut [T], m: usize, i: usize, rng: &mut Rng) -> f64 {
    let val0 = T::of(1.0 / m as f64);
    let (done, row) = at.split_at_mut(i * m);
    let row = &mut row[..m];
    row.iter_mut().for_each(|v| *v = if rng.next_u32() & 256 != 0 { val0 } else { -val0 });
    for _ in 0..2 {
        for other in done.chunks_exact(m) {
            let sd = row.iter().zip(other).fold(0.0, |s, (&a, &b)| s + (a * b).f64());
            let mut asum = T::ZERO;
            for (v, o) in row.iter_mut().zip(other) {
                *v = T::of(v.f64() - sd * o.f64());
                asum += v.abs();
            }
            asum = if asum > T::SVD_EPS * T::of(100.0) { T::ONE / asum } else { T::ZERO };
            row.iter_mut().for_each(|v| *v *= asum);
        }
    }
    row.iter().fold(0.0, |s, v| s + v.f64() * v.f64()).sqrt()
}

fn inverse_weights(w: &[f64]) -> impl Iterator<Item = (usize, f64)> + '_ {
    let threshold = w.iter().fold(0.0, |s, v| s + v) * (f64::EPSILON * 2.0);
    w.iter().enumerate().filter_map(move |(i, v)| if v.abs() <= threshold { None } else { Some((i, 1.0 / v)) })
}

fn back_subst(w: &[f64], u: &[f64], v: &[f64], b: &[f64]) -> Vec<f64> {
    let mut x = vec![0.0; w.len()];
    for (i, wi) in inverse_weights(w) {
        let s = u[i * b.len()..].iter().zip(b).fold(0.0, |s, (u, b)| s + u * b) * wi;
        x.iter_mut().zip(&v[i * w.len()..]).for_each(|(x, v)| *x += s * v);
    }
    x
}

pub fn solve_svd(a: &Mat<f64>, b: &[f64]) -> Vec<f64> {
    let mut u = a.transpose().data;
    let (w, v) = jacobi_svd(&mut u, a.rows, a.cols);
    back_subst(&w, &u, &v, b)
}

pub fn solve_eig(a: Vec<f64>, b: &[f64]) -> Vec<f64> {
    let (w, v) = eigen(a, b.len());
    back_subst(&w, &v, &v, b)
}

pub fn inverse_diagonal(a: Vec<f64>, n: usize) -> Vec<f64> {
    let (w, v) = eigen(a, n);
    let mut d = vec![0.0; n];
    for (i, wi) in inverse_weights(&w) {
        d.iter_mut().zip(&v[i * n..]).for_each(|(d, v)| *d += v * (v * wi));
    }
    d
}

pub fn svd<T: Real>(a: &Mat<T>) -> (Mat<T>, Mat<T>) {
    let mut u = a.transpose();
    let (_, v) = jacobi_svd(&mut u.data, a.rows, a.cols);
    (u.transpose(), Mat::from_vec(a.cols, a.cols, v))
}
