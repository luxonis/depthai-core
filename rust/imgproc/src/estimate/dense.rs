// Ported from OpenCV 4.11.0 modules/core/src/matmul.simd.hpp, modules/core/src/norm.cpp, modules/core/include/opencv2/core/base.hpp, modules/core/src/convert_scale.simd.hpp, modules/core/src/matrix_operations.cpp, modules/core/src/lapack.cpp, license: notices/opencv-derived-LICENSE

pub fn cross_f32(a: &[f32; 3], b: &[f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn scale_f32(v: &mut [f32], alpha: f64) {
    if (alpha - 1.0).abs() < f64::EPSILON {
        return;
    }
    let a = alpha as f32;
    v.iter_mut().for_each(|x| *x = *x * a + 0.0f32);
}

pub fn scale_f64(v: &mut [f64], alpha: f64) {
    if (alpha - 1.0).abs() < f64::EPSILON {
        return;
    }
    v.iter_mut().for_each(|x| *x = *x * alpha + 0.0);
}

fn sum4(n: usize, term: impl Fn(usize) -> f64) -> f64 {
    let main = n - n % 4;
    let s = (0..main).step_by(4).fold(0.0, |s, i| s + (term(i) + term(i + 1) + term(i + 2) + term(i + 3)));
    (main..n).fold(s, |s, i| s + term(i))
}

fn lanes4(n: usize, term: impl Fn(usize) -> f64) -> f64 {
    let main = n - n % 4;
    let mut s = [0.0; 4];
    (0..n).for_each(|k| s[if k < main { k % 4 } else { 0 }] += term(k));
    s[0] + s[1] + s[2] + s[3]
}

pub fn norm_l2_sqr(a: &[f64]) -> f64 {
    sum4(a.len(), |i| a[i] * a[i])
}

pub fn norm_l2(a: &[f64]) -> f64 {
    norm_l2_sqr(a).sqrt()
}

pub fn norm_l2_f32(a: &[f32]) -> f64 {
    sum4(a.len(), |i| a[i] as f64 * a[i] as f64).sqrt()
}

fn norm_l2_diff(a: &[f64], b: &[f64]) -> f64 {
    sum4(a.len(), |i| (a[i] - b[i]) * (a[i] - b[i])).sqrt()
}

pub fn norm_relative_l2(a: &[f64], b: &[f64]) -> f64 {
    norm_l2_diff(a, b) / (norm_l2(b) + f64::EPSILON)
}

pub fn norm_inf(a: &[f64]) -> f64 {
    let mut s = 0.0f64;
    for &v in a {
        let v = v.abs();
        if s < v {
            s = v;
        }
    }
    s
}

pub fn dot(a: &[f64], b: &[f64]) -> f64 {
    sum4(a.len(), |i| a[i] * b[i])
}

pub fn mul_transposed(src: &[f64], rows: usize, cols: usize, dst: &mut [f64]) {
    let mut col = vec![0.0; rows];
    for i in 0..cols {
        for (k, c) in col.iter_mut().enumerate() {
            *c = src[k * cols + i];
        }
        for j in i..cols {
            let mut s = 0.0;
            for (k, &c) in col.iter().enumerate() {
                s += c * src[k * cols + j];
            }
            dst[i * cols + j] = s;
        }
    }
    for i in 0..cols {
        for j in 0..i {
            dst[i * cols + j] = dst[j * cols + i];
        }
    }
}

pub fn gemm_at_vec(a: &[f64], rows: usize, cols: usize, r: &[f64], v: &mut [f64]) {
    for (i, out) in v.iter_mut().enumerate() {
        *out = gemm_at_vec_col(a, rows, cols, r, i, 0..rows);
    }
}

pub fn gemm_at_vec_col(a: &[f64], rows: usize, cols: usize, r: &[f64], col: usize, nonzero: impl Iterator<Item = usize>) -> f64 {
    if rows <= 10000 {
        let main = rows - rows % 4;
        let mut s = [0.0f64; 4];
        for k in nonzero {
            s[if k < main { k % 4 } else { 0 }] += a[k * cols + col] * r[k];
        }
        return s[0] + s[1] + s[2] + s[3];
    }
    let mut it = nonzero.peekable();
    let (mut d, mut start) = (0.0f64, 0);
    while start < rows {
        let dk = block_rows(rows, cols, start);
        let (mut s0, mut s1) = (d, 0.0);
        let pairs_end = start + dk - dk % 2;
        while let Some(&k) = it.peek() {
            if k >= start + dk {
                break;
            }
            let t = a[k * cols + col] * r[k];
            if k < pairs_end && (k - start) % 2 == 1 {
                s1 += t;
            } else {
                s0 += t;
            }
            it.next();
        }
        d = s0 + s1;
        start += dk;
    }
    d
}

fn block_rows(rows: usize, cols: usize, k: usize) -> usize {
    const BLOCK_SIZE: usize = 128 * 128;
    let dk0 = BLOCK_SIZE / cols.min(128);
    if 8 * (k + dk0) + dk0 > 8 * rows {
        rows - k
    } else {
        dk0
    }
}

pub fn gemm_two_v_minus_ax(a: &[f64], x: &[f64], v: &[f64], d: &mut [f64]) {
    let n = x.len();
    for i in 0..n {
        d[i] = v[i] * 2.0 - lanes4(n, |k| a[i * n + k] * x[k]);
    }
}
