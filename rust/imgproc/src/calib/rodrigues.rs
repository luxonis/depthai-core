// Ported from OpenCV 4.11.0 modules/calib3d/src/calibration_base.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{array, export, values_mut};
use crate::linalg::{svd, Mat, Real};
use crate::mat3::Mat3;

pub fn norm(r: &[f64; 3]) -> f64 {
    (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt()
}

pub fn rodrigues_to_matrix<T: Real>(rv: &[T; 3]) -> [T; 9] {
    let mut r = rv.map(|v| v.f64());
    let theta = norm(&r);
    if theta < f64::EPSILON {
        return Mat3::IDENTITY.0.map(T::of);
    }
    let (c, s) = (theta.cos(), theta.sin());
    let c1 = 1.0 - c;
    r.iter_mut().for_each(|v| *v *= 1.0 / theta);
    let [x, y, z] = r;
    let rrt = [x * x, x * y, x * z, x * y, y * y, y * z, x * z, y * z, z * z];
    let r_x = [0.0, -z, y, z, 0.0, -x, -y, x, 0.0];
    std::array::from_fn(|i| T::of((Mat3::IDENTITY.0[i] * c + rrt[i] * c1) + r_x[i] * s))
}

pub fn rodrigues_to_vector<T: Real>(m: &[T; 9]) -> [T; 3] {
    let rm = m.map(|v| v.f64());
    if !rm.iter().all(|v| (-100.0..100.0).contains(v)) {
        return [T::ZERO; 3];
    }
    let (u, vt) = svd(&Mat::from_vec(3, 3, rm.to_vec()));
    let rot: [f64; 9] = std::array::from_fn(|i| {
        let (row, col) = (i / 3, i % 3);
        let mut s = 0.0;
        for k in 0..3 {
            s += u.at(row, k) * vt.at(k, col);
        }
        s
    });
    let at = |r: usize, c: usize| rot[r * 3 + c];
    let mut r = [at(2, 1) - at(1, 2), at(0, 2) - at(2, 0), at(1, 0) - at(0, 1)];
    let s = ((r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) * 0.25).sqrt();
    let c = ((at(0, 0) + at(1, 1) + at(2, 2) - 1.0) * 0.5).clamp(-1.0, 1.0);
    let mut theta = c.acos();
    if s < 1e-5 {
        if c > 0.0 {
            r = [0.0; 3];
        } else {
            let half = |v: f64| {
                let t = (v + 1.0) * 0.5;
                (if t > 0.0 { t } else { 0.0 }).sqrt()
            };
            r[0] = half(at(0, 0));
            r[1] = half(at(1, 1)) * if at(0, 1) < 0.0 { -1.0 } else { 1.0 };
            r[2] = half(at(2, 2)) * if at(0, 2) < 0.0 { -1.0 } else { 1.0 };
            if r[0].abs() < r[1].abs() && r[0].abs() < r[2].abs() && (at(1, 2) > 0.0) != (r[1] * r[2] > 0.0) {
                r[2] = -r[2];
            }
            theta /= norm(&r);
            r.iter_mut().for_each(|v| *v *= theta);
        }
    } else {
        let vth = 1.0 / (2.0 * s) * theta;
        r.iter_mut().for_each(|v| *v *= vth);
    }
    r.map(T::of)
}

export! {
    fn dai_calib_rodrigues_to_matrix(rvec: *const f64, out: *mut f64) {
        values_mut(out, 9)?.copy_from_slice(&rodrigues_to_matrix(&array::<f64, 3>(rvec)?));
        Ok(())
    }

    fn dai_calib_rodrigues_to_vector(m: *const f64, out: *mut f64) {
        values_mut(out, 3)?.copy_from_slice(&rodrigues_to_vector(&array::<f64, 9>(m)?));
        Ok(())
    }
}
