// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, modules/core/src/matmul.simd.hpp, license: notices/opencv-derived-LICENSE

use crate::abi::{array, dst, elem, export, no_overlap, require, src, values_mut, DaiImage, Elem, Error, Pixel, Result};
use crate::linalg::{solve_lu, Real};
use crate::{par, simd};

const NS_PER_PT: f64 = 2.0;

pub fn get_perspective_transform(s: &[[f32; 2]; 4], d: &[[f32; 2]; 4]) -> [f64; 9] {
    let (mut a, mut b) = (vec![0.0; 64], vec![0.0; 8]);
    for i in 0..4 {
        let (x, y) = (s[i][0], s[i][1]);
        let (u, v) = (d[i][0], d[i][1]);
        a[i * 8..i * 8 + 8].copy_from_slice(&[x, y, 1.0, 0.0, 0.0, 0.0, -x * u, -y * u].map(f64::from));
        a[i * 8 + 32..i * 8 + 40].copy_from_slice(&[0.0, 0.0, 0.0, x, y, 1.0, -x * v, -y * v].map(f64::from));
        (b[i], b[i + 4]) = (u as f64, v as f64);
    }
    let x = solve_lu(a, b);
    std::array::from_fn(|i| if i < 8 { x[i] } else { 1.0 })
}

#[inline(always)]
pub fn transform_point<T: Real>(m: &[f64; 9], x: T, y: T) -> (T, T) {
    let (x, y) = (x.f64(), y.f64());
    let w = x * m[6] + y * m[7] + m[8];
    let keep = w.abs() > f32::EPSILON as f64;
    let w = 1.0 / w;
    let (u, v) = (T::of((x * m[0] + y * m[1] + m[2]) * w), T::of((x * m[3] + y * m[4] + m[5]) * w));
    if keep {
        (u, v)
    } else {
        (T::ZERO, T::ZERO)
    }
}

fn transform<T: Real + Pixel>(s: *const DaiImage, d: *const DaiImage, m: &[f64; 9]) -> Result {
    let sp = src::<T>(s, 2)?;
    let mut dp = dst::<T>(d, 2)?;
    require(sp.width() == dp.width() && sp.height() == dp.height())?;
    no_overlap(&[dp.byte_range()], &[sp.byte_range()])?;
    let (w, h) = (sp.width(), sp.height());
    par::rows_mut(&mut dp, 1, (w * h) as f64 * NS_PER_PT, |mut band, rows| {
        simd::dispatch(
            #[inline(always)]
            || {
                for (r, y) in rows.clone().enumerate() {
                    let (si, di) = (sp.row(y), band.row_mut(r));
                    for (p, q) in si.chunks_exact(2).zip(di.chunks_exact_mut(2)) {
                        (q[0], q[1]) = transform_point(m, p[0], p[1]);
                    }
                }
            },
        )
    });
    Ok(())
}

export! {
    fn dai_calib_get_perspective_transform(src_pts: *const f32, dst_pts: *const f32, out: *mut f64) {
        let read = |p: *const f32| -> Result<[[f32; 2]; 4]> {
            let v: [f32; 8] = array(p)?;
            Ok(std::array::from_fn(|i| [v[2 * i], v[2 * i + 1]]))
        };
        let m = get_perspective_transform(&read(src_pts)?, &read(dst_pts)?);
        values_mut(out, 9)?.copy_from_slice(&m);
        Ok(())
    }

    fn dai_calib_perspective_transform(src_pts: *const DaiImage, dst_pts: *const DaiImage, m: *const f64) {
        let mm: [f64; 9] = array(m)?;
        match elem(src_pts)? {
            Elem::F32 => transform::<f32>(src_pts, dst_pts, &mm),
            Elem::F64 => transform::<f64>(src_pts, dst_pts, &mm),
            _ => Err(Error::Type),
        }
    }
}
