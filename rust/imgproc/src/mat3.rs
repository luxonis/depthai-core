use crate::abi::{array, export, values_mut, Error};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Mat3(pub [f64; 9]);

impl Mat3 {
    pub const IDENTITY: Mat3 = Mat3([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);

    pub fn from_f32(m: &[f32; 9]) -> Mat3 {
        Mat3(m.map(f64::from))
    }

    pub fn to_f32(self) -> [f32; 9] {
        self.0.map(|v| v as f32)
    }

    #[inline(always)]
    fn at(&self, r: usize, c: usize) -> f64 {
        self.0[r * 3 + c]
    }

    pub fn mul(&self, b: &Mat3) -> Mat3 {
        let mut d = [0.0; 9];
        for i in 0..3 {
            for j in 0..3 {
                let t = self.at(i, 0) * b.at(0, j) + self.at(i, 1) * b.at(1, j) + self.at(i, 2) * b.at(2, j);
                d[i * 3 + j] = t + 0.0;
            }
        }
        Mat3(d)
    }

    pub fn transpose(&self) -> Mat3 {
        let m = &self.0;
        Mat3([m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]])
    }

    pub fn det(&self) -> f64 {
        let m = |r, c| self.at(r, c);
        m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1)) - m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0))
            + m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0))
    }

    pub fn adjugate(&self) -> [f64; 9] {
        let s = |r, c| self.at(r, c);
        [
            s(1, 1) * s(2, 2) - s(1, 2) * s(2, 1),
            s(0, 2) * s(2, 1) - s(0, 1) * s(2, 2),
            s(0, 1) * s(1, 2) - s(0, 2) * s(1, 1),
            s(1, 2) * s(2, 0) - s(1, 0) * s(2, 2),
            s(0, 0) * s(2, 2) - s(0, 2) * s(2, 0),
            s(0, 2) * s(1, 0) - s(0, 0) * s(1, 2),
            s(1, 0) * s(2, 1) - s(1, 1) * s(2, 0),
            s(0, 1) * s(2, 0) - s(0, 0) * s(2, 1),
            s(0, 0) * s(1, 1) - s(0, 1) * s(1, 0),
        ]
    }

    pub fn inverse(&self) -> Option<Mat3> {
        let det = self.det();
        (det != 0.0).then(|| Mat3(self.adjugate().map(|v| v * (1.0 / det))))
    }
}

pub fn mul_f32(a: &[f32; 9], b: &[f32; 9]) -> [f32; 9] {
    std::array::from_fn(|i| {
        let (r, c) = (i / 3, i % 3);
        a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c] + 0.0
    })
}

fn read(p: *const f64) -> Result<Mat3, Error> {
    array(p).map(Mat3)
}

fn write(p: *mut f64, m: &Mat3) -> Result<(), Error> {
    values_mut(p, 9)?.copy_from_slice(&m.0);
    Ok(())
}

export! {
    fn dai_imgproc_mat3_mul(a: *const f64, b: *const f64, out: *mut f64) {
        let p = read(a)?.mul(&read(b)?);
        write(out, &p)
    }

    fn dai_imgproc_mat3_invert(m: *const f64, out: *mut f64, invertible: *mut i32) {
        let inv = read(m)?.inverse();
        write(out, &inv.unwrap_or(Mat3([0.0; 9])))?;
        values_mut(invertible, 1)?[0] = inv.is_some() as i32;
        Ok(())
    }
}
