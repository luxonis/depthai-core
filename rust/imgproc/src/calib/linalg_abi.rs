use crate::abi::{export, require, values, values_mut};
use crate::linalg::{solve_svd, svd, Mat};

export! {
    fn dai_calib_solve_svd(a: *const f64, a_len: u32, b: *const f64, rows: u32, x: *mut f64, cols: u32) {
        let (a, m, n) = (values(a, a_len as usize)?, rows as usize, cols as usize);
        require(n > 0 && m >= n && a.len() == m * n)?;
        values_mut(x, n)?.copy_from_slice(&solve_svd(&Mat::from_vec(m, n, a.to_vec()), values(b, m)?));
        Ok(())
    }

    fn dai_calib_svd_solve_z(a: *const f64, rows: u32, x: *mut f64) {
        require(rows >= 4)?;
        let (_, vt) = svd(&Mat::from_vec(rows as usize, 4, values(a, 4 * rows as usize)?.to_vec()));
        values_mut(x, 4)?.copy_from_slice(&vt.data[12..]);
        Ok(())
    }
}
