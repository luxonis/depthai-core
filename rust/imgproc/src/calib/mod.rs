mod linalg_abi;
pub mod perspective;
pub mod rodrigues;
pub mod stereo;
pub mod undistort_map;
pub mod undistort_points;

use crate::abi::{values, Error, Result};

fn doubles<'a>(p: *const f64, n: i32) -> Result<Option<&'a [f64]>> {
    if n < 0 {
        return Err(Error::Arg);
    }
    Ok(Some(values(p, n as usize)?).filter(|v| !v.is_empty()))
}
