#![deny(unsafe_op_in_unsafe_fn)]

mod abi;
mod arith;
mod border;
mod calib;
mod color;
mod contour;
mod convert;
mod depth;
mod estimate;
mod features;
mod filter;
#[cfg(feature = "gpu")]
mod gpu;
mod interp;
mod linalg;
mod lut;
mod mat3;
mod num;
mod par;
mod plane;
mod points;
mod region;
mod remap;
mod resize;
mod rng;
mod simd;
mod stitch;
mod tensor;
mod warp;

use abi::{export, Error};

export! {
    fn dai_imgproc_set_simd_cap(cap: i32, level: *mut i32) {
        if !(0..=2).contains(&cap) {
            return Err(Error::Arg);
        }
        simd::set_cap(cap as u8);
        abi::values_mut(level, 1)?[0] = simd::level() as i32;
        Ok(())
    }
}
