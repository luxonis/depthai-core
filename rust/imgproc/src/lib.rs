#![deny(unsafe_op_in_unsafe_fn)]

mod abi;
mod border;
mod interp;
mod mat3;
mod num;
mod par;
mod plane;
mod rng;
mod simd;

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
