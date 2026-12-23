use std::arch::aarch64::*;

use super::yuv2rgb::{BY, GY, RY};

#[target_feature(enable = "neon")]
#[inline]
pub fn gray16(r: uint8x16_t, g: uint8x16_t, b: uint8x16_t) -> uint8x16_t {
    let (r0, g0, b0) = (vmovl_u8(vget_low_u8(r)), vmovl_u8(vget_low_u8(g)), vmovl_u8(vget_low_u8(b)));
    let (r1, g1, b1) = (vmovl_high_u8(r), vmovl_high_u8(g), vmovl_high_u8(b));
    let lo = |r: uint16x4_t, g: uint16x4_t, b: uint16x4_t| vmlal_n_u16(vmlal_n_u16(vmull_n_u16(b, BY as u16), g, GY as u16), r, RY as u16);
    let hi = |r: uint16x8_t, g: uint16x8_t, b: uint16x8_t| vmlal_high_n_u16(vmlal_high_n_u16(vmull_high_n_u16(b, BY as u16), g, GY as u16), r, RY as u16);
    let narrow = |r: uint16x8_t, g: uint16x8_t, b: uint16x8_t| {
        vrshrn_high_n_u32::<15>(vrshrn_n_u32::<15>(lo(vget_low_u16(r), vget_low_u16(g), vget_low_u16(b))), hi(r, g, b))
    };
    vmovn_high_u16(vmovn_u16(narrow(r0, g0, b0)), narrow(r1, g1, b1))
}

pub fn split3(s: &[u8], d: [&mut [u8]; 3]) -> usize {
    let w = d[0].len();
    assert!(d.iter().all(|r| r.len() == w) && s.len() >= 3 * w);
    let n = w / 16 * 16;
    for x in (0..n).step_by(16) {
        unsafe {
            let v = vld3q_u8(s.as_ptr().add(3 * x));
            vst1q_u8(d[0].as_mut_ptr().add(x), v.0);
            vst1q_u8(d[1].as_mut_ptr().add(x), v.1);
            vst1q_u8(d[2].as_mut_ptr().add(x), v.2);
        }
    }
    n
}

pub fn swap3(s: &[u8], d: &mut [u8]) -> usize {
    let w = d.len() / 3;
    assert!(s.len() >= 3 * w);
    let n = w / 16 * 16;
    for x in (0..n).step_by(16) {
        unsafe {
            let v = vld3q_u8(s.as_ptr().add(3 * x));
            vst3q_u8(d.as_mut_ptr().add(3 * x), uint8x16x3_t(v.2, v.1, v.0));
        }
    }
    n
}

pub fn drop4(s: &[u8], d: &mut [u8]) -> usize {
    let w = d.len() / 3;
    assert!(s.len() >= 4 * w);
    let n = w / 16 * 16;
    for x in (0..n).step_by(16) {
        unsafe {
            let v = vld4q_u8(s.as_ptr().add(4 * x));
            vst3q_u8(d.as_mut_ptr().add(3 * x), uint8x16x3_t(v.0, v.1, v.2));
        }
    }
    n
}
