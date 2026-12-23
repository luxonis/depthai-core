// Ported from OpenCV 4.11.0 modules/core/src/mathfuncs_core.simd.hpp, license: notices/opencv-derived-LICENSE

use super::tables::LOG_TAB;

const LN_2: f64 = std::f64::consts::LN_2;
const A0: f32 = 0.333_333_34;
const A1: f32 = -0.5;
const A2: f32 = 1.0;

#[inline(always)]
pub fn log32f(x: f32) -> f32 {
    let i0 = x.to_bits() as i32;
    let m = f32::from_bits(((i0 & ((1 << 15) - 1)) | (127 << 23)) as u32);
    let idx = ((i0 >> 14) & 510) as usize;
    let y0 = (((i0 >> 23) & 0xff) - 127) as f32 * (LN_2 as f32) + f32::from_bits(LOG_TAB[idx]);
    let x0 = (m - 1.0) * f32::from_bits(LOG_TAB[idx + 1]) + if idx == 510 { -1.0 / 512.0 } else { 0.0 };
    ((A0 * x0 + A1) * x0 + A2) * x0 + y0
}
