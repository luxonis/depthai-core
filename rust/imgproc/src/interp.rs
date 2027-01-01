// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use std::sync::OnceLock;

use crate::num::saturate_cast;

pub const INTER_BITS: u32 = 8;
pub const INTER_TAB_SIZE: usize = 1 << INTER_BITS;
pub const LINEAR_COEF_BITS: u32 = 2 * INTER_BITS;
const _: () = assert!(INTER_BITS <= 8);
const CUBIC_BITS: u32 = 5;
const CUBIC_TAB_SIZE: usize = 1 << CUBIC_BITS;
pub const CUBIC_TAB_SIZE2: usize = CUBIC_TAB_SIZE * CUBIC_TAB_SIZE;
pub const INTER_REMAP_COEF_BITS: u32 = 15;
pub const INTER_REMAP_COEF_SCALE: i32 = 1 << INTER_REMAP_COEF_BITS;

#[inline(always)]
pub fn linear_weights(frac: u16) -> [i32; 4] {
    let (fx, fy) = ((frac as usize & (INTER_TAB_SIZE - 1)) as i32, (frac >> INTER_BITS) as i32);
    let (gx, gy) = (INTER_TAB_SIZE as i32 - fx, INTER_TAB_SIZE as i32 - fy);
    [gx * gy, fx * gy, gx * fy, fx * fy]
}

#[inline(always)]
pub fn linear_weights_f(frac: u16) -> [f32; 4] {
    linear_weights(frac).map(|w| w as f32 * (1.0 / (1 << LINEAR_COEF_BITS) as f32))
}

#[inline(always)]
pub fn cubic_position(sx: i32, sy: i32, frac: u16) -> (i32, i32, usize) {
    const DROP: u32 = INTER_BITS - CUBIC_BITS;
    let round = |f: u16| (f as i32 + (1 << (DROP - 1)) - 1 + ((f as i32 >> DROP) & 1)) >> DROP;
    let (x, y) = (round(frac & (INTER_TAB_SIZE as u16 - 1)), round(frac >> INTER_BITS));
    let mask = CUBIC_TAB_SIZE as i32 - 1;
    (sx + (x >> CUBIC_BITS), sy + (y >> CUBIC_BITS), ((y & mask) * CUBIC_TAB_SIZE as i32 + (x & mask)) as usize)
}

fn cubic(x: f32) -> [f32; 4] {
    const A: f32 = -0.75;
    let c0 = ((A * (x + 1.0) - 5.0 * A) * (x + 1.0) + 8.0 * A) * (x + 1.0) - 4.0 * A;
    let c1 = ((A + 2.0) * x - (A + 3.0)) * x * x + 1.0;
    let c2 = ((A + 2.0) * (1.0 - x) - (A + 3.0)) * (1.0 - x) * (1.0 - x) + 1.0;
    [c0, c1, c2, 1.0 - c0 - c1 - c2]
}

pub struct Tab2D<const KK: usize> {
    pub f: Box<[[f32; KK]; CUBIC_TAB_SIZE2]>,
    pub i: Box<[[i16; KK]; CUBIC_TAB_SIZE2]>,
}

pub fn bicubic() -> &'static Tab2D<16> {
    static T: OnceLock<Tab2D<16>> = OnceLock::new();
    T.get_or_init(|| build::<4, 16>(cubic))
}

fn build<const K: usize, const KK: usize>(coeffs: impl Fn(f32) -> [f32; 4]) -> Tab2D<KK> {
    let scale = 1.0f32 / CUBIC_TAB_SIZE as f32;
    let tab1: Vec<[f32; 4]> = (0..CUBIC_TAB_SIZE).map(|i| coeffs(i as f32 * scale)).collect();
    let mut f: Box<[[f32; KK]; CUBIC_TAB_SIZE2]> = vec![[0.0; KK]; CUBIC_TAB_SIZE2].into_boxed_slice().try_into().unwrap();
    let mut it: Box<[[i16; KK]; CUBIC_TAB_SIZE2]> = vec![[0; KK]; CUBIC_TAB_SIZE2].into_boxed_slice().try_into().unwrap();
    for i in 0..CUBIC_TAB_SIZE {
        for j in 0..CUBIC_TAB_SIZE {
            let (ft, itab) = (&mut f[i * CUBIC_TAB_SIZE + j], &mut it[i * CUBIC_TAB_SIZE + j]);
            let mut isum = 0i32;
            for k1 in 0..K {
                let vy = tab1[i][k1];
                for k2 in 0..K {
                    let v = vy * tab1[j][k2];
                    ft[k1 * K + k2] = v;
                    itab[k1 * K + k2] = saturate_cast(v * INTER_REMAP_COEF_SCALE as f32);
                    isum += itab[k1 * K + k2] as i32;
                }
            }
            if isum != INTER_REMAP_COEF_SCALE {
                let diff = isum - INTER_REMAP_COEF_SCALE;
                let at = |t: &[i16; KK], k: usize| if k < KK { t[k] } else { 0 };
                let c = (K / 2) * K + K / 2;
                let (mut lo, mut hi) = (c, c);
                for k1 in K / 2..K / 2 + 2 {
                    for k2 in K / 2..K / 2 + 2 {
                        let k = k1 * K + k2;
                        if at(itab, k) < at(itab, lo) {
                            lo = k;
                        } else if at(itab, k) > at(itab, hi) {
                            hi = k;
                        }
                    }
                }
                let k = if diff < 0 { hi } else { lo };
                itab[k] = (itab[k] as i32 - diff) as i16;
            }
        }
    }
    Tab2D { f, i: it }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sums_are_exact() {
        for t in bicubic().i.iter() {
            assert_eq!(t.iter().map(|&v| v as i32).sum::<i32>(), INTER_REMAP_COEF_SCALE);
        }
        for f in 0..=u16::MAX {
            let w = linear_weights(f);
            assert_eq!(w.iter().sum::<i32>(), 1 << LINEAR_COEF_BITS);
            assert_eq!(linear_weights_f(f), w.map(|v| v as f32 / 65536.0));
        }
        assert_eq!(linear_weights(0), [65536, 0, 0, 0]);
        assert_eq!(linear_weights(0x0180), [128 * 255, 128 * 255, 128, 128]);
    }

    #[test]
    fn cubic_positions_round_to_the_nearest_step() {
        assert_eq!(cubic_position(5, 7, 0), (5, 7, 0));
        assert_eq!(cubic_position(5, 7, 3), (5, 7, 0));
        assert_eq!(cubic_position(5, 7, 4), (5, 7, 0));
        assert_eq!(cubic_position(5, 7, 5), (5, 7, 1));
        assert_eq!(cubic_position(5, 7, 12), (5, 7, 2));
        assert_eq!(cubic_position(5, 7, 252), (6, 7, 0));
        assert_eq!(cubic_position(5, 7, 244), (5, 7, 30));
        assert_eq!(cubic_position(5, 7, 252 << 8 | 12), (5, 8, 2));
    }

    #[test]
    fn cubic_positions_have_no_mean_shift() {
        let step = (INTER_TAB_SIZE / CUBIC_TAB_SIZE) as i32;
        let shift: i32 = (0..INTER_TAB_SIZE as u16)
            .map(|f| {
                let (sx, _, k) = cubic_position(0, 0, f);
                (sx * CUBIC_TAB_SIZE as i32 + (k % CUBIC_TAB_SIZE) as i32) * step - f as i32
            })
            .sum();
        assert_eq!(shift, 0);
    }
}
