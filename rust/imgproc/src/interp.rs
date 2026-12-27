// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use std::sync::OnceLock;

use crate::num::saturate_cast;

pub const INTER_BITS: u32 = 5;
pub const INTER_TAB_SIZE: usize = 1 << INTER_BITS;
pub const INTER_TAB_SIZE2: usize = INTER_TAB_SIZE * INTER_TAB_SIZE;
pub const INTER_REMAP_COEF_BITS: u32 = 15;
pub const INTER_REMAP_COEF_SCALE: i32 = 1 << INTER_REMAP_COEF_BITS;

fn cubic(x: f32) -> [f32; 4] {
    const A: f32 = -0.75;
    let c0 = ((A * (x + 1.0) - 5.0 * A) * (x + 1.0) + 8.0 * A) * (x + 1.0) - 4.0 * A;
    let c1 = ((A + 2.0) * x - (A + 3.0)) * x * x + 1.0;
    let c2 = ((A + 2.0) * (1.0 - x) - (A + 3.0)) * (1.0 - x) * (1.0 - x) + 1.0;
    [c0, c1, c2, 1.0 - c0 - c1 - c2]
}

pub struct Tab2D<const KK: usize> {
    pub f: Box<[[f32; KK]; INTER_TAB_SIZE2]>,
    pub i: Box<[[i16; KK]; INTER_TAB_SIZE2]>,
}

pub fn bilinear() -> &'static Tab2D<4> {
    static T: OnceLock<Tab2D<4>> = OnceLock::new();
    T.get_or_init(|| build::<2, 4>(|x| [1.0 - x, x, 0.0, 0.0]))
}

pub fn bicubic() -> &'static Tab2D<16> {
    static T: OnceLock<Tab2D<16>> = OnceLock::new();
    T.get_or_init(|| build::<4, 16>(cubic))
}

fn build<const K: usize, const KK: usize>(coeffs: impl Fn(f32) -> [f32; 4]) -> Tab2D<KK> {
    let scale = 1.0f32 / INTER_TAB_SIZE as f32;
    let tab1: Vec<[f32; 4]> = (0..INTER_TAB_SIZE).map(|i| coeffs(i as f32 * scale)).collect();
    let mut f: Box<[[f32; KK]; INTER_TAB_SIZE2]> = vec![[0.0; KK]; INTER_TAB_SIZE2].into_boxed_slice().try_into().unwrap();
    let mut it: Box<[[i16; KK]; INTER_TAB_SIZE2]> = vec![[0; KK]; INTER_TAB_SIZE2].into_boxed_slice().try_into().unwrap();
    for i in 0..INTER_TAB_SIZE {
        for j in 0..INTER_TAB_SIZE {
            let (ft, itab) = (&mut f[i * INTER_TAB_SIZE + j], &mut it[i * INTER_TAB_SIZE + j]);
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
        for t in bilinear().i.iter() {
            assert_eq!(t.iter().map(|&v| v as i32).sum::<i32>(), INTER_REMAP_COEF_SCALE);
        }
        for t in bicubic().i.iter() {
            assert_eq!(t.iter().map(|&v| v as i32).sum::<i32>(), INTER_REMAP_COEF_SCALE);
        }
        assert_eq!(bilinear().i[0], [32767, 0, 0, 1]);
        assert_eq!(bilinear().i[33], [31 * 31 * 32, 31 * 32, 31 * 32, 32]);
    }
}
