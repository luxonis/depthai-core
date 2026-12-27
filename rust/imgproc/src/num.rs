// Ported from OpenCV 4.11.0 modules/core/include/opencv2/core/cvdef.h, modules/core/include/opencv2/core/fast_math.hpp, modules/core/include/opencv2/core/saturate.hpp, license: notices/opencv-derived-LICENSE

pub fn cpp_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

pub fn cpp_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

#[inline(always)]
pub fn cv_round(v: f64) -> i32 {
    const MAGIC: f64 = 6_755_399_441_055_744.0;
    let r = ((v + MAGIC).to_bits() as i64).wrapping_sub(MAGIC.to_bits() as i64);
    if r >= i32::MIN as i64 && r <= i32::MAX as i64 {
        r as i32
    } else {
        i32::MIN
    }
}

#[inline(always)]
pub fn round_even_f32(v: f32) -> f32 {
    let magic = 8_388_608f32.copysign(v);
    if v.abs() < 8_388_608.0 {
        (v + magic) - magic
    } else {
        v
    }
}

#[inline(always)]
pub fn cv_round_f32(v: f32) -> i32 {
    let r = round_even_f32(v);
    if (-2_147_483_648.0..2_147_483_648.0).contains(&r) {
        unsafe { r.to_int_unchecked() }
    } else {
        i32::MIN
    }
}

#[inline(always)]
pub fn order_toggle(v: i32) -> i32 {
    v ^ ((v >> 31) as u32 >> 1) as i32
}

#[inline(always)]
pub fn cv_floor(v: f64) -> i32 {
    to_i32(v.floor())
}

#[inline(always)]
pub fn cv_floor_f32(v: f32) -> i32 {
    to_i32(v.floor() as f64)
}

#[inline(always)]
pub fn cv_ceil(v: f64) -> i32 {
    to_i32(v.ceil())
}

#[inline(always)]
pub fn cv_ceil_f32(v: f32) -> i32 {
    to_i32(v.ceil() as f64)
}

#[inline(always)]
fn to_i32(r: f64) -> i32 {
    if (-2147483648.0..=2147483647.0).contains(&r) {
        r as i32
    } else {
        i32::MIN
    }
}

#[repr(transparent)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct F16(pub u16);

impl F16 {
    #[inline(always)]
    pub fn from_f32(x: f32) -> F16 {
        let mut u = x.to_bits();
        let sign = u & 0x8000_0000;
        u ^= sign;
        let w = if u >= 0x4780_0000 {
            if u > 0x7f80_0000 {
                0x7e00
            } else {
                0x7c00
            }
        } else if u < 0x3880_0000 {
            (f32::from_bits(u) + 0.5).to_bits().wrapping_sub(0x3f00_0000)
        } else {
            let t = u.wrapping_add(0xc800_0fff);
            (t + ((u >> 13) & 1)) >> 13
        };
        F16((w | (sign >> 16)) as u16)
    }

    #[inline(always)]
    pub fn to_f32(self) -> f32 {
        let w = self.0 as u32;
        let t = ((w & 0x7fff) << 13) + 0x3800_0000;
        let sign = (w & 0x8000) << 16;
        let e = w & 0x7c00;
        let u = if e >= 0x7c00 {
            (t + 0x3800_0000) | ((w & 0x3ff != 0) as u32) << 22
        } else if e == 0 {
            (f32::from_bits(t + (1 << 23)) - f32::from_bits(0x3880_0000)).to_bits()
        } else {
            t
        };
        f32::from_bits(u | sign)
    }
}

pub trait SaturateCast<D> {
    fn sat(self) -> D;
}

#[inline(always)]
pub fn saturate_cast<D, S: SaturateCast<D>>(v: S) -> D {
    v.sat()
}

macro_rules! sat_int {
    ($d:ty; $($s:ty),*) => {$(
        impl SaturateCast<$d> for $s {
            #[inline(always)]
            fn sat(self) -> $d {
                (self as i64).clamp(<$d>::MIN as i64, <$d>::MAX as i64) as $d
            }
        }
    )*};
}
macro_rules! sat_float {
    ($($d:ty),*) => {$(
        impl SaturateCast<$d> for f32 {
            #[inline(always)]
            fn sat(self) -> $d {
                cv_round_f32(self).sat()
            }
        }
        impl SaturateCast<$d> for f64 {
            #[inline(always)]
            fn sat(self) -> $d {
                cv_round(self).sat()
            }
        }
        impl SaturateCast<$d> for F16 {
            #[inline(always)]
            fn sat(self) -> $d {
                self.to_f32().sat()
            }
        }
    )*};
}
macro_rules! to_float {
    ($($s:ty),*) => {$(
        impl SaturateCast<f32> for $s {
            #[inline(always)]
            fn sat(self) -> f32 {
                self as f32
            }
        }
        impl SaturateCast<f64> for $s {
            #[inline(always)]
            fn sat(self) -> f64 {
                self as f64
            }
        }
        impl SaturateCast<F16> for $s {
            #[inline(always)]
            fn sat(self) -> F16 {
                F16::from_f32(self as f32)
            }
        }
    )*};
}

sat_int!(u8; u8, i8, u16, i16, i32);
sat_int!(i8; u8, i8, u16, i16, i32);
sat_int!(u16; u8, i8, u16, i16, i32);
sat_int!(i16; u8, i8, u16, i16, i32);
sat_int!(i32; u8, i8, u16, i16, i32);
sat_float!(u8, i8, u16, i16);
to_float!(u8, i8, u16, i16, i32, f32, f64);

impl SaturateCast<i32> for f32 {
    #[inline(always)]
    fn sat(self) -> i32 {
        cv_round_f32(self)
    }
}
impl SaturateCast<i32> for f64 {
    #[inline(always)]
    fn sat(self) -> i32 {
        cv_round(self)
    }
}
impl SaturateCast<i32> for F16 {
    #[inline(always)]
    fn sat(self) -> i32 {
        cv_round_f32(self.to_f32())
    }
}
impl SaturateCast<f32> for F16 {
    #[inline(always)]
    fn sat(self) -> f32 {
        self.to_f32()
    }
}
impl SaturateCast<F16> for F16 {
    #[inline(always)]
    fn sat(self) -> F16 {
        F16::from_f32(self.to_f32())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plain_f32(v: f32) -> i32 {
        to_i32(v.round_ties_even() as f64)
    }

    #[test]
    fn cv_round_f32_equals_round_ties_even() {
        for bits in (0..=u32::MAX).step_by(1013) {
            let v = f32::from_bits(bits);
            assert_eq!(cv_round_f32(v), plain_f32(v), "{v:e}");
        }
    }

    #[test]
    #[ignore = "all 2^32 values: about 10 s in a release build"]
    fn cv_round_f32_equals_round_ties_even_everywhere() {
        let bad = (0..=u32::MAX).map(f32::from_bits).find(|&v| cv_round_f32(v) != plain_f32(v));
        assert_eq!(bad, None);
    }

    #[test]
    fn cv_round_equals_round_ties_even() {
        let plain = |v: f64| to_i32(v.round_ties_even());
        let limits = [
            0.0,
            0.5,
            1.5,
            2.5,
            2147483646.5,
            2147483647.0,
            2147483647.5,
            2147483648.0,
            2147483648.5,
            2147483649.0,
            4294967296.0,
            2251799813685247.5,
            2251799813685248.0,
            4503599627370496.0,
            1.0e16,
        ];
        for v in limits.iter().flat_map(|&v: &f64| [v, v.next_up(), v.next_down()]).flat_map(|v| [v, -v]) {
            assert_eq!(cv_round(v), plain(v), "{v:e}");
        }
        for v in [f64::NAN, -f64::NAN, f64::INFINITY, f64::NEG_INFINITY, f64::MAX, f64::MIN, f64::MIN_POSITIVE] {
            assert_eq!(cv_round(v), plain(v), "{v:e}");
        }
        let mut s = 1u64;
        for i in 0..20_000_000u64 {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let bits = s ^ (s >> 29);
            let v = if i % 2 == 0 { f64::from_bits(bits) } else { (bits as i64 >> 20) as f64 / 4096.0 };
            assert_eq!(cv_round(v), plain(v), "{v:e} {bits:x}");
        }
    }

    #[test]
    fn round_floor_ceil_limits() {
        assert_eq!(cv_round(0.5), 0);
        assert_eq!(cv_round(1.5), 2);
        assert_eq!(cv_round(-2.5), -2);
        assert_eq!(cv_round(2147483647.4), i32::MAX);
        assert_eq!(cv_round(2147483647.5), i32::MIN);
        assert_eq!(cv_round(-2147483648.5), i32::MIN);
        assert_eq!(cv_round(f64::NAN), i32::MIN);
        assert_eq!(cv_round(f64::INFINITY), i32::MIN);
        assert_eq!(cv_round_f32(-0.5), 0);
        assert_eq!(cv_round_f32(2147483520.0), 2147483520);
        assert_eq!(cv_round_f32(2147483648.0), i32::MIN);
        assert_eq!(cv_floor(-0.5), -1);
        assert_eq!(cv_floor(-2147483648.0), i32::MIN);
        assert_eq!(cv_floor(-2147483648.5), i32::MIN);
        assert_eq!(cv_floor(2147483647.9), i32::MAX);
        assert_eq!(cv_ceil(2147483647.1), i32::MIN);
        assert_eq!(cv_ceil(-0.5), 0);
        assert_eq!(cv_floor_f32(f32::NAN), i32::MIN);
    }

    #[test]
    fn saturate() {
        assert_eq!(saturate_cast::<u8, _>(-1i32), 0);
        assert_eq!(saturate_cast::<u8, _>(300i16), 255);
        assert_eq!(saturate_cast::<i8, _>(200u8), 127);
        assert_eq!(saturate_cast::<u16, _>(-5i8), 0);
        assert_eq!(saturate_cast::<i16, _>(40000u16), 32767);
        assert_eq!(saturate_cast::<u8, _>(254.5f32), 254);
        assert_eq!(saturate_cast::<u8, _>(f32::NAN), 0);
        assert_eq!(saturate_cast::<i16, _>(f64::NAN), -32768, "cvRound(NaN) = INT_MIN");
        assert_eq!(saturate_cast::<i8, _>(f64::INFINITY), -128);
        assert_eq!(saturate_cast::<i32, _>(1e10f64), i32::MIN);
        assert_eq!(saturate_cast::<f32, _>(16777217i32), 16777216.0);
    }

    #[test]
    fn half_round_trip_all_values() {
        for w in 0..=u16::MAX {
            let h = F16(w);
            let f = h.to_f32();
            let back = F16::from_f32(f);
            if f.is_nan() {
                assert_eq!(back.0 & 0x7fff, 0x7e00, "{w:#x}");
                assert_ne!(f.to_bits() & 0x0040_0000, 0, "{w:#x}");
            } else {
                assert_eq!(back, h, "{w:#x} -> {f}");
            }
        }
        assert_eq!(F16::from_f32(65520.0).0, 0x7c00);
        assert_eq!(F16::from_f32(65519.0).0, 0x7bff);
        assert_eq!(F16::from_f32(-0.0).0, 0x8000);
        assert_eq!(F16::from_f32(1e-8).0, 0);
        assert_eq!(F16::from_f32(f32::from_bits(0x3880_0000)).0, 0x0400);
    }
}
