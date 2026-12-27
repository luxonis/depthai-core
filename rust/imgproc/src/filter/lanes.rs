pub trait Lane<T>: Copy {
    const N: usize;
    unsafe fn load(s: &[T]) -> Self;
    fn store(self, d: &mut [T]);
    fn min(self, o: Self) -> Self;
    fn max(self, o: Self) -> Self;
    #[inline(always)]
    unsafe fn ld(p: *const T) -> Self {
        unsafe { Self::load(std::slice::from_raw_parts(p, Self::N)) }
    }
    #[inline(always)]
    unsafe fn st(self, p: *mut T) {
        self.store(unsafe { std::slice::from_raw_parts_mut(p, Self::N) })
    }
}

pub trait Body<T> {
    unsafe fn run<L: Lane<T>>(self);
}

pub trait Px: crate::abi::Pixel + Ord + Default {
    fn with_lanes(f: impl Body<Self>);
}

#[cfg(target_arch = "x86_64")]
mod imp {
    use super::{Body, Lane, Px};
    use crate::simd;
    use std::arch::x86_64::*;

    #[derive(Clone, Copy)]
    pub struct Sse8(__m128i);
    #[derive(Clone, Copy)]
    pub struct Sse16(__m128i);
    #[derive(Clone, Copy)]
    pub struct Avx8(__m256i);
    #[derive(Clone, Copy)]
    pub struct Avx16(__m256i);

    macro_rules! io {
        ($t:ty, $n:expr, $reg:ty, $load:ident, $store:ident) => {
            const N: usize = $n;
            #[inline(always)]
            unsafe fn load(s: &[$t]) -> Self {
                let s = &s[..$n];
                Self(unsafe { $load(s.as_ptr() as *const $reg) })
            }
            #[inline(always)]
            fn store(self, d: &mut [$t]) {
                let d = &mut d[..$n];
                unsafe { $store(d.as_mut_ptr() as *mut $reg, self.0) }
            }
        };
    }

    impl Lane<u8> for Sse8 {
        io!(u8, 16, __m128i, _mm_loadu_si128, _mm_storeu_si128);
        #[inline(always)]
        fn min(self, o: Self) -> Self {
            Self(unsafe { _mm_min_epu8(self.0, o.0) })
        }
        #[inline(always)]
        fn max(self, o: Self) -> Self {
            Self(unsafe { _mm_max_epu8(self.0, o.0) })
        }
    }

    impl Lane<u16> for Sse16 {
        io!(u16, 8, __m128i, _mm_loadu_si128, _mm_storeu_si128);
        #[inline(always)]
        fn min(self, o: Self) -> Self {
            Self(unsafe { _mm_sub_epi16(self.0, _mm_subs_epu16(self.0, o.0)) })
        }
        #[inline(always)]
        fn max(self, o: Self) -> Self {
            Self(unsafe { _mm_add_epi16(o.0, _mm_subs_epu16(self.0, o.0)) })
        }
    }

    impl Lane<u8> for Avx8 {
        io!(u8, 32, __m256i, _mm256_loadu_si256, _mm256_storeu_si256);
        #[inline(always)]
        fn min(self, o: Self) -> Self {
            Self(unsafe { _mm256_min_epu8(self.0, o.0) })
        }
        #[inline(always)]
        fn max(self, o: Self) -> Self {
            Self(unsafe { _mm256_max_epu8(self.0, o.0) })
        }
    }

    impl Lane<u16> for Avx16 {
        io!(u16, 16, __m256i, _mm256_loadu_si256, _mm256_storeu_si256);
        #[inline(always)]
        fn min(self, o: Self) -> Self {
            Self(unsafe { _mm256_min_epu16(self.0, o.0) })
        }
        #[inline(always)]
        fn max(self, o: Self) -> Self {
            Self(unsafe { _mm256_max_epu16(self.0, o.0) })
        }
    }

    impl Px for u8 {
        #[inline(always)]
        fn with_lanes(f: impl Body<u8>) {
            if simd::level() >= simd::AVX2 {
                unsafe {
                    simd::avx2(
                        #[inline(always)]
                        || f.run::<Avx8>(),
                    )
                }
            } else {
                unsafe { f.run::<Sse8>() }
            }
        }
    }

    impl Px for u16 {
        #[inline(always)]
        fn with_lanes(f: impl Body<u16>) {
            if simd::level() >= simd::AVX2 {
                unsafe {
                    simd::avx2(
                        #[inline(always)]
                        || f.run::<Avx16>(),
                    )
                }
            } else {
                unsafe { f.run::<Sse16>() }
            }
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod imp {
    use super::{Body, Lane, Px};
    use std::arch::aarch64::*;

    #[derive(Clone, Copy)]
    pub struct Neon8(uint8x16_t);
    #[derive(Clone, Copy)]
    pub struct Neon16(uint16x8_t);

    impl Lane<u8> for Neon8 {
        const N: usize = 16;
        #[inline(always)]
        unsafe fn load(s: &[u8]) -> Self {
            let s = &s[..16];
            Self(unsafe { vld1q_u8(s.as_ptr()) })
        }
        #[inline(always)]
        fn store(self, d: &mut [u8]) {
            let d = &mut d[..16];
            unsafe { vst1q_u8(d.as_mut_ptr(), self.0) }
        }
        #[inline(always)]
        fn min(self, o: Self) -> Self {
            Self(unsafe { vminq_u8(self.0, o.0) })
        }
        #[inline(always)]
        fn max(self, o: Self) -> Self {
            Self(unsafe { vmaxq_u8(self.0, o.0) })
        }
    }

    impl Lane<u16> for Neon16 {
        const N: usize = 8;
        #[inline(always)]
        unsafe fn load(s: &[u16]) -> Self {
            let s = &s[..8];
            Self(unsafe { vld1q_u16(s.as_ptr()) })
        }
        #[inline(always)]
        fn store(self, d: &mut [u16]) {
            let d = &mut d[..8];
            unsafe { vst1q_u16(d.as_mut_ptr(), self.0) }
        }
        #[inline(always)]
        fn min(self, o: Self) -> Self {
            Self(unsafe { vminq_u16(self.0, o.0) })
        }
        #[inline(always)]
        fn max(self, o: Self) -> Self {
            Self(unsafe { vmaxq_u16(self.0, o.0) })
        }
    }

    impl Px for u8 {
        #[inline(always)]
        fn with_lanes(f: impl Body<u8>) {
            unsafe { f.run::<Neon8>() }
        }
    }

    impl Px for u16 {
        #[inline(always)]
        fn with_lanes(f: impl Body<u16>) {
            unsafe { f.run::<Neon16>() }
        }
    }
}

#[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
mod imp {
    use super::{Body, Lane, Px};

    #[derive(Clone, Copy)]
    pub struct One<T>(T);

    impl<T: Copy + Ord> Lane<T> for One<T> {
        const N: usize = 1;
        unsafe fn load(s: &[T]) -> Self {
            One(s[0])
        }
        fn store(self, d: &mut [T]) {
            d[0] = self.0;
        }
        fn min(self, o: Self) -> Self {
            One(self.0.min(o.0))
        }
        fn max(self, o: Self) -> Self {
            One(self.0.max(o.0))
        }
    }

    impl Px for u8 {
        fn with_lanes(f: impl Body<u8>) {
            unsafe { f.run::<One<u8>>() }
        }
    }

    impl Px for u16 {
        fn with_lanes(f: impl Body<u16>) {
            unsafe { f.run::<One<u16>>() }
        }
    }
}
