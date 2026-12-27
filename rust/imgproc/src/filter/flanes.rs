pub trait FLane: Copy {
    const N: usize;
    unsafe fn splat(v: f32) -> Self;
    fn add(self, o: Self) -> Self;
    fn mul(self, o: Self) -> Self;
    unsafe fn ld(p: *const f32) -> Self;
    unsafe fn st(self, p: *mut f32);
    unsafe fn st_u8(self, p: *mut u8);
}

#[cfg(target_arch = "x86_64")]
mod imp {
    use super::FLane;
    use std::arch::x86_64::*;

    #[derive(Clone, Copy)]
    pub struct Sse(__m128);
    #[derive(Clone, Copy)]
    pub struct Avx(__m256);
    #[derive(Clone, Copy)]
    pub struct Avx512(__m512);

    impl FLane for Sse {
        const N: usize = 4;
        #[inline(always)]
        unsafe fn splat(v: f32) -> Self {
            Sse(unsafe { _mm_set1_ps(v) })
        }
        #[inline(always)]
        fn add(self, o: Self) -> Self {
            Sse(unsafe { _mm_add_ps(self.0, o.0) })
        }
        #[inline(always)]
        fn mul(self, o: Self) -> Self {
            Sse(unsafe { _mm_mul_ps(self.0, o.0) })
        }
        #[inline(always)]
        unsafe fn ld(p: *const f32) -> Self {
            Sse(unsafe { _mm_loadu_ps(p) })
        }
        #[inline(always)]
        unsafe fn st(self, p: *mut f32) {
            unsafe { _mm_storeu_ps(p, self.0) }
        }
        #[inline(always)]
        unsafe fn st_u8(self, p: *mut u8) {
            unsafe {
                let i = _mm_cvtps_epi32(self.0);
                let w = _mm_packs_epi32(i, i);
                let b = _mm_packus_epi16(w, w);
                (p as *mut i32).write_unaligned(_mm_cvtsi128_si32(b));
            }
        }
    }

    impl FLane for Avx {
        const N: usize = 8;
        #[inline(always)]
        unsafe fn splat(v: f32) -> Self {
            Avx(unsafe { _mm256_set1_ps(v) })
        }
        #[inline(always)]
        fn add(self, o: Self) -> Self {
            Avx(unsafe { _mm256_add_ps(self.0, o.0) })
        }
        #[inline(always)]
        fn mul(self, o: Self) -> Self {
            Avx(unsafe { _mm256_mul_ps(self.0, o.0) })
        }
        #[inline(always)]
        unsafe fn ld(p: *const f32) -> Self {
            Avx(unsafe { _mm256_loadu_ps(p) })
        }
        #[inline(always)]
        unsafe fn st(self, p: *mut f32) {
            unsafe { _mm256_storeu_ps(p, self.0) }
        }
        #[inline(always)]
        unsafe fn st_u8(self, p: *mut u8) {
            unsafe {
                let i = _mm256_cvtps_epi32(self.0);
                let w = _mm_packs_epi32(_mm256_castsi256_si128(i), _mm256_extracti128_si256::<1>(i));
                _mm_storel_epi64(p as *mut __m128i, _mm_packus_epi16(w, w));
            }
        }
    }

    impl FLane for Avx512 {
        const N: usize = 16;
        #[inline(always)]
        unsafe fn splat(v: f32) -> Self {
            Avx512(unsafe { _mm512_set1_ps(v) })
        }
        #[inline(always)]
        fn add(self, o: Self) -> Self {
            Avx512(unsafe { _mm512_add_ps(self.0, o.0) })
        }
        #[inline(always)]
        fn mul(self, o: Self) -> Self {
            Avx512(unsafe { _mm512_mul_ps(self.0, o.0) })
        }
        #[inline(always)]
        unsafe fn ld(p: *const f32) -> Self {
            Avx512(unsafe { _mm512_loadu_ps(p) })
        }
        #[inline(always)]
        unsafe fn st(self, p: *mut f32) {
            unsafe { _mm512_storeu_ps(p, self.0) }
        }
        #[inline(always)]
        unsafe fn st_u8(self, p: *mut u8) {
            unsafe {
                let i = _mm512_max_epi32(_mm512_cvtps_epi32(self.0), _mm512_setzero_si512());
                _mm_storeu_si128(p as *mut __m128i, _mm512_cvtusepi32_epi8(i));
            }
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod imp {
    use super::FLane;
    use std::arch::aarch64::*;

    #[derive(Clone, Copy)]
    pub struct Neon(float32x4_t);

    impl FLane for Neon {
        const N: usize = 4;
        #[inline(always)]
        unsafe fn splat(v: f32) -> Self {
            Neon(unsafe { vdupq_n_f32(v) })
        }
        #[inline(always)]
        fn add(self, o: Self) -> Self {
            Neon(unsafe { vaddq_f32(self.0, o.0) })
        }
        #[inline(always)]
        fn mul(self, o: Self) -> Self {
            Neon(unsafe { vmulq_f32(self.0, o.0) })
        }
        #[inline(always)]
        unsafe fn ld(p: *const f32) -> Self {
            Neon(unsafe { vld1q_f32(p) })
        }
        #[inline(always)]
        unsafe fn st(self, p: *mut f32) {
            unsafe { vst1q_f32(p, self.0) }
        }
        #[inline(always)]
        unsafe fn st_u8(self, p: *mut u8) {
            unsafe {
                let w = vqmovun_s32(vcvtnq_s32_f32(self.0));
                let b = vqmovn_u16(vcombine_u16(w, w));
                (p as *mut u32).write_unaligned(vget_lane_u32::<0>(vreinterpret_u32_u8(b)));
            }
        }
    }
}

#[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
mod imp {
    use super::FLane;

    #[derive(Clone, Copy)]
    pub struct One(f32);

    impl FLane for One {
        const N: usize = 1;
        unsafe fn splat(v: f32) -> Self {
            One(v)
        }
        fn add(self, o: Self) -> Self {
            One(self.0 + o.0)
        }
        fn mul(self, o: Self) -> Self {
            One(self.0 * o.0)
        }
        unsafe fn ld(p: *const f32) -> Self {
            One(unsafe { *p })
        }
        unsafe fn st(self, p: *mut f32) {
            unsafe { *p = self.0 }
        }
        unsafe fn st_u8(self, p: *mut u8) {
            unsafe { *p = super::super::sep::store_u8(self.0) }
        }
    }
}

#[cfg(target_arch = "aarch64")]
pub use imp::Neon as Base;
#[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
pub use imp::One as Base;
#[cfg(target_arch = "x86_64")]
pub use imp::{Avx, Avx512, Sse as Base};
