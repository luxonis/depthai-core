#[inline(always)]
pub fn f32_to_int<const U16: bool>(i: &[f32], o: &mut [u8], a: f32, b: f32) -> usize {
    assert!(o.len() >= i.len() * if U16 { 2 } else { 1 });
    #[cfg(target_arch = "x86_64")]
    if crate::simd::level() >= crate::simd::AVX2 {
        return unsafe { avx2::f32_to_int::<U16>(i, o, a, b) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::f32_to_int::<U16>(i, o, a, b) };
    }
    #[allow(unreachable_code)]
    {
        let _ = (i, o, a, b);
        0
    }
}

#[inline(always)]
pub fn f16_to_f32(i: &[u16], o: &mut [f32]) -> usize {
    assert!(o.len() >= i.len());
    #[cfg(target_arch = "x86_64")]
    if crate::simd::level() >= crate::simd::AVX2 {
        return unsafe { avx2::f16_to_f32(i, o) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::f16_to_f32(i, o) };
    }
    #[allow(unreachable_code)]
    {
        let _ = (i, o);
        0
    }
}

#[inline(always)]
pub fn f32_to_f16(i: &[f32], o: &mut [u16]) -> usize {
    assert!(o.len() >= i.len());
    #[cfg(target_arch = "x86_64")]
    if crate::simd::level() >= crate::simd::AVX2 {
        return unsafe { avx2::f32_to_f16(i, o) };
    }
    #[cfg(target_arch = "aarch64")]
    {
        return unsafe { neon::f32_to_f16(i, o) };
    }
    #[allow(unreachable_code)]
    {
        let _ = (i, o);
        0
    }
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    pub unsafe fn f32_to_int<const U16: bool>(i: &[f32], o: &mut [u8], a: f32, b: f32) -> usize {
        let n = i.len() / 32 * 32;
        let (va, vb) = (_mm256_set1_ps(a), _mm256_set1_ps(b));
        let (ip, op) = (i.as_ptr(), o.as_mut_ptr());
        let mut j = 0;
        while j < n {
            unsafe {
                let r0 = round8(ip.add(j), va, vb);
                let r1 = round8(ip.add(j + 8), va, vb);
                let r2 = round8(ip.add(j + 16), va, vb);
                let r3 = round8(ip.add(j + 24), va, vb);
                if U16 {
                    let p01 = _mm256_permute4x64_epi64::<0xd8>(_mm256_packus_epi32(r0, r1));
                    let p23 = _mm256_permute4x64_epi64::<0xd8>(_mm256_packus_epi32(r2, r3));
                    _mm256_storeu_si256(op.add(2 * j) as *mut __m256i, p01);
                    _mm256_storeu_si256(op.add(2 * j + 32) as *mut __m256i, p23);
                } else {
                    let w = _mm256_packus_epi16(_mm256_packs_epi32(r0, r1), _mm256_packs_epi32(r2, r3));
                    let w = _mm256_permutevar8x32_epi32(w, _mm256_setr_epi32(0, 4, 1, 5, 2, 6, 3, 7));
                    _mm256_storeu_si256(op.add(j) as *mut __m256i, w);
                }
            }
            j += 32;
        }
        n
    }

    #[target_feature(enable = "avx2")]
    #[inline]
    unsafe fn round8(p: *const f32, va: __m256, vb: __m256) -> __m256i {
        let v = unsafe { _mm256_loadu_ps(p) };
        _mm256_cvtps_epi32(_mm256_add_ps(_mm256_mul_ps(v, va), vb))
    }

    #[target_feature(enable = "avx2,f16c")]
    pub unsafe fn f16_to_f32(i: &[u16], o: &mut [f32]) -> usize {
        let n = i.len() / 16 * 16;
        for j in (0..n).step_by(16) {
            unsafe {
                let (a, b) = (_mm_loadu_si128(i.as_ptr().add(j) as *const __m128i), _mm_loadu_si128(i.as_ptr().add(j + 8) as *const __m128i));
                _mm256_storeu_ps(o.as_mut_ptr().add(j), _mm256_cvtph_ps(a));
                _mm256_storeu_ps(o.as_mut_ptr().add(j + 8), _mm256_cvtph_ps(b));
            }
        }
        n
    }

    #[target_feature(enable = "avx2,f16c")]
    pub unsafe fn f32_to_f16(i: &[f32], o: &mut [u16]) -> usize {
        let n = i.len() / 16 * 16;
        for j in (0..n).step_by(16) {
            unsafe {
                let (a, b) = (_mm256_loadu_ps(i.as_ptr().add(j)), _mm256_loadu_ps(i.as_ptr().add(j + 8)));
                let h = _mm256_set_m128i(half8(b), half8(a));
                _mm256_storeu_si256(o.as_mut_ptr().add(j) as *mut __m256i, h);
            }
        }
        n
    }

    #[target_feature(enable = "avx2,f16c")]
    #[inline]
    fn half8(x: __m256) -> __m128i {
        let h = _mm256_cvtps_ph::<_MM_FROUND_TO_NEAREST_INT>(x);
        let nan = _mm256_castps_si256(_mm256_cmp_ps::<_CMP_UNORD_Q>(x, x));
        let v = _mm256_or_si256(_mm256_and_si256(_mm256_srli_epi32::<16>(_mm256_castps_si256(x)), _mm256_set1_epi32(0x8000)), _mm256_set1_epi32(0x7e00));
        let v16 = _mm_packus_epi32(_mm256_castsi256_si128(v), _mm256_extracti128_si256::<1>(v));
        let m16 = _mm_packs_epi32(_mm256_castsi256_si128(nan), _mm256_extracti128_si256::<1>(nan));
        _mm_blendv_epi8(h, v16, m16)
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use std::arch::aarch64::*;
    use std::arch::asm;

    #[inline(always)]
    pub unsafe fn f32_to_int<const U16: bool>(i: &[f32], o: &mut [u8], a: f32, b: f32) -> usize {
        let n = i.len() / 16 * 16;
        unsafe {
            let (va, vb, hi) = (vdupq_n_f32(a), vdupq_n_f32(b), vdupq_n_f32(2147483648.0));
            let (ip, op) = (i.as_ptr(), o.as_mut_ptr());
            let r = |p: *const f32| {
                let v = vaddq_f32(vmulq_f32(vld1q_f32(p), va), vb);
                vandq_s32(vcvtnq_s32_f32(v), vreinterpretq_s32_u32(vcltq_f32(v, hi)))
            };
            let mut j = 0;
            while j < n {
                let (r0, r1, r2, r3) = (r(ip.add(j)), r(ip.add(j + 4)), r(ip.add(j + 8)), r(ip.add(j + 12)));
                if U16 {
                    let p = op.add(2 * j) as *mut u16;
                    vst1q_u16(p, vcombine_u16(vqmovun_s32(r0), vqmovun_s32(r1)));
                    vst1q_u16(p.add(8), vcombine_u16(vqmovun_s32(r2), vqmovun_s32(r3)));
                } else {
                    let w0 = vcombine_s16(vqmovn_s32(r0), vqmovn_s32(r1));
                    let w1 = vcombine_s16(vqmovn_s32(r2), vqmovn_s32(r3));
                    vst1q_u8(op.add(j), vcombine_u8(vqmovun_s16(w0), vqmovun_s16(w1)));
                }
                j += 16;
            }
            n
        }
    }

    #[inline(always)]
    pub unsafe fn f16_to_f32(i: &[u16], o: &mut [f32]) -> usize {
        let n = i.len() / 8 * 8;
        unsafe {
            for j in (0..n).step_by(8) {
                let h = vld1q_u16(i.as_ptr().add(j));
                let (lo, hi): (float32x4_t, float32x4_t);
                asm!("fcvtl {lo:v}.4s, {h:v}.4h", "fcvtl2 {hi:v}.4s, {h:v}.8h", h = in(vreg) h, lo = out(vreg) lo, hi = out(vreg) hi,
                     options(pure, nomem, nostack));
                vst1q_f32(o.as_mut_ptr().add(j), lo);
                vst1q_f32(o.as_mut_ptr().add(j + 4), hi);
            }
        }
        n
    }

    #[inline(always)]
    pub unsafe fn f32_to_f16(i: &[f32], o: &mut [u16]) -> usize {
        let n = i.len() / 32 * 32;
        unsafe {
            let (sign, qnan) = (vdupq_n_u32(0x8000), vdupq_n_u32(0x7e00));
            for j in (0..n).step_by(32) {
                let mut ok = vdupq_n_u32(u32::MAX);
                for k in (j..j + 32).step_by(8) {
                    let (a, b) = (vld1q_f32(i.as_ptr().add(k)), vld1q_f32(i.as_ptr().add(k + 4)));
                    ok = vandq_u32(ok, vandq_u32(vceqq_f32(a, a), vceqq_f32(b, b)));
                    let h: uint16x8_t;
                    asm!("fcvtn {h:v}.4h, {a:v}.4s", "fcvtn2 {h:v}.8h, {b:v}.4s", a = in(vreg) a, b = in(vreg) b, h = out(vreg) h,
                         options(pure, nomem, nostack));
                    vst1q_u16(o.as_mut_ptr().add(k), h);
                }
                if vminvq_u32(ok) == 0 {
                    for k in (j..j + 32).step_by(8) {
                        let (a, b) = (vld1q_f32(i.as_ptr().add(k)), vld1q_f32(i.as_ptr().add(k + 4)));
                        let nan = |x: float32x4_t| vmvnq_u32(vceqq_f32(x, x));
                        let val = |x: float32x4_t| vorrq_u32(vandq_u32(vshrq_n_u32::<16>(vreinterpretq_u32_f32(x)), sign), qnan);
                        let m = vcombine_u16(vmovn_u32(nan(a)), vmovn_u32(nan(b)));
                        let v = vcombine_u16(vmovn_u32(val(a)), vmovn_u32(val(b)));
                        let p = o.as_mut_ptr().add(k);
                        vst1q_u16(p, vbslq_u16(m, v, vld1q_u16(p)));
                    }
                }
            }
        }
        n
    }
}
