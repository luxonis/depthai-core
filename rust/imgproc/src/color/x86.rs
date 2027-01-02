// Ported from OpenCV 4.11.0 modules/core/include/opencv2/core/hal/intrin_avx.hpp, license: notices/opencv-derived-LICENSE

use std::arch::x86_64::*;

use crate::simd;

#[target_feature(enable = "avx2")]
#[inline]
pub unsafe fn load3(p: *const u8) -> [__m256i; 3] {
    let (bgr0, bgr1, bgr2) =
        unsafe { (_mm256_loadu_si256(p as *const __m256i), _mm256_loadu_si256(p.add(32) as *const __m256i), _mm256_loadu_si256(p.add(64) as *const __m256i)) };
    let s02_low = _mm256_permute2x128_si256::<0x20>(bgr0, bgr2);
    let s02_high = _mm256_permute2x128_si256::<0x31>(bgr0, bgr2);
    let m0 = _mm256_setr_epi8(0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0);
    let m1 = _mm256_setr_epi8(0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1);
    let b0 = _mm256_blendv_epi8(_mm256_blendv_epi8(s02_low, s02_high, m0), bgr1, m1);
    let g0 = _mm256_blendv_epi8(_mm256_blendv_epi8(s02_high, s02_low, m1), bgr1, m0);
    let r0 = _mm256_blendv_epi8(_mm256_blendv_epi8(bgr1, s02_low, m0), s02_high, m1);
    let sh_b = _mm256_setr_epi8(0, 3, 6, 9, 12, 15, 2, 5, 8, 11, 14, 1, 4, 7, 10, 13, 0, 3, 6, 9, 12, 15, 2, 5, 8, 11, 14, 1, 4, 7, 10, 13);
    let sh_g = _mm256_setr_epi8(1, 4, 7, 10, 13, 0, 3, 6, 9, 12, 15, 2, 5, 8, 11, 14, 1, 4, 7, 10, 13, 0, 3, 6, 9, 12, 15, 2, 5, 8, 11, 14);
    let sh_r = _mm256_setr_epi8(2, 5, 8, 11, 14, 1, 4, 7, 10, 13, 0, 3, 6, 9, 12, 15, 2, 5, 8, 11, 14, 1, 4, 7, 10, 13, 0, 3, 6, 9, 12, 15);
    [_mm256_shuffle_epi8(b0, sh_b), _mm256_shuffle_epi8(g0, sh_g), _mm256_shuffle_epi8(r0, sh_r)]
}

#[target_feature(enable = "avx2")]
#[inline]
pub unsafe fn store3(p: *mut u8, a: __m256i, b: __m256i, c: __m256i) {
    let sh_b = _mm256_setr_epi8(0, 11, 6, 1, 12, 7, 2, 13, 8, 3, 14, 9, 4, 15, 10, 5, 0, 11, 6, 1, 12, 7, 2, 13, 8, 3, 14, 9, 4, 15, 10, 5);
    let sh_g = _mm256_setr_epi8(5, 0, 11, 6, 1, 12, 7, 2, 13, 8, 3, 14, 9, 4, 15, 10, 5, 0, 11, 6, 1, 12, 7, 2, 13, 8, 3, 14, 9, 4, 15, 10);
    let sh_r = _mm256_setr_epi8(10, 5, 0, 11, 6, 1, 12, 7, 2, 13, 8, 3, 14, 9, 4, 15, 10, 5, 0, 11, 6, 1, 12, 7, 2, 13, 8, 3, 14, 9, 4, 15);
    let (b0, g0, r0) = (_mm256_shuffle_epi8(a, sh_b), _mm256_shuffle_epi8(b, sh_g), _mm256_shuffle_epi8(c, sh_r));
    let m0 = _mm256_setr_epi8(0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0);
    let m1 = _mm256_setr_epi8(0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0, 0, -1, 0);
    let p0 = _mm256_blendv_epi8(_mm256_blendv_epi8(b0, g0, m0), r0, m1);
    let p1 = _mm256_blendv_epi8(_mm256_blendv_epi8(g0, r0, m0), b0, m1);
    let p2 = _mm256_blendv_epi8(_mm256_blendv_epi8(r0, b0, m0), g0, m1);
    unsafe {
        _mm256_storeu_si256(p as *mut __m256i, _mm256_permute2x128_si256::<0x20>(p0, p1));
        _mm256_storeu_si256(p.add(32) as *mut __m256i, _mm256_permute2x128_si256::<0x30>(p2, p0));
        _mm256_storeu_si256(p.add(64) as *mut __m256i, _mm256_permute2x128_si256::<0x31>(p1, p2));
    }
}

pub fn swap3(s: &[u8], d: &mut [u8]) -> usize {
    if simd::level() < simd::AVX2 {
        return 0;
    }
    unsafe { swap3_avx2(s, d) }
}

#[target_feature(enable = "avx2")]
fn swap3_avx2(s: &[u8], d: &mut [u8]) -> usize {
    let w = d.len() / 3;
    assert!(s.len() >= 3 * w);
    let n = w / 32 * 32;
    let m00 = _mm256_broadcastsi128_si256(_mm_setr_epi8(2, 1, 0, 5, 4, 3, 8, 7, 6, 11, 10, 9, 14, 13, 12, -1));
    let m01 = _mm256_broadcastsi128_si256(_mm_setr_epi8(-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 1));
    let m10 = _mm256_broadcastsi128_si256(_mm_setr_epi8(-1, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1));
    let m11 = _mm256_broadcastsi128_si256(_mm_setr_epi8(0, -1, 4, 3, 2, 7, 6, 5, 10, 9, 8, 13, 12, 11, -1, 15));
    let m12 = _mm256_broadcastsi128_si256(_mm_setr_epi8(-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 0, -1));
    let m21 = _mm256_broadcastsi128_si256(_mm_setr_epi8(14, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1));
    let m22 = _mm256_broadcastsi128_si256(_mm_setr_epi8(-1, 3, 2, 1, 6, 5, 4, 9, 8, 7, 12, 11, 10, 15, 14, 13));
    for x in (0..n).step_by(32) {
        unsafe {
            let p = s.as_ptr().add(3 * x);
            let q = d.as_mut_ptr().add(3 * x);
            let a = _mm256_loadu_si256(p as *const __m256i);
            let b = _mm256_loadu_si256(p.add(32) as *const __m256i);
            let c = _mm256_loadu_si256(p.add(64) as *const __m256i);
            let v0 = _mm256_permute2x128_si256::<0x30>(a, b);
            let v1 = _mm256_permute2x128_si256::<0x21>(a, c);
            let v2 = _mm256_permute2x128_si256::<0x30>(b, c);
            let o0 = _mm256_or_si256(_mm256_shuffle_epi8(v0, m00), _mm256_shuffle_epi8(v1, m01));
            let o1 = _mm256_or_si256(_mm256_or_si256(_mm256_shuffle_epi8(v0, m10), _mm256_shuffle_epi8(v1, m11)), _mm256_shuffle_epi8(v2, m12));
            let o2 = _mm256_or_si256(_mm256_shuffle_epi8(v1, m21), _mm256_shuffle_epi8(v2, m22));
            _mm256_storeu_si256(q as *mut __m256i, _mm256_permute2x128_si256::<0x20>(o0, o1));
            _mm256_storeu_si256(q.add(32) as *mut __m256i, _mm256_permute2x128_si256::<0x30>(o2, o0));
            _mm256_storeu_si256(q.add(64) as *mut __m256i, _mm256_permute2x128_si256::<0x31>(o1, o2));
        }
    }
    n
}

pub fn gray3(s: &[u8], d: &mut [u8]) -> usize {
    if simd::level() < simd::AVX2 {
        return 0;
    }
    unsafe { gray3_avx2(s, d) }
}

#[target_feature(enable = "avx2")]
fn gray3_avx2(s: &[u8], d: &mut [u8]) -> usize {
    assert!(d.len() >= 3 * s.len());
    let n = s.len() / 32 * 32;
    for x in (0..n).step_by(32) {
        unsafe {
            let g = _mm256_loadu_si256(s.as_ptr().add(x) as *const __m256i);
            store3(d.as_mut_ptr().add(3 * x), g, g, g);
        }
    }
    n
}

#[target_feature(enable = "avx2")]
#[inline]
pub fn gray(r: __m256i, g: __m256i, b: __m256i) -> __m256i {
    use super::yuv2rgb::{BY, GY, RY};
    let z = _mm256_setzero_si256();
    let (kbg, kr) = (_mm256_set1_epi32(((GY << 16) | BY) as i32), _mm256_set1_epi32(((1 << 16) | RY) as i32));
    let delta = _mm256_set1_epi16(1 << 14);
    let half = |r16: __m256i, g16: __m256i, b16: __m256i| {
        let sum = |bg: __m256i, rd: __m256i| _mm256_srli_epi32::<15>(_mm256_add_epi32(_mm256_madd_epi16(bg, kbg), _mm256_madd_epi16(rd, kr)));
        let lo = sum(_mm256_unpacklo_epi16(b16, g16), _mm256_unpacklo_epi16(r16, delta));
        let hi = sum(_mm256_unpackhi_epi16(b16, g16), _mm256_unpackhi_epi16(r16, delta));
        _mm256_packus_epi32(lo, hi)
    };
    let lo = half(_mm256_unpacklo_epi8(r, z), _mm256_unpacklo_epi8(g, z), _mm256_unpacklo_epi8(b, z));
    let hi = half(_mm256_unpackhi_epi8(r, z), _mm256_unpackhi_epi8(g, z), _mm256_unpackhi_epi8(b, z));
    _mm256_packus_epi16(lo, hi)
}
