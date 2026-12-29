use crate::abi::{byte_span, export, no_overlap, optional, require, src, values_mut, DaiImage, Error};
use crate::plane::Plane;
#[cfg(target_arch = "x86_64")]
use crate::simd;

const LANES: usize = 8;

struct Cloud {
    scale: f32,
    min: u32,
    max: u32,
    e: [f32; 12],
}

impl Cloud {
    #[inline(always)]
    fn z(&self, d: [u8; 2]) -> f32 {
        let raw = u16::from_ne_bytes(d) as u32;
        (if raw < self.min || raw > self.max { 0 } else { raw }) as f32 * self.scale
    }

    #[inline(always)]
    fn point<const C: usize, const T: bool>(&self, z: f32, r: &[f32], c: &[u8], o: &mut [f32]) {
        let e = &self.e;
        let (x, y) = (r[0] * z, r[1] * z);
        let (x, y, tz) =
            if T { (e[0] * x + e[1] * y + e[2] * z + e[3], e[4] * x + e[5] * y + e[6] * z + e[7], e[8] * x + e[9] * y + e[10] * z + e[11]) } else { (x, y, z) };
        (o[0], o[1], o[2]) = if z > 0.0 { (x, y, tz) } else { (0.0, 0.0, z) };
        if C == 4 {
            o[3] = f32::from_ne_bytes([c[0], c[1], c[2], 255]);
        }
    }

    fn row<const C: usize, const T: bool, const ORG: bool>(&self, depth: &[u8], rays: &[f32], shared_y: Option<f32>, color: &[u8], out: &mut [f32]) -> usize {
        #[cfg(target_arch = "x86_64")]
        let (done, mut n) = if simd::level() < simd::AVX2 {
            (0, 0)
        } else {
            match shared_y {
                Some(y) if !ORG && self.scale >= f32::MIN_POSITIVE => unsafe { x86::valid_points::<C, T>(self, depth, rays, y, color, out) },
                _ => unsafe { x86::blocks::<C, T, ORG>(self, depth, rays, shared_y, color, out) }, // With a ray per pixel this is faster
            }
        };
        #[cfg(target_arch = "aarch64")]
        let (done, mut n) = unsafe {
            if ORG {
                neon::organized::<C, T>(self, depth, rays, shared_y, color, out)
            } else if self.scale >= f32::MIN_POSITIVE {
                neon::valid_points::<C, T>(self, depth, rays, shared_y, color, out)
            } else {
                (0, 0)
            }
        };
        #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
        let (done, mut n) = (0, 0);
        for (i, d) in depth.as_chunks::<2>().0.iter().enumerate().skip(done) {
            let z = self.z(*d);
            if ORG || z > 0.0 {
                self.point::<C, T>(
                    z,
                    &[rays[3 * i], shared_y.unwrap_or(rays[3 * i + 1])],
                    if C == 4 { &color[3 * i..] } else { color },
                    &mut out[C * n..][..C],
                );
                n += 1;
            }
        }
        n
    }

    fn rows<const C: usize, const T: bool, const ORG: bool>(
        &self,
        depth: Plane<u8>,
        rays: Plane<f32>,
        rays_repeat: bool,
        color: Option<Plane<u8>>,
        out: &mut [f32],
    ) -> usize {
        let w = rays.width();
        let mut n = 0;
        for y in 0..rays.height() {
            let c = color.as_ref().map_or(&[][..], |c| &c.row(y)[..3 * w]);
            let own = &rays.row(y)[..3 * w];
            let (r, shared_y) = if rays_repeat { (&rays.row(0)[..3 * w], Some(own[1])) } else { (own, None) };
            n += self.row::<C, T, ORG>(&depth.row(y)[..2 * w], r, shared_y, c, &mut out[C * n..]);
        }
        n
    }
}

#[cfg(target_arch = "x86_64")]
mod x86 {
    use super::{Cloud, LANES};
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    pub unsafe fn blocks<const C: usize, const T: bool, const ORG: bool>(
        cloud: &Cloud,
        depth: &[u8],
        rays: &[f32],
        shared_y: Option<f32>,
        color: &[u8],
        out: &mut [f32],
    ) -> (usize, usize) {
        let blocks = depth.len() / (2 * LANES);
        let e = &cloud.e;
        let idx = |a: [i32; 8]| _mm256_setr_epi32(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]);
        let scale = |v: __m256, f: f32| _mm256_mul_ps(_mm256_set1_ps(f), v);
        let (min, max) = (_mm256_set1_epi32(cloud.min as i32), _mm256_set1_epi32(cloud.max as i32));
        let mut n = 0;
        for b in 0..blocks {
            let (d, r) = (&depth[2 * LANES * b..][..2 * LANES], &rays[3 * LANES * b..][..3 * LANES]);
            let raw = _mm256_cvtepu16_epi32(unsafe { _mm_loadu_si128(d.as_ptr().cast()) });
            let keep = _mm256_and_si256(_mm256_cmpeq_epi32(_mm256_max_epu32(raw, min), raw), _mm256_cmpeq_epi32(_mm256_min_epu32(raw, max), raw));
            let z = _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_and_si256(raw, keep)), _mm256_set1_ps(cloud.scale));
            let [r0, r1, r2] = [0, 8, 16].map(|k| unsafe { _mm256_loadu_ps(r.as_ptr().add(k)) });
            let x = _mm256_mul_ps(_mm256_permutevar8x32_ps(_mm256_blend_ps::<0x24>(_mm256_blend_ps::<0x92>(r0, r1), r2), idx([0, 3, 6, 1, 4, 7, 2, 5])), z);
            let ray_y = _mm256_permutevar8x32_ps(_mm256_blend_ps::<0x49>(_mm256_blend_ps::<0x24>(r0, r1), r2), idx([1, 4, 7, 2, 5, 0, 3, 6]));
            let y = _mm256_mul_ps(if let Some(y) = shared_y { _mm256_set1_ps(y) } else { ray_y }, z);
            let row = |k: usize| _mm256_add_ps(_mm256_add_ps(_mm256_add_ps(scale(x, e[k]), scale(y, e[k + 1])), scale(z, e[k + 2])), _mm256_set1_ps(e[k + 3]));
            let (x, y, tz) = if T { (row(0), row(4), row(8)) } else { (x, y, z) };
            let (valid, zero) = (_mm256_cmp_ps::<_CMP_GT_OQ>(z, _mm256_setzero_ps()), _mm256_setzero_ps());
            let (x, y, z) = (_mm256_blendv_ps(zero, x, valid), _mm256_blendv_ps(zero, y, valid), _mm256_blendv_ps(z, tz, valid));
            let mut p = [0f32; 4 * LANES];
            let o = if ORG { &mut out[C * LANES * b..][..C * LANES] } else { &mut p[..C * LANES] };
            if C == 4 {
                let c = &color[3 * LANES * b..][..3 * LANES];
                let rgba = |v: __m128i, a: [i8; 4]| {
                    let s =
                        _mm_setr_epi8(a[0], a[0] + 1, a[0] + 2, -1, a[1], a[1] + 1, a[1] + 2, -1, a[2], a[2] + 1, a[2] + 2, -1, a[3], a[3] + 1, a[3] + 2, -1);
                    _mm_or_si128(_mm_shuffle_epi8(v, s), _mm_set1_epi32(-0x0100_0000))
                };
                let lo = rgba(unsafe { _mm_loadu_si128(c.as_ptr().cast()) }, [0, 3, 6, 9]);
                let hi = rgba(unsafe { _mm_loadu_si128(c.as_ptr().add(8).cast()) }, [4, 7, 10, 13]);
                let w = _mm256_castsi256_ps(_mm256_set_m128i(hi, lo));
                let pd = |v: __m256| _mm256_castps_pd(v);
                let (a, b, c, d) = (pd(_mm256_unpacklo_ps(x, y)), pd(_mm256_unpackhi_ps(x, y)), pd(_mm256_unpacklo_ps(z, w)), pd(_mm256_unpackhi_ps(z, w)));
                let ps = |v: __m256d| _mm256_castpd_ps(v);
                let (p0, p1, p2, p3) = (ps(_mm256_unpacklo_pd(a, c)), ps(_mm256_unpackhi_pd(a, c)), ps(_mm256_unpacklo_pd(b, d)), ps(_mm256_unpackhi_pd(b, d)));
                let v = [
                    _mm256_permute2f128_ps::<0x20>(p0, p1),
                    _mm256_permute2f128_ps::<0x20>(p2, p3),
                    _mm256_permute2f128_ps::<0x31>(p0, p1),
                    _mm256_permute2f128_ps::<0x31>(p2, p3),
                ];
                for (k, v) in v.into_iter().enumerate() {
                    unsafe { _mm256_storeu_ps(o.as_mut_ptr().add(8 * k), v) };
                }
            } else {
                let xt = _mm256_permutevar8x32_ps(x, idx([0, 3, 6, 1, 4, 7, 2, 5]));
                let yt = _mm256_permutevar8x32_ps(y, idx([5, 0, 3, 6, 1, 4, 7, 2]));
                let zt = _mm256_permutevar8x32_ps(z, idx([2, 5, 0, 3, 6, 1, 4, 7]));
                let v = [
                    _mm256_blend_ps::<0x24>(_mm256_blend_ps::<0x92>(xt, yt), zt),
                    _mm256_blend_ps::<0x92>(_mm256_blend_ps::<0x24>(zt, yt), xt),
                    _mm256_blend_ps::<0x92>(_mm256_blend_ps::<0x24>(yt, xt), zt),
                ];
                for (k, v) in v.into_iter().enumerate() {
                    unsafe { _mm256_storeu_ps(o.as_mut_ptr().add(8 * k), v) };
                }
            }
            if ORG {
                n += LANES;
                continue;
            }
            let (bits, o) = (_mm256_movemask_ps(valid) as u32, &mut out[C * n..][..C * LANES]);
            let mut k = 0;
            for i in 0..LANES {
                o[C * (k % LANES)..][..C].copy_from_slice(&p[C * i..][..C]);
                k += (bits >> i & 1) as usize;
            }
            n += k;
        }
        (LANES * blocks, n)
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn valid_points<const C: usize, const T: bool>(
        cloud: &Cloud,
        depth: &[u8],
        rays: &[f32],
        row_y: f32,
        color: &[u8],
        out: &mut [f32],
    ) -> (usize, usize) {
        if cloud.min > u16::MAX as u32 {
            return (depth.len() / 2, 0);
        }
        let (blocks, e) = (depth.len() / (2 * LANES), &cloud.e);
        let (low, high) = (_mm_set1_epi16(cloud.min.max(1) as u16 as i16), _mm_set1_epi16(cloud.max.min(u16::MAX as u32) as u16 as i16));
        let (scale, row_y) = (_mm256_set1_ps(cloud.scale), _mm256_set1_ps(row_y));
        let every_x = _mm256_setr_epi32(0, 3, 6, 1, 4, 7, 2, 5);
        assert!(rays.len() >= 3 * LANES * blocks && (C == 3 || color.len() >= 3 * LANES * blocks));
        let mut n = 0;
        for b in 0..blocks {
            // Each store writes 4 floats: without room for them the caller does the last points one by one
            if C * (n + LANES) + 1 > out.len() + C - 3 {
                return (LANES * b, n);
            }
            let d = unsafe { _mm_loadu_si128(depth.as_ptr().add(2 * LANES * b).cast()) };
            let keep = _mm_and_si128(_mm_cmpeq_epi16(_mm_max_epu16(d, low), d), _mm_cmpeq_epi16(_mm_min_epu16(d, high), d));
            let bits = _mm_movemask_epi8(_mm_packs_epi16(keep, _mm_setzero_si128())) as usize;
            if bits == 0 {
                continue;
            }
            let [r0, r1, r2] = [0, 8, 16].map(|k| unsafe { _mm256_loadu_ps(rays.as_ptr().add(3 * LANES * b + k)) });
            let z = _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_cvtepu16_epi32(d)), scale);
            let x = _mm256_mul_ps(_mm256_permutevar8x32_ps(_mm256_blend_ps::<0x24>(_mm256_blend_ps::<0x92>(r0, r1), r2), every_x), z);
            let y = _mm256_mul_ps(row_y, z);
            let part = |v: __m256, k: usize| _mm256_mul_ps(_mm256_set1_ps(e[k]), v);
            let row = |k: usize| _mm256_add_ps(_mm256_add_ps(_mm256_add_ps(part(x, k), part(y, k + 1)), part(z, k + 2)), _mm256_set1_ps(e[k + 3]));
            let (x, y, z) = if T { (row(0), row(4), row(8)) } else { (x, y, z) };
            let w = if C == 4 {
                let rgba = |at: usize, s: __m128i| {
                    _mm_or_si128(_mm_shuffle_epi8(unsafe { _mm_loadu_si128(color.as_ptr().add(3 * LANES * b + at).cast()) }, s), _mm_set1_epi32(-0x0100_0000))
                };
                let lo = rgba(0, _mm_setr_epi8(0, 1, 2, -1, 3, 4, 5, -1, 6, 7, 8, -1, 9, 10, 11, -1));
                let hi = rgba(8, _mm_setr_epi8(4, 5, 6, -1, 7, 8, 9, -1, 10, 11, 12, -1, 13, 14, 15, -1));
                _mm256_castsi256_ps(_mm256_set_m128i(hi, lo))
            } else {
                z
            };
            let (xy0, xy1, zw0, zw1) = (_mm256_unpacklo_ps(x, y), _mm256_unpackhi_ps(x, y), _mm256_unpacklo_ps(z, w), _mm256_unpackhi_ps(z, w));
            let p = [
                _mm256_shuffle_ps::<0x44>(xy0, zw0),
                _mm256_shuffle_ps::<0xEE>(xy0, zw0),
                _mm256_shuffle_ps::<0x44>(xy1, zw1),
                _mm256_shuffle_ps::<0xEE>(xy1, zw1),
            ];
            let dst = out.as_mut_ptr();
            for (k, p) in p.into_iter().enumerate() {
                unsafe { _mm_storeu_ps(dst.add(C * n), _mm256_castps256_ps128(p)) };
                n += bits >> k & 1;
            }
            for (k, p) in p.into_iter().enumerate() {
                unsafe { _mm_storeu_ps(dst.add(C * n), _mm256_extractf128_ps::<1>(p)) };
                n += bits >> (k + 4) & 1;
            }
        }
        (LANES * blocks, n)
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::{Cloud, LANES};
    use std::arch::aarch64::*;

    #[target_feature(enable = "neon")]
    pub unsafe fn organized<const C: usize, const T: bool>(
        cloud: &Cloud,
        depth: &[u8],
        rays: &[f32],
        shared_y: Option<f32>,
        color: &[u8],
        out: &mut [f32],
    ) -> (usize, usize) {
        let blocks = depth.len() / (2 * LANES);
        let (e, zero) = (&cloud.e, vdupq_n_f32(0.0));
        for b in 0..blocks {
            let (d, r) = (&depth[2 * LANES * b..][..2 * LANES], &rays[3 * LANES * b..][..3 * LANES]);
            let raw = unsafe { d.as_ptr().cast::<uint16x8_t>().read_unaligned() };
            let rgb =
                if C == 4 { unsafe { vld3_u8(color[3 * LANES * b..][..3 * LANES].as_ptr()) } } else { uint8x8x3_t(vdup_n_u8(0), vdup_n_u8(0), vdup_n_u8(0)) };
            let o = &mut out[C * LANES * b..][..C * LANES];
            for h in 0..LANES / 4 {
                let half = |v: uint16x8_t| vmovl_u16(if h == 0 { vget_low_u16(v) } else { vget_high_u16(v) });
                let raw = half(raw);
                let keep = vandq_u32(vcgeq_u32(raw, vdupq_n_u32(cloud.min)), vcleq_u32(raw, vdupq_n_u32(cloud.max)));
                let z = vmulq_n_f32(vcvtq_f32_u32(vandq_u32(raw, keep)), cloud.scale);
                let ray = unsafe { vld3q_f32(r[12 * h..][..12].as_ptr()) };
                let (x, y) = (vmulq_f32(ray.0, z), vmulq_f32(shared_y.map_or(ray.1, |y| vdupq_n_f32(y)), z));
                let row =
                    |k: usize| vaddq_f32(vaddq_f32(vaddq_f32(vmulq_n_f32(x, e[k]), vmulq_n_f32(y, e[k + 1])), vmulq_n_f32(z, e[k + 2])), vdupq_n_f32(e[k + 3]));
                let (x, y, tz) = if T { (row(0), row(4), row(8)) } else { (x, y, z) };
                let valid = vcgtq_f32(z, zero);
                let (r, g, b) = (half(vmovl_u8(rgb.0)), half(vmovl_u8(rgb.1)), half(vmovl_u8(rgb.2)));
                let w = vreinterpretq_f32_u32(vorrq_u32(vorrq_u32(r, vshlq_n_u32::<8>(g)), vorrq_u32(vshlq_n_u32::<16>(b), vdupq_n_u32(0xff00_0000))));
                let p = float32x4x4_t(vbslq_f32(valid, x, zero), vbslq_f32(valid, y, zero), vbslq_f32(valid, tz, z), w);
                let dst = o[C * 4 * h..][..C * 4].as_mut_ptr();
                if C == 4 {
                    unsafe { vst4q_f32(dst, p) };
                } else {
                    unsafe { vst3q_f32(dst, float32x4x3_t(p.0, p.1, p.2)) };
                }
            }
        }
        (LANES * blocks, LANES * blocks)
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn valid_points<const C: usize, const T: bool>(
        cloud: &Cloud,
        depth: &[u8],
        rays: &[f32],
        shared_y: Option<f32>,
        color: &[u8],
        out: &mut [f32],
    ) -> (usize, usize) {
        if cloud.min > u16::MAX as u32 {
            return (depth.len() / 2, 0);
        }
        let (blocks, e) = (depth.len() / (2 * LANES), &cloud.e);
        let (low, high) = (vdupq_n_u16(cloud.min.max(1) as u16), vdupq_n_u16(cloud.max.min(u16::MAX as u32) as u16));
        let row_y = vdupq_n_f32(shared_y.unwrap_or(0.0));
        let (e0, e1, e2) = unsafe { (vld1q_f32(e.as_ptr()), vld1q_f32(e.as_ptr().add(4)), vld1q_f32(e.as_ptr().add(8))) };
        let (s0, s1, s2) = (vdupq_n_f32(e[3]), vdupq_n_f32(e[7]), vdupq_n_f32(e[11]));
        assert!(rays.len() >= 3 * LANES * blocks && (C == 3 || color.len() >= 3 * LANES * blocks));
        let mut n = 0;
        for b in 0..blocks {
            // Each store writes 4 floats: without room for them the caller does the last points one by one
            if C * (n + LANES) + 1 > out.len() + C - 3 {
                return (LANES * b, n);
            }
            let d = unsafe { vreinterpretq_u16_u8(vld1q_u8(depth.as_ptr().add(2 * LANES * b))) };
            let keep = vandq_u16(vcgeq_u16(d, low), vcleq_u16(d, high));
            let bits = vget_lane_u64::<0>(vreinterpret_u64_u8(vand_u8(vmovn_u16(keep), vdup_n_u8(1))));
            if bits == 0 {
                continue;
            }
            let rgb = if C == 4 { unsafe { vld3_u8(color.as_ptr().add(3 * LANES * b)) } } else { uint8x8x3_t(vdup_n_u8(0), vdup_n_u8(0), vdup_n_u8(0)) };
            let rgba = vzipq_u16(
                vreinterpretq_u16_u8(vcombine_u8(vzip1_u8(rgb.0, rgb.1), vzip2_u8(rgb.0, rgb.1))),
                vreinterpretq_u16_u8(vcombine_u8(vzip1_u8(rgb.2, vdup_n_u8(255)), vzip2_u8(rgb.2, vdup_n_u8(255)))),
            );
            for h in 0..2 {
                let ray = unsafe { vld3q_f32(rays.as_ptr().add(3 * LANES * b + 12 * h)) };
                let z = vmulq_n_f32(vcvtq_f32_u32(vmovl_u16(if h == 0 { vget_low_u16(d) } else { vget_high_u16(d) })), cloud.scale);
                let (x, y) = (vmulq_f32(ray.0, z), vmulq_f32(if shared_y.is_some() { row_y } else { ray.1 }, z));
                let (x, y, z) = if T {
                    let row = |e: float32x4_t, shift: float32x4_t| {
                        vaddq_f32(vaddq_f32(vaddq_f32(vmulq_laneq_f32::<0>(x, e), vmulq_laneq_f32::<1>(y, e)), vmulq_laneq_f32::<2>(z, e)), shift)
                    };
                    (row(e0, s0), row(e1, s1), row(e2, s2))
                } else {
                    (x, y, z)
                };
                let w = if C == 4 { vreinterpretq_f32_u16(if h == 0 { rgba.0 } else { rgba.1 }) } else { y };
                let (xz0, xz1, yw0, yw1) = (vzip1q_f32(x, z), vzip2q_f32(x, z), vzip1q_f32(y, w), vzip2q_f32(y, w));
                let bits = (bits >> (32 * h)) as usize;
                unsafe {
                    let dst = out.as_mut_ptr();
                    vst1q_f32(dst.add(C * n), vzip1q_f32(xz0, yw0));
                    n += bits & 1;
                    vst1q_f32(dst.add(C * n), vzip2q_f32(xz0, yw0));
                    n += bits >> 8 & 1;
                    vst1q_f32(dst.add(C * n), vzip1q_f32(xz1, yw1));
                    n += bits >> 16 & 1;
                    vst1q_f32(dst.add(C * n), vzip2q_f32(xz1, yw1));
                    n += bits >> 24 & 1;
                }
            }
        }
        (LANES * blocks, n)
    }
}

export! {
    fn dai_points_cloud(depth: *const DaiImage, rays: *const DaiImage, color: *const DaiImage, transform: *const f32, scale: f32, min_depth: u32, max_depth: u32, organized: i32, rays_repeat: i32, points: *mut f32, count: *mut u64) {
        let (d, r) = (src::<u8>(depth, 1)?, src::<f32>(rays, 3)?);
        require(d.width() == 2 * r.width() && d.height() == r.height())?;
        let col = if color.is_null() { None } else { Some(src::<u8>(color, 3)?) };
        require(col.as_ref().is_none_or(|c| c.width() == r.width() && c.height() == r.height()))?;
        let channels = if col.is_some() { 4 } else { 3 };
        let len = (r.width() * r.height()).checked_mul(channels).ok_or(Error::Size)?;
        let inputs = [d.byte_range(), r.byte_range(), col.as_ref().map_or((std::ptr::null(), std::ptr::null()), |c| c.byte_range()), byte_span(transform, if transform.is_null() { 0 } else { 12 })];
        no_overlap(&[byte_span(points, len), byte_span(count, 1)], &inputs)?;
        let (out, count) = (values_mut(points, len)?, values_mut(count, 1)?);
        let transform = optional::<f32, 12>(transform)?;
        let cloud = Cloud { scale, min: min_depth, max: max_depth, e: transform.unwrap_or_default() };
        let n = match (col.is_some(), transform.is_some(), organized != 0) {
            (true, true, true) => cloud.rows::<4, true, true>(d, r, rays_repeat != 0, col, out),
            (true, true, false) => cloud.rows::<4, true, false>(d, r, rays_repeat != 0, col, out),
            (true, false, true) => cloud.rows::<4, false, true>(d, r, rays_repeat != 0, col, out),
            (true, false, false) => cloud.rows::<4, false, false>(d, r, rays_repeat != 0, col, out),
            (false, true, true) => cloud.rows::<3, true, true>(d, r, rays_repeat != 0, col, out),
            (false, true, false) => cloud.rows::<3, true, false>(d, r, rays_repeat != 0, col, out),
            (false, false, true) => cloud.rows::<3, false, true>(d, r, rays_repeat != 0, col, out),
            (false, false, false) => cloud.rows::<3, false, false>(d, r, rays_repeat != 0, col, out),
        };
        count[0] = n as u64;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::abi::Elem;

    fn image<T>(data: &[T], width: usize, height: usize, elem: Elem, channels: usize) -> DaiImage {
        let stride = (width * channels * std::mem::size_of::<T>()) as i64;
        DaiImage {
            data: data.as_ptr() as *mut u8,
            stride,
            width: width as i32,
            height: height as i32,
            elem: elem as u8,
            channels: channels as u8,
            reserved: [0; 6],
        }
    }

    #[test]
    fn blocks_give_the_bits_of_the_point_by_point_formula() {
        let _g = crate::simd::TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        for cap in [crate::simd::BASE, crate::simd::AVX512] {
            crate::simd::set_cap(cap);
            same_bits();
        }
    }

    fn same_bits() {
        let mut seed = 7u64;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            seed
        };
        let e = [0.99, 0.1, 0.01, 0.1, -0.1, 0.99, 0.0, -7.5, 0.0, -0.01, 1.0, 0.1];
        for ((w, h, valid), repeat) in
            [(1, 1, 50), (7, 3, 90), (8, 2, 100), (64, 2, 10), (129, 3, 50), (200, 2, 3), (73, 5, 25)].into_iter().flat_map(|s| [(s, false), (s, true)])
        {
            let mut depth = vec![0u8; 2 * w * h + 1];
            for p in depth[1..].chunks_exact_mut(2) {
                let v = if next() % 100 >= valid { 0 } else { [0, 1, 65535, 1 + next() % 9000][(next() % 4) as usize] as u16 };
                p.copy_from_slice(&v.to_ne_bytes());
            }
            let mut rays: Vec<f32> =
                (0..3 * w * h).map(|i| if i % 3 == 2 || next() % 50 == 0 { f32::NAN } else { (next() % 2001) as f32 / 1000.0 - 1.0 }).collect();
            if repeat {
                for i in 0..w * h {
                    (rays[3 * i], rays[3 * i + 1]) = (rays[3 * (i % w)], rays[3 * (i / w * w) + 1]);
                }
            }
            let color: Vec<u8> = (0..3 * w * h).map(|_| next() as u8).collect();
            for (scale, min, max) in [(0.001, 0, 65535), (-1.0, 0, 65535), (f32::NAN, 0, 65535), (1.0, 300, 5000)] {
                for (with_color, transform, organized) in (0..8).map(|k| (k & 1 != 0, k & 2 != 0, k & 4 != 0)) {
                    let channels = if with_color { 4 } else { 3 };
                    let cloud = Cloud { scale, min, max, e: if transform { e } else { [0.0; 12] } };
                    let mut expected = Vec::new();
                    for i in 0..w * h {
                        let z = cloud.z([depth[1 + 2 * i], depth[2 + 2 * i]]);
                        if organized || z > 0.0 {
                            let mut p = [0f32; 4];
                            if transform {
                                cloud.point::<4, true>(z, &rays[3 * i..], &color[3 * i..], &mut p);
                            } else {
                                cloud.point::<4, false>(z, &rays[3 * i..], &color[3 * i..], &mut p);
                            }
                            expected.extend_from_slice(&p[..channels]);
                        }
                    }
                    let (d, r, c) = (image(&depth[1..], 2 * w, h, Elem::U8, 1), image(&rays, w, h, Elem::F32, 3), image(&color, w, h, Elem::U8, 3));
                    let mut out = vec![-1f32; channels * w * h];
                    let mut count = 0u64;
                    let status = unsafe {
                        dai_points_cloud(
                            &d,
                            &r,
                            if with_color { &c } else { std::ptr::null() },
                            if transform { e.as_ptr() } else { std::ptr::null() },
                            scale,
                            min,
                            max,
                            organized as i32,
                            repeat as i32,
                            out.as_mut_ptr(),
                            &mut count,
                        )
                    };
                    assert_eq!(status, 0);
                    let got: Vec<u32> = out[..channels * count as usize].iter().map(|v| v.to_bits()).collect();
                    assert_eq!(
                        got,
                        expected.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                        "{w}x{h} repeat {repeat} scale {scale} color {with_color} transform {transform} organized {organized}"
                    );
                }
            }
        }
    }

    #[test]
    fn outputs_that_overlap_an_input_or_each_other_are_refused() {
        let (depth, rays) = (vec![0u8; 8], vec![0f32; 12]);
        let (d, r) = (image(&depth, 8, 1, Elem::U8, 1), image(&rays, 4, 1, Elem::F32, 3));
        let mut out = vec![0f32; 16];
        let count = out.as_mut_ptr() as *mut u64;
        let status = unsafe { dai_points_cloud(&d, &r, std::ptr::null(), std::ptr::null(), 1.0, 0, 65535, 1, 0, out.as_mut_ptr(), count) };
        assert_eq!(status, Error::Overlap as i32);
        let status = unsafe {
            dai_points_cloud(&d, &r, std::ptr::null(), out.as_ptr(), 1.0, 0, 65535, 1, 0, out.as_mut_ptr().add(2), out.as_mut_ptr().add(14) as *mut u64)
        };
        assert_eq!(status, Error::Overlap as i32);
    }
}
