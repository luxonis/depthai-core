// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

pub(crate) struct Gather {
    ofs: Vec<u32>,
    coef: Vec<u32>,
    len: usize,
    #[cfg_attr(not(target_arch = "x86_64"), allow(dead_code))]
    safe: usize,
    #[cfg(target_arch = "aarch64")]
    groups: Vec<neon::Group>,
}

impl Gather {
    pub fn new<const CN: usize>(n_px: usize, len: usize, px: impl Fn(usize) -> u32, cf: impl Fn(usize) -> u32) -> Gather {
        let n = n_px * CN;
        let mut ofs = Vec::with_capacity(n);
        let mut coef = Vec::with_capacity(n);
        for x in 0..n_px {
            let (o, c) = (px(x) * CN as u32, cf(x));
            for k in 0..CN as u32 {
                ofs.push(o + k);
                coef.push(c);
            }
        }
        let safe = if CN == 1 {
            ofs.iter().take_while(|&&o| o as usize + 4 <= len).count()
        } else {
            let px_ok = |x: usize| ofs[x * CN] as usize + CN + 4 <= len && x * CN + 4 <= n;
            (0..n_px).take_while(|&x| px_ok(x)).count()
        };
        #[cfg(target_arch = "aarch64")]
        let groups = neon::groups::<CN>(&ofs, len);
        Gather {
            ofs,
            coef,
            len,
            safe,
            #[cfg(target_arch = "aarch64")]
            groups,
        }
    }

    #[inline(always)]
    pub fn run<const CN: usize, const SHIFT: i32>(&self, s: &[u8], out: &mut [u16]) -> usize {
        assert!(out.len() >= self.ofs.len() && s.len() == self.len);
        prefetch(s);
        #[cfg(target_arch = "x86_64")]
        if crate::simd::level() >= crate::simd::AVX2 {
            return unsafe {
                if CN == 1 {
                    x86::run::<CN, SHIFT>(s, &self.ofs[..self.safe], &self.coef, out)
                } else {
                    CN * x86::run_px::<CN, SHIFT>(s, &self.ofs, &self.coef, self.safe, out)
                }
            };
        }
        #[cfg(target_arch = "aarch64")]
        {
            return unsafe { neon::run::<CN, SHIFT>(s, &self.groups, &self.coef, out) };
        }
        #[allow(unreachable_code)]
        0
    }
}

#[cfg_attr(not(target_arch = "aarch64"), allow(dead_code))]
pub(crate) struct GatherU16 {
    ofs: Vec<u32>,
    alpha: Vec<u32>,
    len: usize,
    #[cfg(target_arch = "aarch64")]
    groups: Vec<neon::Group2>,
}

impl GatherU16 {
    pub fn new(ofs: &[u32], alpha: &[u32], n: usize, len: usize) -> GatherU16 {
        let (ofs, alpha) = (ofs[..n].to_vec(), alpha[..2 * n].to_vec());
        assert!(ofs.iter().all(|&o| (o as usize) + 1 < len));
        #[cfg(target_arch = "aarch64")]
        let groups = neon::groups_u16(&ofs);
        GatherU16 {
            ofs,
            alpha,
            len,
            #[cfg(target_arch = "aarch64")]
            groups,
        }
    }

    #[inline(always)]
    pub fn run(&self, s: &[u16], out: &mut [f32]) -> usize {
        assert!(out.len() >= self.ofs.len() && s.len() == self.len);
        prefetch(s);
        #[cfg(target_arch = "aarch64")]
        {
            return unsafe { neon::run_u16(s, &self.groups, &self.alpha, out) };
        }
        #[allow(unreachable_code)]
        0
    }
}

#[inline(always)]
pub(super) fn prefetch<T>(s: &[T]) {
    let (p, n) = (s.as_ptr() as *const u8, std::mem::size_of_val(s));
    for line in (0..n).step_by(64) {
        unsafe {
            #[cfg(target_arch = "x86_64")]
            std::arch::x86_64::_mm_prefetch::<{ std::arch::x86_64::_MM_HINT_T0 }>(p.add(line) as *const i8);
            #[cfg(target_arch = "aarch64")]
            std::arch::asm!("prfm pldl1keep, [{0}]", in(reg) p.add(line), options(nostack, readonly, preserves_flags));
        }
    }
}

#[cfg(target_arch = "x86_64")]
mod x86 {
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    pub unsafe fn run_px<const CN: usize, const SHIFT: i32>(s: &[u8], ofs: &[u32], coef: &[u32], n_px: usize, out: &mut [u16]) -> usize {
        let p = s.as_ptr();
        let rd = |o: usize| _mm_cvtsi32_si128(unsafe { std::ptr::read_unaligned(p.add(o) as *const i32) });
        for x in 0..n_px {
            unsafe {
                let o = *ofs.get_unchecked(x * CN) as usize;
                let v = _mm_cvtepu8_epi16(_mm_unpacklo_epi8(rd(o), rd(o + CN)));
                let r = _mm_srai_epi32::<SHIFT>(_mm_madd_epi16(v, _mm_set1_epi32(*coef.get_unchecked(x * CN) as i32)));
                _mm_storel_epi64(out.as_mut_ptr().add(x * CN) as *mut __m128i, _mm_packus_epi32(r, r));
            }
        }
        n_px
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn run<const CN: usize, const SHIFT: i32>(s: &[u8], ofs: &[u32], coef: &[u32], out: &mut [u16]) -> usize {
        let m = [0u8, 0x80, CN as u8, 0x80];
        let mut mask = [0u8; 32];
        for (i, b) in mask.iter_mut().enumerate() {
            *b = m[i % 4] + 4 * ((i % 16) / 4) as u8;
        }
        let mask = unsafe { _mm256_loadu_si256(mask.as_ptr() as *const __m256i) };
        let base = s.as_ptr() as *const i32;
        let mut i = 0;
        while i + 16 <= ofs.len() {
            unsafe {
                let one = |k: usize| {
                    let o = _mm256_loadu_si256(ofs.as_ptr().add(i + k) as *const __m256i);
                    let w = _mm256_i32gather_epi32::<1>(base, o);
                    let c = _mm256_loadu_si256(coef.as_ptr().add(i + k) as *const __m256i);
                    _mm256_srai_epi32::<SHIFT>(_mm256_madd_epi16(_mm256_shuffle_epi8(w, mask), c))
                };
                let r = _mm256_packus_epi32(one(0), one(8));
                _mm256_storeu_si256(out.as_mut_ptr().add(i) as *mut __m256i, _mm256_permute4x64_epi64::<0xD8>(r));
            }
            i += 16;
        }
        i
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use std::arch::aarch64::*;

    #[derive(Clone, Copy)]
    pub struct Group {
        base: u32,
        regs: u8,
        idx: [u8; 16],
    }

    pub fn groups<const CN: usize>(ofs: &[u32], len: usize) -> Vec<Group> {
        ofs.chunks_exact(8)
            .map(|g| {
                let (base, last) = (*g.iter().min().unwrap(), g.iter().max().unwrap() + CN as u32);
                let regs = (last - base) as usize / 16 + 1;
                let base = base.min(len.saturating_sub(16 * regs) as u32);
                let ok = regs <= 4 && 16 * regs <= len;
                let mut idx = [0u8; 16];
                for (k, &o) in g.iter().enumerate() {
                    idx[k] = (o - base) as u8;
                    idx[8 + k] = (o + CN as u32 - base) as u8;
                }
                Group { base, regs: if ok { regs as u8 } else { 0 }, idx }
            })
            .collect()
    }

    #[derive(Clone, Copy)]
    pub struct Group2 {
        base: u32,
        regs: u8,
        i0: [u8; 16],
        i1: [u8; 16],
    }

    pub fn groups_u16(ofs: &[u32]) -> Vec<Group2> {
        ofs.chunks_exact(8)
            .map(|g| {
                let (base, last) = (2 * *g.iter().min().unwrap(), 2 * g.iter().max().unwrap() + 3);
                let regs = (last - base) as usize / 16 + 1;
                let (mut i0, mut i1) = ([0u8; 16], [0u8; 16]);
                for (k, &o) in g.iter().enumerate() {
                    let b = (2 * o - base) as u8;
                    (i0[2 * k], i0[2 * k + 1], i1[2 * k], i1[2 * k + 1]) = (b, b + 1, b.wrapping_add(2), b.wrapping_add(3));
                }
                Group2 { base, regs: if regs <= 4 { regs as u8 } else { 0 }, i0, i1 }
            })
            .collect()
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn run_u16(s: &[u16], groups: &[Group2], alpha: &[u32], out: &mut [f32]) -> usize {
        let (p, bytes) = (s.as_ptr() as *const u8, 2 * s.len());
        let mut done = 0;
        for g in groups {
            if g.regs == 0 || g.base as usize + 16 * g.regs as usize > bytes {
                return done;
            }
            unsafe {
                let b = p.add(g.base as usize);
                let (i0, i1) = (vld1q_u8(g.i0.as_ptr()), vld1q_u8(g.i1.as_ptr()));
                let (t0, t1) = match g.regs {
                    1 => {
                        let w = vld1q_u8(b);
                        (vqtbl1q_u8(w, i0), vqtbl1q_u8(w, i1))
                    }
                    2 => {
                        let w = vld1q_u8_x2(b);
                        (vqtbl2q_u8(w, i0), vqtbl2q_u8(w, i1))
                    }
                    3 => {
                        let w = vld1q_u8_x3(b);
                        (vqtbl3q_u8(w, i0), vqtbl3q_u8(w, i1))
                    }
                    _ => {
                        let w = vld1q_u8_x4(b);
                        (vqtbl4q_u8(w, i0), vqtbl4q_u8(w, i1))
                    }
                };
                let (s0, s1) = (vreinterpretq_u16_u8(t0), vreinterpretq_u16_u8(t1));
                let f = |v: uint16x4_t| vcvtq_f32_u32(vmovl_u16(v));
                let a = alpha.as_ptr().add(2 * done) as *const f32;
                let (lo, hi) = (vld2q_f32(a), vld2q_f32(a.add(8)));
                let r0 = vaddq_f32(vmulq_f32(f(vget_low_u16(s0)), lo.0), vmulq_f32(f(vget_low_u16(s1)), lo.1));
                let r1 = vaddq_f32(vmulq_f32(f(vget_high_u16(s0)), hi.0), vmulq_f32(f(vget_high_u16(s1)), hi.1));
                vst1q_f32(out.as_mut_ptr().add(done), r0);
                vst1q_f32(out.as_mut_ptr().add(done + 4), r1);
            }
            done += 8;
        }
        done
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn run<const CN: usize, const SHIFT: i32>(s: &[u8], groups: &[Group], coef: &[u32], out: &mut [u16]) -> usize {
        let p = s.as_ptr();
        let mut done = 0;
        for g in groups {
            unsafe {
                let b = p.add(g.base as usize);
                let i = vld1q_u8(g.idx.as_ptr());
                let t = match g.regs {
                    1 => vqtbl1q_u8(vld1q_u8(b), i),
                    2 => vqtbl2q_u8(vld1q_u8_x2(b), i),
                    3 => vqtbl3q_u8(vld1q_u8_x3(b), i),
                    4 => vqtbl4q_u8(vld1q_u8_x4(b), i),
                    _ => return done,
                };
                let (s0, s1) = (vmovl_u8(vget_low_u8(t)), vmovl_high_u8(t));
                let c = vld2q_u16(coef.as_ptr().add(done) as *const u16);
                let r = if SHIFT == 4 {
                    let (s0, s1, c0, c1) = (vreinterpretq_s16_u16(s0), vreinterpretq_s16_u16(s1), vreinterpretq_s16_u16(c.0), vreinterpretq_s16_u16(c.1));
                    let lo = vmlal_s16(vmull_s16(vget_low_s16(s0), vget_low_s16(c0)), vget_low_s16(s1), vget_low_s16(c1));
                    let hi = vmlal_high_s16(vmull_high_s16(s0, c0), s1, c1);
                    vreinterpretq_u16_s16(vshrn_high_n_s32::<4>(vshrn_n_s32::<4>(lo), hi))
                } else {
                    vmlaq_u16(vmulq_u16(s0, c.0), s1, c.1)
                };
                vst1q_u16(out.as_mut_ptr().add(done), r);
            }
            done += 8;
        }
        done
    }
}
