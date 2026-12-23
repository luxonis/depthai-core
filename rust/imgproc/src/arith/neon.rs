#[inline(always)]
pub fn accum_c3_w1(o: &mut [f32], a: &[u8], w: &[u8]) -> usize {
    #[cfg(target_arch = "aarch64")]
    {
        let n = w.len().min(a.len() / 3).min(o.len() / 3) / 16 * 16;
        unsafe { imp::accum_c3_w1(o.as_mut_ptr(), a.as_ptr(), w.as_ptr(), n) };
        n
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let _ = (o, a, w);
        0
    }
}

#[inline(always)]
pub fn copy_px3(o: &mut [u8], i: &[u8], m: &[u8]) -> usize {
    #[cfg(target_arch = "aarch64")]
    {
        let n = m.len().min(i.len() / 3).min(o.len() / 3) / 16 * 16;
        unsafe { imp::copy_px3(o.as_mut_ptr(), i.as_ptr(), m.as_ptr(), n) };
        n
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let _ = (o, i, m);
        0
    }
}

#[cfg(target_arch = "aarch64")]
mod imp {
    use std::arch::aarch64::*;

    #[inline(always)]
    unsafe fn to_f32(p: uint16x8_t) -> (float32x4_t, float32x4_t) {
        unsafe { (vcvtq_f32_u32(vmovl_u16(vget_low_u16(p))), vcvtq_f32_u32(vmovl_high_u16(p))) }
    }

    #[inline(always)]
    pub unsafe fn accum_c3_w1(o: *mut f32, a: *const u8, w: *const u8, n: usize) {
        const SPREAD: [[u8; 16]; 3] = [
            [0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5],
            [5, 5, 6, 6, 6, 7, 7, 7, 8, 8, 8, 9, 9, 9, 10, 10],
            [10, 11, 11, 11, 12, 12, 12, 13, 13, 13, 14, 14, 14, 15, 15, 15],
        ];
        unsafe {
            let t = [vld1q_u8(SPREAD[0].as_ptr()), vld1q_u8(SPREAD[1].as_ptr()), vld1q_u8(SPREAD[2].as_ptr())];
            for x in (0..n).step_by(16) {
                let k = vld1q_u8(w.add(x));
                for (part, &t) in t.iter().enumerate() {
                    let at = 3 * x + 16 * part;
                    let (v, kw) = (vld1q_u8(a.add(at)), vqtbl1q_u8(k, t));
                    let (p0, p1) = to_f32(vmull_u8(vget_low_u8(v), vget_low_u8(kw)));
                    let (p2, p3) = to_f32(vmull_high_u8(v, kw));
                    let d = o.add(at);
                    vst1q_f32(d, vaddq_f32(vld1q_f32(d), p0));
                    vst1q_f32(d.add(4), vaddq_f32(vld1q_f32(d.add(4)), p1));
                    vst1q_f32(d.add(8), vaddq_f32(vld1q_f32(d.add(8)), p2));
                    vst1q_f32(d.add(12), vaddq_f32(vld1q_f32(d.add(12)), p3));
                }
            }
        }
    }

    #[inline(always)]
    pub unsafe fn copy_px3(o: *mut u8, i: *const u8, m: *const u8, n: usize) {
        unsafe {
            for x in (0..n).step_by(16) {
                let k = vtstq_u8(vld1q_u8(m.add(x)), vdupq_n_u8(0xff));
                let (s, d) = (vld3q_u8(i.add(3 * x)), vld3q_u8(o.add(3 * x)));
                vst3q_u8(o.add(3 * x), uint8x16x3_t(vbslq_u8(k, s.0, d.0), vbslq_u8(k, s.1, d.1), vbslq_u8(k, s.2, d.2)));
            }
        }
    }
}
