use crate::abi::{self, dst, export, no_overlap, require, src, DaiImage, Error};
use crate::num::F16;
use crate::plane::{Plane, PlaneMut};

const TABLE: usize = 65536;
const TW: usize = 64;
const TH: usize = 32;

export! {
    fn dai_depth_transpose_half_table(src_img: *const DaiImage, dst_img: *const DaiImage, table: *const u8) {
        let mut d = dst::<u8>(dst_img, 1)?;
        let t: &[u8; TABLE] = abi::table(table)?;
        match src::<u16>(src_img, 1) {
            Ok(s) => tiled(&s, &mut d, t, |i: &[u16], o: &mut [u16]| o.copy_from_slice(i)),
            Err(Error::Type) => tiled(&src::<f32>(src_img, 1)?, &mut d, t, halves),
            Err(e) => Err(e),
        }
    }
}

#[inline(always)]
fn half_bits(v: f32) -> u16 {
    if v.is_nan() {
        let b = v.to_bits();
        return ((b >> 16) & 0x8000) as u16 | 0x7e00 | ((b >> 13) & 0x1ff) as u16;
    }
    F16::from_f32(v).0
}

fn halves(i: &[f32], o: &mut [u16]) {
    let n = i.len().min(o.len());
    #[cfg(target_arch = "aarch64")]
    let done = {
        use std::arch::aarch64::*;
        use std::arch::asm;
        let full = n / 8 * 8;
        unsafe {
            for k in (0..full).step_by(8) {
                let (a, b) = (vld1q_f32(i.as_ptr().add(k)), vld1q_f32(i.as_ptr().add(k + 4)));
                let h: uint16x8_t;
                asm!("fcvtn {h:v}.4h, {a:v}.4s", "fcvtn2 {h:v}.8h, {b:v}.4s", a = in(vreg) a, b = in(vreg) b, h = out(vreg) h, options(pure, nomem, nostack));
                vst1q_u16(o.as_mut_ptr().add(k), h);
            }
        }
        full
    };
    #[cfg(not(target_arch = "aarch64"))]
    let done = 0;
    for (o, i) in o[done..n].iter_mut().zip(&i[done..n]) {
        *o = half_bits(*i);
    }
}

fn tiled<S>(s: &Plane<S>, d: &mut PlaneMut<u8>, t: &[u8; TABLE], load: impl Fn(&[S], &mut [u16])) -> Result<(), Error> {
    require(d.width() == s.height() && d.height() == s.width())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    let (w, h) = (s.width(), s.height());
    let mut tile = [[0u16; TW]; TH];
    for y0 in (0..h).step_by(TH) {
        let th = TH.min(h - y0);
        for x0 in (0..w).step_by(TW) {
            let tw = TW.min(w - x0);
            for (k, t) in tile.iter_mut().enumerate().take(th) {
                load(&s.row(y0 + k)[x0..x0 + tw], &mut t[..tw]);
            }
            for j in 0..tw {
                let col: [u16; TH] = std::array::from_fn(|k| tile[k][j]);
                d.row_mut(x0 + j)[y0..y0 + th].iter_mut().zip(&col[..th]).for_each(|(o, c)| *o = t[*c as usize]);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    #[cfg(target_arch = "x86_64")]
    use super::*;

    #[cfg(target_arch = "x86_64")]
    #[test]
    fn half_equals_the_hardware_conversion() {
        if !std::arch::is_x86_feature_detected!("f16c") {
            return;
        }
        #[target_feature(enable = "f16c")]
        fn hw(v: f32) -> u16 {
            use std::arch::x86_64::*;
            _mm_extract_epi16::<0>(_mm_cvtps_ph::<_MM_FROUND_TO_NEAREST_INT>(_mm_set_ss(v))) as u16
        }
        let mut b = 0u32;
        loop {
            let f = f32::from_bits(b);
            assert_eq!(half_bits(f), unsafe { hw(f) }, "{b:#x}");
            match b.checked_add(4093) {
                Some(n) => b = n,
                None => break,
            }
        }
    }
}
