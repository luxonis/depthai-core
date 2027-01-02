use crate::abi::{byte_span, export, no_overlap, require, values, values_mut, Elem, Error};
use crate::convert::fast;
use crate::num::F16;
use crate::{par, simd};

const BLOCK: usize = 256;
#[cfg(target_arch = "aarch64")]
const NS_PER_ELEM: f64 = 0.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_ELEM: f64 = 0.2;

export! {
    fn dai_tensor_quantize(src: *const u8, src_bytes: u64, src_elem: i32, scale: f32, zero_point: f32, dst: *mut u8, dst_bytes: u64, dst_elem: i32) {
        let elem = |e: i32| u8::try_from(e).ok().and_then(Elem::from_u8).ok_or(Error::Type);
        let (se, de) = (elem(src_elem)?, elem(dst_elem)?);
        if !matches!((se, de), (Elem::U8, Elem::U16) | (Elem::F16 | Elem::F32, Elem::U8 | Elem::U16)) {
            return Err(Error::Type);
        }
        let bytes = |b: u64| usize::try_from(b).map_err(|_| Error::Size);
        let (sb, db) = (bytes(src_bytes)?, bytes(dst_bytes)?);
        no_overlap(&[byte_span(dst as *const u8, db)], &[byte_span(src, sb)])?;
        let (s, d) = (values(src, sb)?, values_mut(dst, db)?);
        let n = d.len() / de.size();
        require(d.len() % de.size() == 0 && n.checked_mul(se.size()) == Some(s.len()))?;
        let out = Out(d.as_mut_ptr());
        let max = if de == Elem::U16 { 65535.0 } else { 255.0 };
        let line = if se == Elem::U8 && n > 0 { affine(scale, zero_point, max) } else { None };
        par::rows(n.div_ceil(BLOCK), 1, n as f64 * NS_PER_ELEM, |r| {
            simd::dispatch_avx512(
                #[inline(always)]
                || {
                    let mut f = [0f32; BLOCK];
                    for b in r {
                        let (lo, hi) = (b * BLOCK, ((b + 1) * BLOCK).min(n));
                        let s = &s[lo * se.size()..hi * se.size()];
                        let o = unsafe { std::slice::from_raw_parts_mut(out.at(lo * de.size()), (hi - lo) * de.size()) };
                        if let Some((c, k)) = line {
                            o.chunks_exact_mut(2).zip(s).for_each(|(o, &v)| o.copy_from_slice(&c.wrapping_add((v as u16).wrapping_mul(k)).to_ne_bytes()));
                        } else {
                            let f = &mut f[..hi - lo];
                            load(se, s, f);
                            store(de, f, o, |v| quantize(v, scale, zero_point, max));
                        }
                    }
                },
            )
        });
        Ok(())
    }
}

fn affine(scale: f32, zero_point: f32, max: f32) -> Option<(u16, u16)> {
    let c = quantize(0.0, scale, zero_point, max);
    let k = quantize(1.0, scale, zero_point, max).wrapping_sub(c);
    let off = simd::dispatch(
        #[inline(always)]
        || (0..256u16).fold(0, |a, v| a | (quantize(v as f32, scale, zero_point, max) ^ c.wrapping_add(v.wrapping_mul(k)))),
    );
    (off == 0).then_some((c, k))
}

struct Out(*mut u8);
unsafe impl Sync for Out {}
impl Out {
    fn at(&self, offset: usize) -> *mut u8 {
        self.0.wrapping_add(offset)
    }
}

#[inline(always)]
fn load(se: Elem, s: &[u8], f: &mut [f32]) {
    match se {
        Elem::U8 => f.iter_mut().zip(s).for_each(|(o, &v)| *o = v as f32),
        Elem::F32 => unsafe { std::ptr::copy_nonoverlapping(s.as_ptr(), f.as_mut_ptr() as *mut u8, std::mem::size_of_val(f)) },
        _ => {
            let mut h = [0u16; BLOCK];
            let h = &mut h[..f.len()];
            unsafe { std::ptr::copy_nonoverlapping(s.as_ptr(), h.as_mut_ptr() as *mut u8, std::mem::size_of_val(h)) };
            let done = fast::f16_to_f32(h, f);
            f[done..].iter_mut().zip(&h[done..]).for_each(|(o, &v)| *o = F16(v).to_f32());
        }
    }
}

#[inline(always)]
fn store(de: Elem, f: &[f32], o: &mut [u8], q: impl Fn(f32) -> u16) {
    if de == Elem::U8 {
        o.iter_mut().zip(f).for_each(|(o, &v)| *o = q(v) as u8);
    } else {
        o.chunks_exact_mut(2).zip(f).for_each(|(o, &v)| o.copy_from_slice(&q(v).to_ne_bytes()));
    }
}

#[inline(always)]
fn quantize(v: f32, scale: f32, zero_point: f32, max: f32) -> u16 {
    let x = v / scale + zero_point;
    let x = if x > 0.0 { x } else { 0.0 };
    round_half_away(if x < max { x } else { max })
}

#[inline(always)]
fn round_half_away(x: f32) -> u16 {
    #[cfg(target_arch = "aarch64")]
    {
        x.round() as i32 as u16
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let t = unsafe { x.to_int_unchecked::<i32>() };
        (t + (x - t as f32 >= 0.5) as i32) as u16
    }
}
