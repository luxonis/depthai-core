use crate::abi::{byte_span, export, no_overlap, require, values, values_mut, Error};
use crate::color::chmove::fast;
use crate::num::order_toggle;
use crate::{par, simd};
use std::sync::Mutex;

const BLOCK: usize = 1024;
#[cfg(target_arch = "aarch64")]
const NS_PER_ELEM: f64 = 0.6;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_ELEM: f64 = 0.25;
const NS_PER_ELEM_RANGE: f64 = 0.05;

export! {
    fn dai_tensor_to_image(src: *const f32, src_len: u64, dst: *mut u8, dst_len: u64, channels: i32, hwc: i32, planar: i32, swap_rb: i32) {
        let c = match channels {
            1 | 3 => channels as usize,
            _ => return Err(Error::Arg),
        };
        let len = |n: u64| usize::try_from(n).map_err(|_| Error::Size);
        let (sn, dn) = (len(src_len)?, len(dst_len)?);
        no_overlap(&[byte_span(dst as *const u8, dn)], &[byte_span(src, sn)])?;
        let (s, d) = (values(src, sn)?, values_mut(dst, dn)?);
        require(s.len() == d.len() && d.len() % c == 0)?;
        let (pixels, hwc, planar, swap) = (d.len() / c, hwc != 0, planar != 0, swap_rb != 0);
        let (min, max) = min_max(s);
        let range = if max != min { max - min } else { 1.0 };
        let out = Out(d.as_mut_ptr());
        let from = |k: usize| if swap { 2 - k } else { k };
        par::rows(pixels.div_ceil(BLOCK), 1, d.len() as f64 * NS_PER_ELEM, |r| {
            simd::dispatch_avx512(
                #[inline(always)]
                || {
                    let mut t = [0u8; 3 * BLOCK];
                    for b in r {
                        let (lo, m) = (b * BLOCK, BLOCK.min(pixels - b * BLOCK));
                        let at = |off: usize, n: usize| unsafe { std::slice::from_raw_parts_mut(out.at(off), n) };
                        let plane = |k: usize| &s[k * pixels + lo..k * pixels + lo + m];
                        if c == 1 || (hwc && !planar && !swap) {
                            normalize(&s[lo * c..(lo + m) * c], at(lo * c, m * c), min, range);
                        } else if !hwc && planar {
                            for k in 0..3 {
                                normalize(plane(from(k)), at(k * pixels + lo, m), min, range);
                            }
                        } else if hwc {
                            let t = &mut t[..3 * m];
                            normalize(&s[lo * 3..(lo + m) * 3], t, min, range);
                            if planar {
                                let [a, g, z]: [&mut [u8]; 3] = std::array::from_fn(|j| at(from(j) * pixels + lo, m));
                                let done = fast::split3(t, [&mut *a, &mut *g, &mut *z]);
                                for (((p, a), g), z) in t[3 * done..].chunks_exact(3).zip(&mut a[done..]).zip(&mut g[done..]).zip(&mut z[done..]) {
                                    (*a, *g, *z) = (p[0], p[1], p[2]);
                                }
                            } else {
                                let o = at(lo * 3, 3 * m);
                                let done = fast::swap3(t, o);
                                for (q, p) in o[3 * done..].chunks_exact_mut(3).zip(t[3 * done..].chunks_exact(3)) {
                                    (q[0], q[1], q[2]) = (p[2], p[1], p[0]);
                                }
                            }
                        } else {
                            for k in 0..3 {
                                normalize(plane(k), &mut t[k * m..(k + 1) * m], min, range);
                            }
                            let p = |k: usize| &t[from(k) * m..(from(k) + 1) * m];
                            for (((q, a), g), z) in at(lo * 3, 3 * m).chunks_exact_mut(3).zip(p(0)).zip(p(1)).zip(p(2)) {
                                (q[0], q[1], q[2]) = (*a, *g, *z);
                            }
                        }
                    }
                },
            )
        });
        Ok(())
    }
}

struct Out(*mut u8);
unsafe impl Sync for Out {}
impl Out {
    fn at(&self, offset: usize) -> *mut u8 {
        self.0.wrapping_add(offset)
    }
}

fn min_max(s: &[f32]) -> (f32, f32) {
    const CHUNK: usize = 16 * BLOCK;
    let [low, high] = [f32::NEG_INFINITY, f32::INFINITY].map(|v| order_toggle(v.to_bits() as i32));
    let all = Mutex::new((u32::MAX, 0));
    par::rows(s.len().div_ceil(CHUNK), 1, s.len() as f64 * NS_PER_ELEM_RANGE, |r| {
        let s = &s[r.start * CHUNK..(r.end * CHUNK).min(s.len())];
        let (lo, hi) = simd::dispatch_avx512(
            #[inline(always)]
            || {
                let (mut lo, mut hi) = (u32::MAX, 0);
                for &v in s {
                    let k = order_toggle(v.to_bits() as i32);
                    lo = lo.min(k.wrapping_sub(low) as u32);
                    hi = hi.max(k.wrapping_sub(high).wrapping_sub(1) as u32);
                }
                (lo, hi)
            },
        );
        let mut a = all.lock().unwrap_or_else(|e| e.into_inner());
        *a = (a.0.min(lo), a.1.max(hi));
    });
    let (lo, hi) = all.into_inner().unwrap_or_else(|e| e.into_inner());
    let value = |k: i32| f32::from_bits(order_toggle(k) as u32);
    let min = if lo <= high.wrapping_sub(low) as u32 { value((lo as i32).wrapping_add(low)) } else { f32::INFINITY };
    let max = if hi >= low.wrapping_sub(high).wrapping_sub(1) as u32 { value((hi as i32).wrapping_add(high).wrapping_add(1)) } else { f32::NEG_INFINITY };
    (min, max)
}

#[inline(always)]
fn normalize(s: &[f32], d: &mut [u8], min: f32, range: f32) {
    for (o, &x) in d.iter_mut().zip(s) {
        let v = (x - min) / range * 255.0;
        let v = if v > 0.0 { v } else { 0.0 };
        *o = unsafe { (if v < 255.0 { v } else { 255.0 }).to_int_unchecked::<i32>() } as u8;
    }
}
