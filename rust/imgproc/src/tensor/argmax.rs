use crate::abi::{array, dst, export, no_overlap, require, values, DaiImage, Elem, Error};
use crate::num::F16;
use crate::plane::PlaneMut;
use crate::{par, simd};
use std::hint::select_unpredictable;

const LANES: usize = 64;
const GROUP: usize = 4;
#[cfg(target_arch = "aarch64")]
const NS_PER_BYTE: f64 = 0.25;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_BYTE: f64 = 0.1;

export! {
    fn dai_tensor_argmax(tensor: *const u8, tensor_bytes: u64, elem: i32, channels: i32, strides: *const u64, threshold: f64, background: i32, dst_img: *const DaiImage) {
        let mut d = dst::<u8>(dst_img, 1)?;
        let elem = u8::try_from(elem).ok().and_then(Elem::from_u8).ok_or(Error::Type)?;
        let channels = usize::try_from(channels).map_err(|_| Error::Arg)?;
        let [sc, sh, sw] = array::<u64, 3>(strides)?.map(|s| usize::try_from(s).unwrap_or(usize::MAX));
        let bytes = values(tensor, usize::try_from(tensor_bytes).map_err(|_| Error::Size)?)?;
        if channels == 0 {
            (0..d.height()).for_each(|y| d.row_mut(y).fill(255));
            return Ok(());
        }
        let end = (channels - 1)
            .checked_mul(sc)
            .and_then(|o| o.checked_add((d.height() - 1).checked_mul(sh)?))
            .and_then(|o| o.checked_add((d.width() - 1).checked_mul(sw)?))
            .and_then(|o| o.checked_add(elem.size()));
        require(end.is_some_and(|e| e <= bytes.len()))?;
        no_overlap(&[d.byte_range()], &[(bytes.as_ptr(), bytes.as_ptr().wrapping_add(bytes.len()))])?;
        let t = Tensor { base: bytes.as_ptr(), channels, sc, sh, sw, background: background != 0 };
        match elem {
            Elem::U8 => run::<u8>(&t, threshold, &mut d),
            Elem::S8 => run::<i8>(&t, threshold, &mut d),
            Elem::U16 => run::<u16>(&t, threshold, &mut d),
            Elem::F16 => run::<F16>(&t, threshold, &mut d),
            Elem::S32 => run::<i32>(&t, threshold, &mut d),
            Elem::F32 => run::<f32>(&t, threshold, &mut d),
            Elem::F64 => run::<f64>(&t, threshold, &mut d),
            Elem::S16 => return Err(Error::Type),
        }
        Ok(())
    }
}

trait Score: Copy + Send + Sync + 'static {
    type Key: Copy + PartialOrd + Send + Sync;
    const PACKS: bool = false;
    fn thresholds(threshold: f64) -> (Self::Key, Self::Key);
    fn order(_key: Self::Key) -> u32 {
        0
    }
    fn candidate(self) -> Self::Key;
    fn held(self) -> Self::Key;
}

macro_rules! plain {
    ($($t:ty => $packs:expr, $order:expr);*) => {$(
        impl Score for $t {
            type Key = $t;
            const PACKS: bool = $packs;
            #[inline(always)]
            fn order(key: $t) -> u32 {
                $order(key)
            }
            fn thresholds(threshold: f64) -> ($t, $t) {
                (threshold as $t, threshold as $t)
            }
            #[inline(always)]
            fn candidate(self) -> $t {
                self
            }
            #[inline(always)]
            fn held(self) -> $t {
                self
            }
        }
    )*};
}
plain!(u8 => true, |k: u8| k as u32; i8 => true, |k: i8| (k as u8 ^ 0x80) as u32; u16 => true, |k: u16| k as u32; i32 => false, |_| 0; f32 => false, |_| 0; f64 => false, |_| 0);

impl Score for F16 {
    type Key = i16;
    const PACKS: bool = true;
    #[inline(always)]
    fn order(key: i16) -> u32 {
        (key as u16 ^ 0x8000) as u32
    }
    fn thresholds(threshold: f64) -> (i16, i16) {
        let t = threshold as f32;
        if t.is_nan() {
            return (i16::MAX, i16::MIN);
        }
        let h = F16::from_f32(t);
        let k = half_key(h.0) - (h.to_f32() > t) as i16;
        (k, k)
    }
    #[inline(always)]
    fn candidate(self) -> i16 {
        if self.0 & 0x7fff > 0x7c00 {
            i16::MIN
        } else {
            half_key(self.0)
        }
    }
    #[inline(always)]
    fn held(self) -> i16 {
        if self.0 & 0x7fff > 0x7c00 {
            i16::MAX
        } else {
            half_key(self.0)
        }
    }
}

#[inline(always)]
fn half_key(h: u16) -> i16 {
    let m = (h & 0x7fff) as i16;
    if h & 0x8000 != 0 {
        -m
    } else {
        m
    }
}

#[inline(always)]
fn start<K: PartialOrd>(first: K, under: K) -> K {
    if first < under {
        under
    } else {
        first
    }
}

#[derive(Clone, Copy)]
struct Tensor {
    base: *const u8,
    channels: usize,
    sc: usize,
    sh: usize,
    sw: usize,
    background: bool,
}

unsafe impl Send for Tensor {}
unsafe impl Sync for Tensor {}

fn run<T: Score>(t: &Tensor, threshold: f64, d: &mut PlaneMut<u8>) {
    let (alone, under) = T::thresholds(threshold);
    let planar = t.sw == std::mem::size_of::<T>();
    let work = d.width() as f64 * d.height() as f64 * t.channels as f64 * std::mem::size_of::<T>() as f64 * NS_PER_BYTE;
    par::rows_mut(d, 1, work, |mut band, r| {
        simd::dispatch(
            #[inline(always)]
            || {
                for y in 0..band.height() {
                    let out = band.row_mut(y);
                    let row = t.base.wrapping_add((r.start + y) * t.sh);
                    if planar {
                        lanes::<T>(t, row, out, alone, under);
                    } else if t.sc == std::mem::size_of::<T>() {
                        interleaved::<T>(t, row, out, alone, under);
                    } else {
                        pixels::<T>(t, row, out, alone, under);
                    }
                }
            },
        )
    });
}

#[inline(always)]
fn read<T: Score>(row: *const u8, offset: usize) -> T {
    unsafe { (row.add(offset) as *const T).read_unaligned() }
}

#[inline(always)]
fn lanes<T: Score>(t: &Tensor, row: *const u8, out: &mut [u8], alone: T::Key, under: T::Key) {
    let size = std::mem::size_of::<T>();
    let (mut keys, mut next) = ([alone; LANES], [alone; LANES]);
    let (mut classes, mut next_classes) = ([255u8; LANES], [255u8; LANES]);
    for (x0, out) in (0..).step_by(LANES).zip(out.chunks_mut(LANES)) {
        let n = out.len();
        classes[..n].fill(255);
        if t.background {
            keys[..n].iter_mut().enumerate().for_each(|(j, b)| *b = start(read::<T>(row, (x0 + j) * size).held(), under));
        } else {
            keys[..n].fill(alone);
        }
        let mut even = true;
        for c in t.background as usize..t.channels {
            let plane = row.wrapping_add(c * t.sc).wrapping_add(x0 * size);
            if even {
                channel::<T>(plane, c as u8, &keys[..n], &classes[..n], &mut next[..n], &mut next_classes[..n]);
            } else {
                channel::<T>(plane, c as u8, &next[..n], &next_classes[..n], &mut keys[..n], &mut classes[..n]);
            }
            even = !even;
        }
        out.copy_from_slice(if even { &classes[..n] } else { &next_classes[..n] });
    }
}

#[inline(always)]
fn channel<T: Score>(plane: *const u8, class: u8, keys: &[T::Key], classes: &[u8], next: &mut [T::Key], next_classes: &mut [u8]) {
    let size = std::mem::size_of::<T>();
    for (j, (((n, &b), nc), &c)) in next.iter_mut().zip(keys).zip(next_classes.iter_mut()).zip(classes).enumerate() {
        let v = read::<T>(plane, j * size).candidate();
        let win = v > b;
        *n = if win { v } else { b };
        *nc = if win { class } else { c };
    }
}

#[inline(always)]
fn interleaved<T: Score>(t: &Tensor, row: *const u8, out: &mut [u8], alone: T::Key, under: T::Key) {
    if t.sw == t.channels * std::mem::size_of::<T>() {
        match t.channels {
            2 => return dense::<T, 2>(t, row, out, alone, under),
            3 => return dense::<T, 3>(t, row, out, alone, under),
            4 => return dense::<T, 4>(t, row, out, alone, under),
            5 => return dense::<T, 5>(t, row, out, alone, under),
            6 => return dense::<T, 6>(t, row, out, alone, under),
            7 => return dense::<T, 7>(t, row, out, alone, under),
            8 => return dense::<T, 8>(t, row, out, alone, under),
            _ => {}
        }
    }
    if !T::PACKS || t.channels > 0x10000 {
        return pixels::<T>(t, row, out, alone, under);
    }
    let size = std::mem::size_of::<T>();
    for (x, o) in out.iter_mut().enumerate() {
        let px = row.wrapping_add(x * t.sw);
        let first = if t.background { start(read::<T>(px, 0).held(), under) } else { alone };
        let floor = T::order(first) << 16 | 0xffff;
        let best = (t.background as usize..t.channels).fold(floor, |m, c| m.max(T::order(read::<T>(px, c * size).candidate()) << 16 | (0xffff - c as u32)));
        *o = if best > floor { (0xffff - (best & 0xffff)) as u8 } else { 255 };
    }
}

#[inline(always)]
fn dense<T: Score, const C: usize>(t: &Tensor, row: *const u8, out: &mut [u8], alone: T::Key, under: T::Key) {
    let size = std::mem::size_of::<T>();
    for (x, o) in out.iter_mut().enumerate() {
        let px = row.wrapping_add(x * C * size);
        let mut best = if t.background { start(read::<T>(px, 0).held(), under) } else { alone };
        let mut class = 255u8;
        for c in 0..C {
            let v = read::<T>(px, c * size).candidate();
            let win = v > best && !(t.background && c == 0);
            best = select_unpredictable(win, v, best);
            class = select_unpredictable(win, c as u8, class);
        }
        *o = class;
    }
}

#[inline(always)]
fn pixels<T: Score>(t: &Tensor, row: *const u8, out: &mut [u8], alone: T::Key, under: T::Key) {
    let done = out.len() / GROUP * GROUP;
    let mut groups = out.chunks_exact_mut(GROUP);
    for (i, o) in (&mut groups).enumerate() {
        group::<T, GROUP>(t, row.wrapping_add(i * GROUP * t.sw), o.try_into().unwrap(), alone, under);
    }
    for (i, o) in groups.into_remainder().iter_mut().enumerate() {
        group::<T, 1>(t, row.wrapping_add((done + i) * t.sw), std::array::from_mut(o), alone, under);
    }
}

#[inline(always)]
fn group<T: Score, const G: usize>(t: &Tensor, px: *const u8, out: &mut [u8; G], alone: T::Key, under: T::Key) {
    let starts: [*const u8; G] = std::array::from_fn(|g| px.wrapping_add(g * t.sw));
    let mut best = [alone; G];
    let mut class = [255u8; G];
    if t.background {
        for (b, p) in best.iter_mut().zip(starts) {
            *b = start(read::<T>(p, 0).held(), under);
        }
    }
    for c in t.background as usize..t.channels {
        for g in 0..G {
            let v = read::<T>(starts[g], c * t.sc).candidate();
            let win = v > best[g];
            best[g] = select_unpredictable(win, v, best[g]);
            class[g] = select_unpredictable(win, c as u8, class[g]);
        }
    }
    *out = class;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    #[test]
    fn half_keys_order_like_floats() {
        let finite: Vec<u16> = (0..=u16::MAX).filter(|h| h & 0x7fff <= 0x7c00).collect();
        let mut thresholds: Vec<f32> = finite.iter().map(|&h| F16(h).to_f32()).collect();
        let mut g = Rng::new(7);
        for _ in 0..2000 {
            let h = F16(finite[g.uniform(finite.len() as i32) as usize]).to_f32();
            thresholds.extend([h.next_up(), h.next_down(), f32::from_bits(g.next_u32())]);
        }
        thresholds.extend([f32::INFINITY, f32::NEG_INFINITY, f32::MAX, f32::MIN, 65519.99, 65520.0, -65520.0, 1e-30, -1e-30, f32::NAN]);
        for (i, &t) in thresholds.iter().enumerate() {
            let (alone, under) = F16::thresholds(t as f64);
            if i % 37 == 0 || t.is_nan() || t.is_infinite() {
                for h in 0..=u16::MAX {
                    let v = F16(h).to_f32();
                    assert_eq!(F16(h).candidate() > alone, v > t, "threshold {t:e}, half {h:#06x}");
                }
            }
            let first = F16(finite[g.uniform(finite.len() as i32) as usize]);
            let best = if first.to_f32() < t { t } else { first.to_f32() };
            let k = start(first.held(), under);
            for _ in 0..64 {
                let h = g.next_u32() as u16;
                assert_eq!(F16(h).candidate() > k, F16(h).to_f32() > best, "threshold {t:e}, first {:#06x}, half {h:#06x}", first.0);
            }
        }
    }

    #[test]
    fn nan_first_class_blocks_the_pixel() {
        let (_, under) = F16::thresholds(0.5);
        assert!(F16(0x7c00).candidate() <= start(F16(0x7e00).held(), under));
        let (_, under) = f32::thresholds(0.5);
        assert!(start(f32::NAN, under).is_nan());
    }
}
