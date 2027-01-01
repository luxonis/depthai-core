use super::{mix, select};
use crate::abi::{dst, export, no_overlap, require, DaiImage, Error, Pixel};
use crate::par;
use crate::plane::PlaneMut;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 1.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.5;

export! {
    fn dai_depth_temporal_filter(frame: *const DaiImage, acc: *const DaiImage, history: *const DaiImage, alpha: f32, delta: i32, mode: i32,
                                 frame_index: i32) {
        if !(0..=255).contains(&delta) || !(0..=255).contains(&mode) || !(0..=7).contains(&frame_index) {
            return Err(Error::Arg);
        }
        let p = Params { alpha, beta: 1.0 - alpha, delta, rule: Rule::new(mode as u8, frame_index as u32) };
        let mut h = dst::<u8>(history, 1)?;
        match dst::<u16>(frame, 1) {
            Ok(f) => run::<u16>(f, acc, &mut h, &p),
            Err(Error::Type) => run::<f32>(dst::<f32>(frame, 1)?, acc, &mut h, &p),
            Err(e) => Err(e),
        }
    }
}

#[derive(Clone, Copy)]
pub struct Rule {
    pub window: u8,
    pub t: u8,
    bit: u8,
}

impl Rule {
    pub fn new(mode: u8, phase: u32) -> Rule {
        let (w, t) = match mode {
            1 => (8, 8),
            2 => (3, 2),
            3 => (4, 2),
            4 => (8, 2),
            5 => (2, 1),
            6 => (5, 1),
            7 => (8, 1),
            8 => (0, 0),
            _ => (0, 9),
        };
        let window = (0..w).fold(0u8, |m, k| m | 1 << ((phase + 7 - k) % 8));
        Rule { window, t, bit: 1 << phase }
    }

    #[inline(always)]
    fn holds(self, hist: u8) -> bool {
        let x = hist & self.window;
        (self.t == 0) | ((self.t == 1) & (x != 0)) | ((self.t == 2) & (x & x.wrapping_sub(1) != 0)) | ((self.t == 8) & (x == 0xff))
    }
}

#[derive(Clone, Copy)]
struct Params {
    alpha: f32,
    beta: f32,
    delta: i32,
    rule: Rule,
}

trait Value: Pixel + PartialOrd + Default {
    fn agrees(c: Self, p: Self, delta: i32) -> bool;
    fn blend(c: Self, p: Self, alpha: f32, beta: f32) -> Self;
}

impl Value for u16 {
    #[inline(always)]
    fn agrees(c: Self, p: Self, delta: i32) -> bool {
        (c as i32 - p as i32).abs() < delta
    }
    #[inline(always)]
    fn blend(c: Self, p: Self, alpha: f32, beta: f32) -> Self {
        mix(c as f32, alpha, p as f32, beta) as u32 as u16
    }
}

impl Value for f32 {
    #[inline(always)]
    fn agrees(c: Self, p: Self, delta: i32) -> bool {
        (c - p).abs() < delta as f32
    }
    #[inline(always)]
    fn blend(c: Self, p: Self, alpha: f32, beta: f32) -> Self {
        mix(c, alpha, p, beta)
    }
}

fn run<T: Value>(mut f: PlaneMut<T>, acc: *const DaiImage, h: &mut PlaneMut<u8>, p: &Params) -> Result<(), Error> {
    let a = dst::<T>(acc, 1)?;
    let (w, ht) = (f.width(), f.height());
    require(a.width() == w && a.height() == ht && h.width() == w && h.height() == ht)?;
    no_overlap(&[f.byte_range(), a.byte_range(), h.byte_range()], &[])?;
    let work = (w * ht) as f64 * NS_PER_PX;
    par::rows_mut(&mut f, 1, work, |mut fb, r| {
        let (mut ab, mut hb) = unsafe { (a.band(r.clone()), h.band(r)) };
        for y in 0..fb.height() {
            let (fr, ar, hr) = (fb.row_mut(y), ab.row_mut(y), hb.row_mut(y));
            row::<T>(fr, ar, hr, p);
        }
    });
    Ok(())
}

#[inline(always)]
fn row<T: Value>(f: &mut [T], a: &mut [T], h: &mut [u8], p: &Params) {
    const L: usize = 16;
    let local = *p;
    let p = &local;
    let n = f.len() / L * L;
    let (fh, ft) = f.split_at_mut(n);
    let (ah, at) = a.split_at_mut(n);
    let (hh, ht) = h.split_at_mut(n);
    for ((fc, ac), hc) in fh.chunks_exact_mut(L).zip(ah.chunks_exact_mut(L)).zip(hh.chunks_exact_mut(L)) {
        let (mut c, mut acc, mut hist) = ([T::default(); L], [T::default(); L], [0u8; L]);
        c.copy_from_slice(fc);
        acc.copy_from_slice(ac);
        hist.copy_from_slice(hc);
        for l in 0..L {
            (c[l], acc[l], hist[l]) = pixel(c[l], acc[l], hist[l], p);
        }
        fc.copy_from_slice(&c);
        ac.copy_from_slice(&acc);
        hc.copy_from_slice(&hist);
    }
    for ((c, acc), hist) in ft.iter_mut().zip(at.iter_mut()).zip(ht.iter_mut()) {
        (*c, *acc, *hist) = pixel(*c, *acc, *hist, p);
    }
}

#[inline(always)]
fn pixel<T: Value>(cv: T, pv: T, hv: u8, p: &Params) -> (T, T, u8) {
    let zero = T::default();
    let (nz, pz) = (cv != zero, pv == zero);
    let agree = nz & !pz & T::agrees(cv, pv, p.delta);
    let r = T::blend(cv, pv, p.alpha, p.beta);
    let keep = !nz & !pz & p.rule.holds(hv);
    let bit = p.rule.bit;
    (select(agree, r, select(keep, pv, cv)), select(nz, select(agree, r, cv), pv), select(nz, select(agree, hv | bit, bit), hv & !bit))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table(mode: u8) -> [u8; 256] {
        let mut map = [0u8; 256];
        for (i, m) in map.iter_mut().enumerate() {
            let b = |k: usize| ((i >> k) & 1) as i32;
            let (l7, l6, l5, l4, l3, l2, l1, a) = (b(0), b(1), b(2), b(3), b(4), b(5), b(6), b(7));
            let s8 = a + l1 + l2 + l3 + l4 + l5 + l6 + l7;
            *m = match mode {
                1 => (s8 >= 8) as u8,
                2 => (a + l1 + l2 >= 2) as u8,
                3 => (a + l1 + l2 + l3 >= 2) as u8,
                4 => (s8 >= 2) as u8,
                5 => (a + l1 >= 1) as u8,
                6 => (a + l1 + l2 + l3 + l4 >= 1) as u8,
                7 => (s8 >= 1) as u8,
                8 => 1,
                _ => 0,
            };
        }
        let mut credible = [0u8; 256];
        for phase in 0..8 {
            for (i, c) in credible.iter_mut().enumerate() {
                let pos = ((i << (8 - phase)) | (i >> phase)) & 0xff;
                if map[pos] != 0 {
                    *c |= 1 << phase;
                }
            }
        }
        credible
    }

    #[test]
    fn rule_equals_the_table() {
        for mode in 0..=255u8 {
            let t = table(mode);
            for phase in 0..8 {
                let r = Rule::new(mode, phase);
                for (hist, entry) in t.iter().enumerate() {
                    assert_eq!(r.holds(hist as u8), entry & (1 << phase) != 0, "mode {mode} phase {phase} history {hist:#x}");
                }
            }
        }
    }
}
