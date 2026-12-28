// Ported from OpenCV 4.11.0 modules/core/src/convert_scale.simd.hpp, modules/core/src/mathfuncs_core.simd.hpp, modules/imgproc/src/colormap.cpp, modules/core/src/matrix_expressions.cpp, license: notices/opencv-derived-LICENSE

use super::log::log32f;
use super::table::{colormap, paint3};
use crate::abi::{self, dst, export, require, src, DaiImage, Elem, Error, Pixel, Result};
use crate::num::{SaturateCast, F16};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

const EPS: f32 = 1e-6;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 1.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 0.6;

#[repr(C)]
struct State {
    key: [u64; 3],
    hist: [[u32; 65536]; 2],
    table: [u32; 65536],
    colors: [u32; 256],
}

#[no_mangle]
pub extern "C" fn dai_lut_colorize_state_bytes() -> u32 {
    std::mem::size_of::<State>() as u32
}

#[derive(Clone, Copy)]
struct Scale {
    k: f32,
    b: f32,
    log: bool,
}

impl Scale {
    fn new(min: f32, max: f32, log: bool) -> Option<Scale> {
        let (lo, hi) = if log { ((min + EPS).ln(), (max + EPS).ln()) } else { (min, max) };
        if hi <= lo {
            return None;
        }
        let k = 255.0f32 / (hi - lo);
        Some(Scale { k, b: (-(lo as f64) * k as f64) as f32, log })
    }

    #[inline(always)]
    fn index(&self, f: f32) -> u8 {
        self.level(if self.log { log32f(f + EPS) } else { f })
    }

    #[inline(always)]
    fn level(&self, v: f32) -> u8 {
        ((v * self.k + self.b).max(0.0).min(255.0) + 8_388_608.0 - 8_388_608.0) as u8
    }
}

#[inline(always)]
fn valid(f: f32) -> bool {
    f > 0.0 && f <= f32::MAX
}

export! {
    fn dai_lut_colorize_depth(src_img: *const DaiImage, dst_img: *const DaiImage, min: f32, max: f32, map: i32, use_log: i32, state: *mut u64) {
        if state.is_null() {
            return Err(Error::Null);
        }
        if !(0..=1).contains(&use_log) {
            return Err(Error::Arg);
        }
        if !state.cast::<State>().is_aligned() {
            return Err(Error::Stride);
        }
        let st = unsafe { &mut *(state as *mut State) };
        let mut d = dst::<u8>(dst_img, 3)?;
        let elem = abi::elem(src_img)?;
        let opts = Opts { min, max, map, log: use_log == 1 };
        match elem {
            Elem::U8 => table_path(src::<u8>(src_img, 1)?, &mut d, opts, st),
            Elem::U16 => table_path(src::<u16>(src_img, 1)?, &mut d, opts, st),
            Elem::S8 => pixel_path(src::<i8>(src_img, 1)?, &mut d, opts, st),
            Elem::S16 => pixel_path(src::<i16>(src_img, 1)?, &mut d, opts, st),
            Elem::F16 => pixel_path(src::<F16>(src_img, 1)?, &mut d, opts, st),
            Elem::S32 => pixel_path(src::<i32>(src_img, 1)?, &mut d, opts, st),
            Elem::F32 => pixel_path(src::<f32>(src_img, 1)?, &mut d, opts, st),
            Elem::F64 => pixel_path(src::<f64>(src_img, 1)?, &mut d, opts, st),
        }
    }
}

#[derive(Clone, Copy)]
struct Opts {
    min: f32,
    max: f32,
    map: i32,
    log: bool,
}

fn colors(map: i32, out: &mut [u32; 256]) -> bool {
    let Some(t) = colormap(map, 0) else { return false };
    for (o, c) in out.iter_mut().zip(t.chunks_exact(3)) {
        *o = u32::from_le_bytes([c[0], c[1], c[2], 0]);
    }
    true
}

fn sizes<S>(s: &Plane<S>, d: &PlaneMut<u8>) -> Result {
    require(s.width() == d.width() && s.height() == d.height())?;
    crate::abi::no_overlap(&[d.byte_range()], &[s.byte_range()])
}

fn black(d: &mut PlaneMut<u8>) -> Result {
    for y in 0..d.height() {
        d.row_mut(y).fill(0);
    }
    Ok(())
}

static LOGS: std::sync::OnceLock<Vec<f32>> = std::sync::OnceLock::new();

fn fill_table(table: &mut [u32], colors: &[u32; 256], scale: Scale, max: f32) {
    let logs = scale.log.then(|| &LOGS.get_or_init(|| (0..65536).map(|v| log32f(v as f32 + EPS)).collect())[..]);
    let fill = |table: &mut [u32], from: usize| {
        for (n, out) in table.chunks_mut(256).enumerate() {
            let (at, mut levels) = (from + 256 * n, [0u8; 256]);
            match logs {
                Some(logs) => levels.iter_mut().zip(&logs[at..]).for_each(|(l, &v)| *l = scale.level(v)),
                None => levels.iter_mut().enumerate().for_each(|(k, l)| *l = scale.level((at + k) as f32)),
            }
            out.iter_mut().zip(&levels).for_each(|(o, &l)| *o = colors[l as usize]);
        }
    };
    simd::dispatch(
        #[inline(always)]
        || {
            // Every depth from the maximum on has the last color
            let used = (max.ceil().clamp(1.0, 65535.0) as usize + 1).min(table.len());
            fill(&mut table[..used], 0);
            if scale.index((used - 1) as f32) == 255 {
                table[used..].fill(colors[255]);
            } else {
                fill(&mut table[used..], used);
            }
        },
    );
    table[0] = 0;
}

fn table_path<S: Pixel + Into<usize>>(s: Plane<S>, d: &mut PlaneMut<u8>, o: Opts, st: &mut State) -> Result {
    sizes(&s, d)?;
    let entries = 1usize << (8 * std::mem::size_of::<S>());
    let (mut min, mut max) = (o.min, o.max);
    let auto = max <= min;
    if auto {
        let [hist, odd] = st.hist.each_mut().map(|h| &mut h[..entries]);
        hist.fill(0);
        odd.fill(0);
        for y in 0..s.height() {
            let (pairs, last) = s.row(y).as_chunks::<2>();
            for &[a, b] in pairs {
                hist[a.into()] += 1;
                odd[b.into()] += 1;
            }
            last.iter().for_each(|&v| hist[v.into()] += 1);
        }
        hist.iter_mut().zip(odd).for_each(|(h, o)| *h += *o);
        (min, max) = percentiles(|r| rank_in_hist(hist, r), hist[1..].iter().map(|&c| c as u64).sum());
    }
    let Some(scale) = Scale::new(min, max, o.log) else { return black(d) };
    if !colors(o.map, &mut st.colors) {
        return black(d);
    }
    let key = [1 | (entries as u64) << 8 | (o.log as u64) << 32 | (o.map as u64) << 40, min.to_bits() as u64, max.to_bits() as u64];
    if auto {
        st.key[0] = 0;
    }
    if st.key != key {
        fill_table(&mut st.table[..entries], &st.colors, scale, max);
        st.key = if auto { [0; 3] } else { key };
    }
    let table = &st.table;
    let px = d.width() * d.height();
    par::rows_mem_mut(d, 1, px as f64 * NS_PER_PX, px * (3 + std::mem::size_of::<S>()), |mut band, r| {
        for y in 0..band.height() {
            paint3(s.row(r.start + y), band.row_mut(y), |v: S| table[v.into()]);
        }
    });
    Ok(())
}

fn pixel_path<S>(s: Plane<S>, d: &mut PlaneMut<u8>, o: Opts, st: &mut State) -> Result
where
    S: Pixel + SaturateCast<f32>,
{
    sizes(&s, d)?;
    let (mut min, mut max) = (o.min, o.max);
    if max <= min {
        let n = (0..s.height()).map(|y| s.row(y).iter().filter(|&&v| valid(v.sat())).count() as u64).sum();
        (min, max) = percentiles(|r| float_rank(&s, &mut st.hist[0], r), n);
    }
    let Some(scale) = Scale::new(min, max, o.log) else { return black(d) };
    if !colors(o.map, &mut st.colors) {
        return black(d);
    }
    let colors = &st.colors;
    let work = (d.width() * d.height()) as f64 * NS_PER_PX * if o.log { 4.0 } else { 2.0 };
    par::rows_mut(d, 1, work, |mut band, r| {
        for y in 0..band.height() {
            paint3(s.row(r.start + y), band.row_mut(y), |v: S| {
                let f: f32 = v.sat();
                if valid(f) {
                    colors[scale.index(f) as usize]
                } else {
                    0
                }
            });
        }
    });
    Ok(())
}

fn percentiles(mut rank: impl FnMut(u64) -> f32, n: u64) -> (f32, f32) {
    if n == 0 {
        return (0.0, 0.0);
    }
    let at = |p: f64| ((p / 100.0) * (n - 1) as f64).round() as u64;
    (rank(at(3.0)), rank(at(95.0)))
}

fn rank_in_hist(hist: &[u32], r: u64) -> f32 {
    let mut seen = 0u64;
    for (v, &c) in hist.iter().enumerate().skip(1) {
        seen += c as u64;
        if seen > r {
            return v as f32;
        }
    }
    0.0
}

fn float_rank<S: Pixel + SaturateCast<f32>>(s: &Plane<S>, hist: &mut [u32; 65536], r: u64) -> f32 {
    let (hi, rest) = pick(s, hist, |b| Some((b >> 16) as u16), r);
    let (lo, _) = pick(s, hist, |b| ((b >> 16) as u16 == hi).then_some(b as u16), rest);
    f32::from_bits((hi as u32) << 16 | lo as u32)
}

fn pick<S: Pixel + SaturateCast<f32>>(s: &Plane<S>, hist: &mut [u32; 65536], keep: impl Fn(u32) -> Option<u16>, r: u64) -> (u16, u64) {
    hist.fill(0);
    for y in 0..s.height() {
        for &v in s.row(y) {
            let f: f32 = v.sat();
            if let Some(k) = valid(f).then_some(f.to_bits()).and_then(&keep) {
                hist[k as usize] += 1;
            }
        }
    }
    let mut seen = 0u64;
    for (k, &c) in hist.iter().enumerate() {
        if seen + c as u64 > r {
            return (k as u16, r - seen);
        }
        seen += c as u64;
    }
    (0, 0)
}
