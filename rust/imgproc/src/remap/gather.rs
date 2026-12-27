use super::src::read_value;
use crate::abi::{channels, dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Pixel, Result};
use crate::num::SaturateCast;
use crate::par;
use crate::plane::{Plane, PlaneMut};
use std::sync::atomic::{AtomicBool, Ordering};

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: [f64; 3] = [0.75, 0.85, 1.0];
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: [f64; 3] = [1.3, 1.4, 1.6];

const MAX_PLANES: usize = 4;

struct Lane<'a, T> {
    data: &'a [T],
    limit: u32,
    value: [T; 4],
}

#[inline(always)]
fn row<T: Copy, const CN: usize>(l: &Lane<T>, offs: &[i32], d: &mut [T]) -> bool {
    let mut ok = true;
    for (o, px) in offs.iter().zip(d.chunks_exact_mut(CN)) {
        if (*o as u32) < l.limit {
            let i = *o as usize;
            px.copy_from_slice(&l.data[i..i + CN]);
        } else {
            ok &= *o < 0;
            px.copy_from_slice(&l.value[..CN]);
        }
    }
    ok
}

fn lane<'a, T: Pixel>(p: &Plane<'a, T>, cn: usize, pitch: usize, value: *const f64) -> Result<Lane<'a, T>>
where
    f64: SaturateCast<T>,
{
    if p.height() > 1 && p.stride() != pitch as isize {
        return Err(Error::Stride);
    }
    let span = pitch * (p.height() - 1) + p.width() * cn;
    if span > i32::MAX as usize {
        return Err(Error::Size);
    }
    let data = unsafe { std::slice::from_raw_parts(p.as_ptr(), span) };
    Ok(Lane { data, limit: (span + 1 - cn) as u32, value: read_value(value)? })
}

enum Job<'a> {
    U8(Lane<'a, u8>, usize, PlaneMut<'a, u8>),
    U16(Lane<'a, u16>, PlaneMut<'a, u16>),
}

type Range = (*const u8, *const u8);

fn job<'a>(s: *const DaiImage, d: *const DaiImage, pitch: usize, cn_map: usize, value: *const f64, w: usize, h: usize) -> Result<(Job<'a>, Range, Range)> {
    let cn = channels(s)?;
    if cn != cn_map {
        return Err(Error::Type);
    }
    let e = elem(s)?;
    match (e, cn) {
        (Elem::U8, _) => {
            let (sp, dp) = (src::<u8>(s, cn)?, dst::<u8>(d, cn)?);
            require(dp.width() == w && dp.height() == h)?;
            let (si, di) = (sp.byte_range(), dp.byte_range());
            Ok((Job::U8(lane(&sp, cn, pitch, value)?, cn, dp), si, di))
        }
        (Elem::U16, 1) => {
            let (sp, dp) = (src::<u16>(s, 1)?, dst::<u16>(d, 1)?);
            require(dp.width() == w && dp.height() == h)?;
            let (si, di) = (sp.byte_range(), dp.byte_range());
            Ok((Job::U16(lane(&sp, 1, pitch, value)?, dp), si, di))
        }
        _ => Err(Error::Type),
    }
}

impl Job<'_> {
    fn bytes_per_px(&self) -> usize {
        match self {
            Job::U8(_, cn, _) => *cn,
            Job::U16(..) => 2,
        }
    }
}

fn run_rows(job: &Job, map: &Plane<i32>, r: std::ops::Range<usize>) -> bool {
    let mut ok = true;
    match job {
        Job::U8(l, cn, d) => {
            let mut b = unsafe { d.band(r.clone()) };
            for (j, y) in r.enumerate() {
                let (o, dr) = (map.row(y), b.row_mut(j));
                ok &= match cn {
                    1 => row::<u8, 1>(l, o, dr),
                    2 => row::<u8, 2>(l, o, dr),
                    _ => row::<u8, 3>(l, o, dr),
                };
            }
        }
        Job::U16(l, d) => {
            let mut b = unsafe { d.band(r.clone()) };
            for (j, y) in r.enumerate() {
                ok &= row::<u16, 1>(l, map.row(y), b.row_mut(j));
            }
        }
    }
    ok
}

export! {
    fn dai_remap_gather(offsets: *const DaiImage, pitch: i32, channels: i32, srcs: *const DaiImage, dsts: *const DaiImage, count: i32, values: *const f64) {
        let map = src::<i32>(offsets, 1)?;
        if !(1..=MAX_PLANES as i32).contains(&count) || pitch <= 0 || !(1..=3).contains(&channels) {
            return Err(Error::Arg);
        }
        let (w, h) = (map.width(), map.height());
        let mut jobs = Vec::with_capacity(MAX_PLANES);
        let (mut ins, mut outs) = (vec![map.byte_range()], Vec::new());
        for i in 0..count as usize {
            let v = if values.is_null() { values } else { values.wrapping_add(4 * i) };
            let (j, si, di) = job(unsafe { srcs.add(i) }, unsafe { dsts.add(i) }, pitch as usize, channels as usize, v, w, h)?;
            jobs.push(j);
            ins.push(si);
            outs.push(di);
        }
        no_overlap(&outs, &ins)?;
        let bad = AtomicBool::new(false);
        let work: f64 = jobs.iter().map(|j| (w * h) as f64 * NS_PER_PX[j.bytes_per_px() - 1]).sum();
        par::rows(h, 1, work, |r| {
            for j in &jobs {
                if !run_rows(j, &map, r.clone()) {
                    bad.store(true, Ordering::Relaxed);
                }
            }
        });
        if bad.load(Ordering::Relaxed) {
            Err(Error::Arg)
        } else {
            Ok(())
        }
    }
}
