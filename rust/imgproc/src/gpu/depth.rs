#![allow(clippy::too_many_arguments, reason = "kernel arguments")]

use super::cl::Handle;
use super::memory::{Bound, Chain, Dir};
use super::runtime::{Arg, Ctx, Family};
use super::{gpu_call, handle_at, median, with_chain};
use crate::abi::{export, DaiImage, Elem, Error, Result};
use crate::depth::temporal::Rule;

pub static FAMILY: Family = Family::new("depth", include_str!("cl/depth.cl"), probe);

#[repr(C)]
pub struct DaiDepthChain {
    pub bright_min: i32,
    pub bright_max: i32,
    pub scale: i32,
    pub order: [i32; 5],
    pub median: i32,
    pub dec_factor: i32,
    pub dec_mode: i32,
    pub dec_width: i32,
    pub dec_height: i32,
    pub speckle_on: i32,
    pub speckle_range: i32,
    pub speckle_diff: i32,
    pub spatial_on: i32,
    pub spatial_alpha: f32,
    pub spatial_delta: i32,
    pub spatial_iterations: i32,
    pub spatial_radius: i32,
    pub temporal_on: i32,
    pub temporal_alpha: f32,
    pub temporal_delta: i32,
    pub temporal_mode: i32,
    pub temporal_index: i32,
    pub range_min: i32,
    pub range_max: i32,
}

const IN: usize = 0;
const REF: usize = 1;
const OUT: usize = 2;
const DEPTH: usize = 3;
const ACC: usize = 4;
const HIST: usize = 5;
const ACC2: usize = 6;
const HIST2: usize = 7;
pub const IMAGES: usize = 8;

fn split(alpha: f32) -> Option<(u32, i32)> {
    let b = alpha.to_bits();
    let exp = ((b >> 23) & 0xFF) as i32;
    match (alpha == 0.0, exp) {
        (true, _) => Some((0, 0)),
        (false, 0) => None,
        _ => Some(((b & 0x7F_FFFF) | 0x80_0000, exp - 150)),
    }
}

fn present(i: &DaiImage) -> bool {
    !i.data.is_null()
}

fn is(i: &DaiImage, e: Elem, w: i32, h: i32) -> bool {
    i.elem == e as u8 && i.channels == 1 && i.width == w && i.height == h
}

fn check(p: &DaiDepthChain, im: &[DaiImage; IMAGES]) -> Result<(i32, i32)> {
    let (mut w, mut h) = (im[IN].width, im[IN].height);
    if !is(&im[IN], Elem::U16, w, h) || w <= 0 || h <= 0 {
        return Err(Error::Type);
    }
    if present(&im[REF]) && !is(&im[REF], Elem::U8, w, h) {
        return Err(Error::Size);
    }
    let mut unsupported = false;
    for f in p.order {
        match f {
            1 if p.dec_factor > 1 => {
                if p.dec_width < w / p.dec_factor || p.dec_height < h / p.dec_factor {
                    return Err(Error::Size);
                }
                unsupported |= p.dec_factor > 4;
                (w, h) = (p.dec_width, p.dec_height);
            }
            2 if p.speckle_on != 0 => unsupported |= p.speckle_diff < 0,
            3 if p.median != 0 => {
                if p.median != 3 && p.median != 5 {
                    return Err(Error::Arg);
                }
            }
            4 if p.spatial_on != 0 => {
                if !(0..=255).contains(&p.spatial_delta) || !(0..=255).contains(&p.spatial_radius) {
                    return Err(Error::Arg);
                }
                unsupported |= !(0.0..=1.0).contains(&p.spatial_alpha) || split(p.spatial_alpha).is_none();
            }
            5 if p.temporal_on != 0 => {
                if !(0..=255).contains(&p.temporal_delta) || !(0..=255).contains(&p.temporal_mode) || !(0..=7).contains(&p.temporal_index) {
                    return Err(Error::Arg);
                }
                for (k, e) in [(ACC, Elem::U16), (HIST, Elem::U8), (ACC2, Elem::U16), (HIST2, Elem::U8)] {
                    if !is(&im[k], e, w, h) {
                        return Err(Error::Size);
                    }
                }
                unsupported |= !(0.0..=1.0).contains(&p.temporal_alpha) || split(p.temporal_alpha).is_none();
            }
            _ => {}
        }
    }
    if (present(&im[OUT]) && !is(&im[OUT], Elem::U16, w, h)) || (present(&im[DEPTH]) && !is(&im[DEPTH], Elem::U16, w, h)) {
        return Err(Error::Size);
    }
    let twice = |f: i32, on: bool| on && p.order.iter().filter(|&&o| o == f).count() > 1;
    unsupported |= twice(1, p.dec_factor > 1) || twice(5, p.temporal_on != 0);
    if unsupported {
        return Err(Error::Gpu);
    }
    Ok((w, h))
}

fn run(c: &mut Ctx, p: &DaiDepthChain, im: &[DaiImage; IMAGES], bufs: &[u64; IMAGES], table: Option<(&[u16], u64)>) -> Result {
    check(p, im)?;
    if present(&im[DEPTH]) && table.is_none() {
        return Err(Error::Null);
    }
    if !c.ensure(&FAMILY) || !c.ensure(&median::FAMILY) {
        return Err(Error::Gpu);
    }
    with_chain(c, &FAMILY, |c, ch| enqueue(c, ch, p, im, bufs, table))
}

fn enqueue(c: &mut Ctx, ch: &mut Chain, p: &DaiDepthChain, im: &[DaiImage; IMAGES], bufs: &[u64; IMAGES], table: Option<(&[u16], u64)>) -> Result {
    let (mut w, mut h) = (im[IN].width, im[IN].height);
    let dec = p.order.contains(&1) && p.dec_factor > 1;
    let most = (w as usize * h as usize).max(if dec { p.dec_width as usize * p.dec_height as usize } else { 0 });
    let mut cur = c.scratch(0, 2 * most)?;
    let mut alt = c.scratch(1, 2 * most)?;
    let tight = |m: Handle, w: i32| Bound { mem: m, off: 0, stride: w };
    let src = ch.bind(c, &im[IN], bufs[IN], Dir::Read)?;
    let (rb, useref) = if present(&im[REF]) { (ch.bind(c, &im[REF], bufs[REF], Dir::Read)?, 1) } else { (src, 0) };
    c.run(
        &FAMILY,
        "d_prep",
        &[
            Arg::Mem(src.mem),
            Arg::I32(src.off),
            Arg::I32(src.stride),
            Arg::Mem(rb.mem),
            Arg::I32(rb.off),
            Arg::I32(rb.stride),
            Arg::I32(useref),
            Arg::Mem(cur),
            Arg::I32(w),
            Arg::I32(h),
            Arg::I32(p.bright_min),
            Arg::I32(p.bright_max),
            Arg::U32(p.scale as u32),
        ],
        [(w as usize).div_ceil(8), h as usize],
    )?;
    for f in p.order {
        match f {
            3 if p.median != 0 => {
                median::enqueue(c, tight(cur, w), tight(alt, w), (w, h), p.median)?;
                std::mem::swap(&mut cur, &mut alt);
            }
            1 if dec => {
                let (dw, dh) = (p.dec_width, p.dec_height);
                let mode = match (p.dec_mode, p.dec_factor) {
                    (0, _) => 0,
                    (1, 2) | (1, 3) => 1,
                    _ => 2,
                };
                let args = [Arg::Mem(cur), Arg::I32(w), Arg::I32(h), Arg::Mem(alt), Arg::I32(dw), Arg::I32(dh), Arg::I32(p.dec_factor), Arg::I32(mode)];
                c.run(&FAMILY, "d_decimate", &args, [dw as usize, dh as usize])?;
                std::mem::swap(&mut cur, &mut alt);
                (w, h) = (dw, dh);
            }
            2 if p.speckle_on != 0 && p.speckle_range > 0 => {
                let n = w as usize * h as usize;
                let (labels, sizes) = (c.scratch(2, 4 * n)?, c.scratch(3, 4 * n)?);
                let g = [w as usize, h as usize];
                let maxd = p.speckle_diff.min(65535);
                let largs = [Arg::Mem(cur), Arg::I32(w), Arg::I32(h), Arg::Mem(labels), Arg::I32(maxd)];
                c.run(&FAMILY, "sp_runs", &largs, [(w as usize).div_ceil(32), h as usize])?;
                c.run(&FAMILY, "sp_links", &largs, g)?;
                c.run(&FAMILY, "sp_flatten", &[Arg::Mem(cur), Arg::I32(w), Arg::I32(h), Arg::Mem(labels), Arg::Mem(sizes)], g)?;
                c.run(&FAMILY, "sp_zero", &[Arg::I32(w), Arg::I32(h), Arg::Mem(labels)], g)?;
                let cargs = [Arg::Mem(cur), Arg::I32(w), Arg::I32(h), Arg::Mem(sizes), Arg::Mem(labels), Arg::I32(p.speckle_range)];
                if c.kernel(&FAMILY, "sp_count")?.1 < 64 {
                    return Err(Error::Gpu);
                }
                let gc = [(w as usize).div_ceil(32).div_ceil(8) * 8, (h as usize).div_ceil(8) * 8];
                c.run_local(&FAMILY, "sp_count", &cargs, gc, Some([8, 8]))?;
                let args = [Arg::Mem(cur), Arg::I32(w), Arg::I32(h), Arg::Mem(sizes), Arg::Mem(labels), Arg::I32(p.speckle_range)];
                c.run(&FAMILY, "sp_apply", &args, g)?;
            }
            4 if p.spatial_on != 0 => {
                let (ma, ea) = split(p.spatial_alpha).ok_or(Error::Gpu)?;
                let (a, b) = (p.spatial_alpha.to_ne_bytes(), (1.0 - p.spatial_alpha).to_ne_bytes());
                let exact = (ma >> ma.trailing_zeros().min(31)) > 256;
                for _ in 0..p.spatial_iterations {
                    let args = [
                        Arg::Mem(cur),
                        Arg::I32(w),
                        Arg::I32(h),
                        Arg::U32(ma),
                        Arg::I32(ea),
                        Arg::Bytes(&a),
                        Arg::Bytes(&b),
                        Arg::I32(exact as i32),
                        Arg::I32(p.spatial_delta),
                        Arg::I32(p.spatial_radius),
                    ];
                    c.run(&FAMILY, "d_spatial_h", &args, [h as usize, 1])?;
                    c.run(&FAMILY, "d_spatial_v", &args[..9], [w as usize, 1])?;
                }
            }
            5 if p.temporal_on != 0 => {
                let acc = ch.bind(c, &im[ACC], bufs[ACC], Dir::Read)?;
                let hist = ch.bind(c, &im[HIST], bufs[HIST], Dir::Read)?;
                let acc2 = ch.bind(c, &im[ACC2], bufs[ACC2], Dir::Write)?;
                let hist2 = ch.bind(c, &im[HIST2], bufs[HIST2], Dir::Write)?;
                let rule = Rule::new(p.temporal_mode as u8, p.temporal_index as u32);
                let (ma, ea) = split(p.temporal_alpha).ok_or(Error::Gpu)?;
                let b = (1.0 - p.temporal_alpha).to_ne_bytes();
                let args = [
                    Arg::Mem(cur),
                    Arg::I32(w),
                    Arg::I32(h),
                    Arg::Mem(acc.mem),
                    Arg::I32(acc.off),
                    Arg::I32(acc.stride),
                    Arg::Mem(hist.mem),
                    Arg::I32(hist.off),
                    Arg::I32(hist.stride),
                    Arg::Mem(acc2.mem),
                    Arg::I32(acc2.off),
                    Arg::I32(acc2.stride),
                    Arg::Mem(hist2.mem),
                    Arg::I32(hist2.off),
                    Arg::I32(hist2.stride),
                    Arg::U32(ma),
                    Arg::I32(ea),
                    Arg::Bytes(&b),
                    Arg::I32(p.temporal_delta),
                    Arg::I32(rule.window as i32),
                    Arg::I32(rule.t as i32),
                    Arg::I32(1 << p.temporal_index),
                ];
                c.run(&FAMILY, "d_temporal", &args, [(w as usize).div_ceil(8), h as usize])?;
            }
            _ => {}
        }
    }
    let g = [(w as usize).div_ceil(8), h as usize];
    if present(&im[OUT]) {
        let o = ch.bind(c, &im[OUT], bufs[OUT], Dir::Write)?;
        c.run(&FAMILY, "d_out", &[Arg::Mem(cur), Arg::I32(w), Arg::I32(h), Arg::Mem(o.mem), Arg::I32(o.off), Arg::I32(o.stride)], g)?;
    }
    if present(&im[DEPTH]) {
        let (t, tbuf) = table.ok_or(Error::Null)?;
        let tm = ch.table(c, unsafe { std::slice::from_raw_parts(t.as_ptr() as *const u8, 2 * t.len()) }, tbuf)?;
        let o = ch.bind(c, &im[DEPTH], bufs[DEPTH], Dir::Write)?;
        let args = [
            Arg::Mem(cur),
            Arg::I32(w),
            Arg::I32(h),
            Arg::Mem(tm),
            Arg::Mem(o.mem),
            Arg::I32(o.off),
            Arg::I32(o.stride),
            Arg::I32((p.range_max >= p.range_min) as i32),
            Arg::I32(p.range_min),
            Arg::I32(p.range_max),
        ];
        c.run(&FAMILY, "d_depth", &args, g)?;
    }
    Ok(())
}

export! {
    fn dai_gpu_depth_chain(params: *const i32, params_len: u32, images: *const DaiImage, bufs: *const u64, table: *const u16, table_buf: u64) {
        if params.is_null() || images.is_null() {
            return Err(Error::Null);
        }
        if params_len as usize * 4 != std::mem::size_of::<DaiDepthChain>() {
            return Err(Error::Size);
        }
        let (p, im) = unsafe { ((params as *const DaiDepthChain).read_unaligned(), std::array::from_fn::<DaiImage, IMAGES, _>(|i| images.add(i).read_unaligned())) };
        let hb: [u64; IMAGES] = std::array::from_fn(|i| handle_at(bufs, i));
        let t = (!table.is_null()).then(|| (unsafe { std::slice::from_raw_parts(table, 65536) }, table_buf));
        gpu_call(|c| run(c, &p, &im, &hb, t))
    }
}

extern "C" {
    fn dai_filter_median(src_img: *const DaiImage, dst_img: *const DaiImage, ksize: i32) -> i32;
    fn dai_depth_decimate(src_img: *const DaiImage, dst_img: *const DaiImage, factor: i32, mode: i32) -> i32;
    fn dai_region_filter_speckles(img: *const DaiImage, max_size: i32, max_diff: i32, work: *mut u8, work_bytes: u64) -> i32;
    fn dai_depth_spatial_filter(img: *const DaiImage, alpha: f32, delta: i32, iterations: i32, hole_radius: i32) -> i32;
    fn dai_depth_temporal_filter(
        frame: *const DaiImage,
        acc: *const DaiImage,
        history: *const DaiImage,
        alpha: f32,
        delta: i32,
        mode: i32,
        frame_index: i32,
    ) -> i32;
}

fn probe(c: &mut Ctx) -> Result<bool> {
    if !c.ensure(&median::FAMILY) {
        return Ok(false);
    }
    let (w, h) = (37usize, 21usize);
    let mut disp: Vec<u16> =
        (0..w * h).map(|i| if (i * 7919) % 13 == 0 { 0 } else { (300 + (i % 37) * 3 + (i / 37) * 5 + ((i * 2654435761) >> 28) % 4) as u16 }).collect();
    let mut refb: Vec<u8> = (0..w * h).map(|i| ((i * 40503) >> 5) as u8).collect();
    let p = DaiDepthChain {
        bright_min: 3,
        bright_max: 250,
        scale: 2,
        order: [3, 1, 2, 4, 5],
        median: 5,
        dec_factor: 2,
        dec_mode: 1,
        dec_width: 32,
        dec_height: 10,
        speckle_on: 1,
        speckle_range: 4,
        speckle_diff: 8,
        spatial_on: 1,
        spatial_alpha: 0.5,
        spatial_delta: 60,
        spatial_iterations: 1,
        spatial_radius: 2,
        temporal_on: 1,
        temporal_alpha: 0.4,
        temporal_delta: 60,
        temporal_mode: 3,
        temporal_index: 2,
        range_min: 0,
        range_max: 65535,
    };
    let (ow, oh) = (32usize, 10usize);
    let mut table: Vec<u16> = vec![0; 65536];
    table.iter_mut().enumerate().skip(1).for_each(|(d, v)| *v = (1_000_000 / d).min(65535) as u16);
    let view = |d: *mut u8, w: usize, h: usize, e: Elem| DaiImage {
        data: d,
        stride: (w * if e == Elem::U8 { 1 } else { 2 }) as i64,
        width: w as i32,
        height: h as i32,
        elem: e as u8,
        channels: 1,
        reserved: [0; 6],
    };
    let mut acc = vec![500u16; ow * oh];
    let mut hist = vec![0x55u8; ow * oh];
    let mut acc2 = vec![0u16; ow * oh];
    let mut hist2 = vec![0u8; ow * oh];
    let mut out = vec![0u16; ow * oh];
    let mut depth = vec![0u16; ow * oh];
    let im = [
        view(disp.as_mut_ptr() as *mut u8, w, h, Elem::U16),
        view(refb.as_mut_ptr(), w, h, Elem::U8),
        view(out.as_mut_ptr() as *mut u8, ow, oh, Elem::U16),
        view(depth.as_mut_ptr() as *mut u8, ow, oh, Elem::U16),
        view(acc.as_mut_ptr() as *mut u8, ow, oh, Elem::U16),
        view(hist.as_mut_ptr(), ow, oh, Elem::U8),
        view(acc2.as_mut_ptr() as *mut u8, ow, oh, Elem::U16),
        view(hist2.as_mut_ptr(), ow, oh, Elem::U8),
    ];
    if run(c, &p, &im, &[0; IMAGES], Some((&table, 0))).is_err() {
        return Ok(false);
    }
    let mut cpu = disp.clone();
    for (v, b) in cpu.iter_mut().zip(&refb) {
        if (*b as i32) < p.bright_min || *b as i32 > p.bright_max {
            *v = 0;
        }
        *v = v.wrapping_mul(p.scale as u16);
    }
    let mut med = vec![0u16; w * h];
    let cv = |d: &mut [u16], w: usize, h: usize| view(d.as_mut_ptr() as *mut u8, w, h, Elem::U16);
    let mut dec = vec![0u16; ow * oh];
    let mut cacc = vec![500u16; ow * oh];
    let mut chist = vec![0x55u8; ow * oh];
    let mut work = vec![0u8; 1 << 16];
    let good = unsafe {
        dai_filter_median(&cv(&mut cpu, w, h), &cv(&mut med, w, h), 5) == 0
            && dai_depth_decimate(&cv(&mut med, w, h), &cv(&mut dec, ow, oh), 2, 1) == 0
            && dai_region_filter_speckles(
                &DaiImage { elem: Elem::S16 as u8, ..cv(&mut dec, ow, oh) },
                p.speckle_range,
                p.speckle_diff,
                work.as_mut_ptr(),
                work.len() as u64,
            ) == 0
            && dai_depth_spatial_filter(&cv(&mut dec, ow, oh), 0.5, 60, 1, 2) == 0
            && dai_depth_temporal_filter(&cv(&mut dec, ow, oh), &cv(&mut cacc, ow, oh), &view(chist.as_mut_ptr(), ow, oh, Elem::U8), 0.4, 60, 3, 2) == 0
    };
    let cdepth: Vec<u16> = dec.iter().map(|&d| table[d as usize]).collect();
    Ok(good && out == dec && depth == cdepth && acc2 == cacc && hist2 == chist)
}
