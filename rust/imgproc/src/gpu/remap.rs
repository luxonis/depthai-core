// Ported from OpenCV 4.11.0 modules/imgproc/src/imgwarp.cpp, license: notices/opencv-derived-LICENSE

use super::memory::{Chain, Dir};
use super::planes::FAMILY;
use super::runtime::{Arg, Ctx};
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Elem, Error, Result};
use crate::interp::bilinear;
use crate::num::cv_round;
use crate::warp::coords::affine_inverse;

const AB_BITS: u32 = 10;
const AB_SCALE: f64 = (1 << AB_BITS) as f64;
const ROUND_DELTA: i32 = 16;
const MAX_SIDE: i32 = i16::MAX as i32 - 1;

fn weights(c: &mut Ctx) -> Result<super::cl::Handle> {
    c.constant("bilinear", || bilinear().i.iter().flat_map(|w| w.iter().flat_map(|v| v.to_ne_bytes())).collect())
}

fn weights_f(c: &mut Ctx) -> Result<super::cl::Handle> {
    c.constant("bilinear_f", || bilinear().f.iter().flat_map(|w| w.iter().flat_map(|v| v.to_ne_bytes())).collect())
}

pub fn affine_tables(m: &[f64; 6], dw: usize, dh: usize) -> Vec<i32> {
    let mut t = vec![0i32; 2 * dw + 2 * dh];
    for x in 0..dw {
        t[x] = cv_round(m[0] * x as f64 * AB_SCALE);
        t[dw + x] = cv_round(m[3] * x as f64 * AB_SCALE);
    }
    for y in 0..dh {
        t[2 * dw + y] = cv_round((m[1] * y as f64 + m[2]) * AB_SCALE).wrapping_add(ROUND_DELTA);
        t[2 * dw + dh + y] = cv_round((m[4] * y as f64 + m[5]) * AB_SCALE).wrapping_add(ROUND_DELTA);
    }
    t
}

pub(super) fn plane_pair(s: &DaiImage, d: &DaiImage) -> Result<(Elem, usize)> {
    let cn = s.channels as usize;
    let elem = Elem::from_u8(s.elem).ok_or(Error::Type)?;
    match (elem, cn) {
        (Elem::U8, 1..=3) => {
            let (sp, dp) = (src::<u8>(s, cn)?, dst::<u8>(d, cn)?);
            if s.stride < 0 && s.height > 1 {
                return Err(Error::Stride);
            }
            no_overlap(&[dp.byte_range()], &[sp.byte_range()])?;
        }
        (Elem::U16, 1) => {
            let (sp, dp) = (src::<u16>(s, 1)?, dst::<u16>(d, 1)?);
            if s.stride < 0 && s.height > 1 {
                return Err(Error::Stride);
            }
            no_overlap(&[dp.byte_range()], &[sp.byte_range()])?;
        }
        _ => return Err(Error::Type),
    }
    Ok((elem, cn))
}

fn source_args(c: &mut Ctx, ch: &mut Chain, s: &DaiImage, sbuf: u64) -> Result<[Arg<'static>; 5]> {
    let b = ch.bind(c, s, sbuf, Dir::Read)?;
    Ok([Arg::Mem(b.mem), Arg::I32(b.off), Arg::I32(b.stride), Arg::I32(s.width), Arg::I32(s.height)])
}

pub fn check_remap(s: &DaiImage, d: &DaiImage, xy: &DaiImage, fr: &DaiImage) -> Result<(Elem, usize)> {
    let kind = plane_pair(s, d)?;
    let (m, a) = (src::<i16>(xy, 2)?, src::<u16>(fr, 1)?);
    require(m.width() == d.width as usize && m.height() == d.height as usize && a.width() == m.width() && a.height() == m.height())?;
    Ok(kind)
}

#[allow(clippy::too_many_arguments, reason = "one view and one handle per image")]
pub fn enqueue_remap(
    c: &mut Ctx,
    ch: &mut Chain,
    s: &DaiImage,
    sbuf: u64,
    d: &DaiImage,
    dbuf: u64,
    xy: &DaiImage,
    xybuf: u64,
    fr: &DaiImage,
    frbuf: u64,
    bval: u32,
) -> Result {
    let (elem, cn) = check_remap(s, d, xy, fr)?;
    let wt = if elem == Elem::U16 { weights_f(c)? } else { weights(c)? };
    let [a0, a1, a2, a3, a4] = source_args(c, ch, s, sbuf)?;
    let (xb, fb, db) = (ch.bind(c, xy, xybuf, Dir::Read)?, ch.bind(c, fr, frbuf, Dir::Read)?, ch.bind(c, d, dbuf, Dir::Write)?);
    let args = [
        a0,
        a1,
        a2,
        a3,
        a4,
        Arg::Mem(xb.mem),
        Arg::I32(xb.off),
        Arg::I32(xb.stride),
        Arg::Mem(fb.mem),
        Arg::I32(fb.off),
        Arg::I32(fb.stride),
        Arg::Mem(db.mem),
        Arg::I32(db.off),
        Arg::I32(db.stride),
        Arg::I32(d.width),
        Arg::I32(d.height),
        Arg::Mem(wt),
        Arg::U32(bval),
    ];
    let kernel = if elem == Elem::U16 {
        "remap_linear_u16_c1"
    } else {
        ["remap_linear_u8_c1", "remap_linear_u8_c2", "remap_linear_u8_c3"][cn - 1]
    };
    c.run(&FAMILY, kernel, &args, [d.width as usize, d.height as usize])
}

pub fn check_warp(s: &DaiImage, d: &DaiImage, tables: &[i32]) -> Result<(Elem, usize)> {
    let kind = plane_pair(s, d)?;
    require(tables.len() == 2 * d.width as usize + 2 * d.height as usize)?;
    if s.width.max(s.height).max(d.width).max(d.height) > MAX_SIDE {
        return Err(Error::Size);
    }
    Ok(kind)
}

#[allow(clippy::too_many_arguments, reason = "one view and one handle per image")]
pub fn enqueue_warp(c: &mut Ctx, ch: &mut Chain, s: &DaiImage, sbuf: u64, d: &DaiImage, dbuf: u64, tables: &[i32], tbuf: u64, bval: u32) -> Result {
    let (elem, cn) = check_warp(s, d, tables)?;
    let wt = if elem == Elem::U16 { weights_f(c)? } else { weights(c)? };
    let [a0, a1, a2, a3, a4] = source_args(c, ch, s, sbuf)?;
    let t = ch.table(c, unsafe { std::slice::from_raw_parts(tables.as_ptr() as *const u8, std::mem::size_of_val(tables)) }, tbuf)?;
    let db = ch.bind(c, d, dbuf, Dir::Write)?;
    let args = [
        a0,
        a1,
        a2,
        a3,
        a4,
        Arg::Mem(t),
        Arg::Mem(db.mem),
        Arg::I32(db.off),
        Arg::I32(db.stride),
        Arg::I32(d.width),
        Arg::I32(d.height),
        Arg::Mem(wt),
        Arg::U32(bval),
    ];
    let kernel = if elem == Elem::U16 {
        "warp_affine_u16_c1"
    } else {
        ["warp_affine_u8_c1", "warp_affine_u8_c2", "warp_affine_u8_c3"][cn - 1]
    };
    c.run(&FAMILY, kernel, &args, [d.width as usize, d.height as usize])
}

export! {
    fn dai_gpu_affine_tables(m: *const f64, dst_w: i32, dst_h: i32, out: *mut i32) {
        if m.is_null() || out.is_null() {
            return Err(Error::Null);
        }
        if dst_w <= 0 || dst_h <= 0 {
            return Err(Error::Size);
        }
        let mut v = [0.0; 6];
        unsafe { std::ptr::copy_nonoverlapping(m, v.as_mut_ptr(), 6) };
        let t = affine_tables(&affine_inverse(v), dst_w as usize, dst_h as usize);
        unsafe { std::ptr::copy_nonoverlapping(t.as_ptr(), out, t.len()) };
        Ok(())
    }
}
