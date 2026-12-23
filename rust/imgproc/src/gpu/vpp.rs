#![allow(clippy::too_many_arguments, reason = "kernel arguments")]

use super::cl::Handle;
use super::memory::{Bound, Dir};
use super::runtime::{Arg, Ctx, Family};
use super::{gpu_call, test_view, with_chain};
use crate::abi::{export, header, DaiImage, Elem, Error, Result};
use crate::filter::sobel::Kernels;

pub static FAMILY: Family = Family::new("vpp", include_str!("cl/vpp.cl"), probe);

fn sobel_taps(ksize: i32) -> Option<([i32; 36], [i32; 4])> {
    if ksize > 9 || (ksize > 0 && ksize % 2 == 0) {
        return None;
    }
    let (x, y) = (Kernels::new(1, 0, ksize), Kernels::new(0, 1, ksize));
    let all = [(&x.kx, x.nx), (&x.ky, x.ny), (&y.kx, y.nx), (&y.ky, y.ny)];
    let mut t = [0i32; 36];
    for (i, (k, n)) in all.iter().enumerate() {
        t[9 * i..9 * i + n].copy_from_slice(&k[..*n]);
    }
    Some((t, all.map(|(_, n)| n as i32)))
}

fn is(i: &DaiImage, e: Elem, w: i32, h: i32) -> bool {
    !i.data.is_null() && i.elem == e as u8 && i.channels == 1 && i.width == w && i.height == h && w > 0 && h > 0
}

fn enqueue_sobel(c: &mut Ctx, src: Bound, (w, h): (i32, i32), ksize: i32, mask: Bound, tthr: f32, conf: Option<Bound>, cthr: f32) -> Result {
    let (t, n) = sobel_taps(ksize).ok_or(Error::Gpu)?;
    let key = match ksize {
        ..=0 => "scharr",
        1 => "sobel1",
        3 => "sobel3",
        5 => "sobel5",
        7 => "sobel7",
        _ => "sobel9",
    };
    let tb = c.constant(key, || t.iter().flat_map(|v| v.to_ne_bytes()).collect())?;
    let name = match (n[0], n[1]) {
        (3, 1) => "v_sobel1",
        (3, 3) => "v_sobel3",
        (5, _) => "v_sobel5",
        (7, _) => "v_sobel7",
        _ => "v_sobel9",
    };
    if c.kernel(&FAMILY, name)?.1 < 256 {
        return Err(Error::Gpu);
    }
    let (ta, ca) = (tthr.to_ne_bytes(), cthr.to_ne_bytes());
    let cb = conf.unwrap_or(src);
    let args = [
        Arg::Mem(src.mem),
        Arg::I32(src.off),
        Arg::I32(src.stride),
        Arg::I32(w),
        Arg::I32(h),
        Arg::Mem(tb),
        Arg::Bytes(&ta),
        Arg::Mem(cb.mem),
        Arg::I32(cb.off),
        Arg::I32(cb.stride),
        Arg::I32(conf.is_some() as i32),
        Arg::Bytes(&ca),
        Arg::Mem(mask.mem),
        Arg::I32(mask.off),
        Arg::I32(mask.stride),
    ];
    let g = [(w as usize).div_ceil(32) * 32, (h as usize).div_ceil(8) * 8];
    c.run_local(&FAMILY, name, &args, g, Some([32, 8]))
}

fn enqueue_morph(c: &mut Ctx, src: Bound, dst: Bound, (w, h): (i32, i32), order: [bool; 2], passes: usize) -> Result {
    let tight = |m: Handle| Bound { mem: m, off: 0, stride: w };
    let bytes = w as usize * h as usize;
    let frames = [tight(c.scratch(2, bytes)?), tight(c.scratch(3, bytes)?)];
    let total = 2 * passes;
    let mut cur = src;
    for k in 1..=total {
        let d = if k == total { dst } else { frames[k % 2] };
        let args = [
            Arg::Mem(cur.mem),
            Arg::I32(cur.off),
            Arg::I32(cur.stride),
            Arg::Mem(d.mem),
            Arg::I32(d.off),
            Arg::I32(d.stride),
            Arg::I32(w),
            Arg::I32(h),
            Arg::I32(order[(k - 1) / passes] as i32),
        ];
        c.run(&FAMILY, "v_morph", &args, [(w as usize).div_ceil(8), h as usize])?;
        cur = d;
    }
    Ok(())
}

fn mask(c: &mut Ctx, im: &DaiImage, ib: u64, conf: Option<(&DaiImage, u64)>, out: &DaiImage, ob: u64, ksize: i32, tthr: f32, cthr: f32, morph: i32) -> Result {
    let (w, h) = (im.width, im.height);
    with_chain(c, &FAMILY, |c, ch| {
        let src = ch.bind(c, im, ib, Dir::Read)?;
        let cb = match conf {
            Some((cv, cbuf)) => Some(ch.bind(c, cv, cbuf, Dir::Read)?),
            None => None,
        };
        let o = ch.bind(c, out, ob, Dir::Write)?;
        if morph < 0 {
            return enqueue_sobel(c, src, (w, h), ksize, o, tthr, cb, cthr);
        }
        let first = Bound { mem: c.scratch(0, w as usize * h as usize)?, off: 0, stride: w };
        enqueue_sobel(c, src, (w, h), ksize, first, tthr, cb, cthr)?;
        let close = (morph as usize).min((w + h) as usize);
        let closed = if close == 0 {
            first
        } else {
            let mid = Bound { mem: c.scratch(1, w as usize * h as usize)?, off: 0, stride: w };
            enqueue_morph(c, first, mid, (w, h), [true, false], close)?;
            mid
        };
        enqueue_morph(c, closed, o, (w, h), [false, true], ((morph / 2).max(1) as usize).min((w + h) as usize))
    })
}

export! {
    fn dai_gpu_vpp_mask(img: *const DaiImage, img_buf: u64, conf: *const DaiImage, conf_buf: u64, mask_img: *const DaiImage, mask_buf: u64, ksize: i32,
                        texture_thr: f64, confidence_thr: f64, morph_iterations: i32) {
        let (i, o) = (header(img)?, header(mask_img)?);
        let (w, h) = (i.width, i.height);
        if !is(&i, Elem::U8, w, h) || !is(&o, Elem::U8, w, h) {
            return Err(Error::Size);
        }
        let cv = if conf.is_null() { None } else { Some(header(conf)?) };
        if let Some(c) = &cv {
            if !is(c, Elem::F32, w, h) {
                return Err(Error::Size);
            }
        }
        if !(ksize <= 0 || (ksize % 2 == 1 && ksize <= 31)) {
            return Err(Error::Arg);
        }
        gpu_call(|c| mask(c, &i, img_buf, cv.as_ref().map(|v| (v, conf_buf)), &o, mask_buf, ksize, texture_thr as f32, confidence_thr as f32, morph_iterations))
    }
}

extern "C" {
    fn dai_filter_sobel_magnitude(src_img: *const DaiImage, dst_img: *const DaiImage, ksize: i32) -> i32;
    fn dai_filter_morph(src_img: *const DaiImage, dst_img: *const DaiImage, op: i32, shape: i32, iterations: i32) -> i32;
}

fn probe(c: &mut Ctx) -> Result<bool> {
    let (w, h) = (45usize, 19usize);
    let mut src: Vec<u8> = (0..w * h).map(|i| (((i * 2654435761) >> 13) & 255) as u8).collect();
    let mut conf: Vec<f32> = (0..w * h).map(|i| ((i * 7919) % 100) as f32).collect();
    let (sv, cv) = (test_view(&mut src, w, h, Elem::U8, 1), test_view(&mut conf, w, h, Elem::F32, 1));
    let mut good = true;
    for k in [3, 9] {
        let mut energy = vec![0f32; w * h];
        good &= unsafe { dai_filter_sobel_magnitude(&sv, &test_view(&mut energy, w, h, Elem::F32, 1), k) } == 0;
        let mut want: Vec<u8> = energy.iter().zip(&conf).map(|(&e, &q)| if e <= 300.0 && q > 40.0 { 255 } else { 0 }).collect();
        let mut closed = vec![0u8; w * h];
        let mut opened = vec![0u8; w * h];
        good &= unsafe {
            dai_filter_morph(&test_view(&mut want, w, h, Elem::U8, 1), &test_view(&mut closed, w, h, Elem::U8, 1), 3, 2, 2) == 0
                && dai_filter_morph(&test_view(&mut closed, w, h, Elem::U8, 1), &test_view(&mut opened, w, h, Elem::U8, 1), 2, 2, 1) == 0
        };
        let mut got = vec![0u8; w * h];
        let r = mask(c, &sv, 0, Some((&cv, 0)), &test_view(&mut got, w, h, Elem::U8, 1), 0, k, 300.0, 40.0, 2);
        good &= r.is_ok() && got == opened;
    }
    Ok(good)
}
