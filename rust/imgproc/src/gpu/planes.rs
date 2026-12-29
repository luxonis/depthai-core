use super::memory::Chain;
use super::remap::{affine_tables, check_remap, check_warp, enqueue_remap, enqueue_warp};
use super::resize::{check_resize, enqueue_resize_checked};
use super::runtime::{Ctx, Family};
use super::{gpu_call, handle_at, test_view, with_chain};
use crate::abi::{export, DaiImage, Elem, Error, Result};
use crate::remap::dai_remap_linear;

pub static FAMILY: Family = Family::new("planes", concat!(include_str!("cl/remap.cl"), include_str!("cl/resize.cl")), probe);

enum Op<'a> {
    Warp { tables: &'a [i32], tbuf: u64 },
    Remap { xy: DaiImage, xybuf: u64, fr: DaiImage, frbuf: u64 },
    Resize { plan: &'a [u32], pbuf: u64 },
}

struct Plane<'a> {
    s: DaiImage,
    sbuf: u64,
    d: DaiImage,
    dbuf: u64,
    bval: u32,
    ox: i32,
    oy: i32,
    op: Op<'a>,
}

fn at<T: Copy>(p: *const T, i: usize) -> Result<T> {
    if p.is_null() {
        return Err(Error::Null);
    }
    Ok(unsafe { p.add(i).read_unaligned() })
}

fn slice_at<'a, T>(addr: u64, len: u32) -> Result<&'a [T]> {
    if addr == 0 {
        return Err(Error::Null);
    }
    Ok(unsafe { std::slice::from_raw_parts(addr as usize as *const T, len as usize) })
}

fn border_value(elem: u8, v: [f64; 4]) -> u32 {
    use crate::num::SaturateCast;
    if elem == Elem::U16 as u8 {
        SaturateCast::<u16>::sat(v[0]) as u32
    } else {
        v.iter().enumerate().fold(0u32, |a, (k, &x)| a | ((SaturateCast::<u8>::sat(x) as u32) << (8 * k)))
    }
}

enum CheckedOp<'a> {
    Warp { tables: &'a [i32], tbuf: u64 },
    Remap { xy: DaiImage, xybuf: u64, fr: DaiImage, frbuf: u64 },
    Resize { plan: &'a [u32], pbuf: u64, parsed: crate::resize::plan::PlanRef<'a>, kernel: &'static str, tile: [usize; 2] },
}

fn check<'a>(p: &Plane<'a>) -> Result<CheckedOp<'a>> {
    match &p.op {
        Op::Warp { tables, tbuf } => {
            check_warp(&p.s, &p.d, tables)?;
            Ok(CheckedOp::Warp { tables, tbuf: *tbuf })
        }
        Op::Remap { xy, xybuf, fr, frbuf } => {
            check_remap(&p.s, &p.d, xy, fr)?;
            Ok(CheckedOp::Remap { xy: *xy, xybuf: *xybuf, fr: *fr, frbuf: *frbuf })
        }
        Op::Resize { plan, pbuf } => {
            let (parsed, kernel, tile) = check_resize(&p.s, &p.d, plan, p.ox, p.oy)?;
            Ok(CheckedOp::Resize { plan, pbuf: *pbuf, parsed, kernel, tile })
        }
    }
}

fn enqueue(c: &mut Ctx, ch: &mut Chain, p: &Plane, op: &CheckedOp) -> Result {
    match op {
        CheckedOp::Warp { tables, tbuf } => enqueue_warp(c, ch, &p.s, p.sbuf, &p.d, p.dbuf, tables, *tbuf, p.bval),
        CheckedOp::Remap { xy, xybuf, fr, frbuf } => enqueue_remap(c, ch, &p.s, p.sbuf, &p.d, p.dbuf, xy, *xybuf, fr, *frbuf, p.bval),
        CheckedOp::Resize { plan, pbuf, parsed, kernel, tile } => {
            enqueue_resize_checked(c, ch, &p.s, p.sbuf, &p.d, p.dbuf, plan, *pbuf, p.ox, p.oy, p.bval, *parsed, kernel, *tile)
        }
    }
}

export! {
    fn dai_gpu_warmup_planes(ready: *mut i32) {
        if ready.is_null() {
            return Err(Error::Null);
        }
        let ok = gpu_call(|c| c.ensure(&FAMILY).then_some(()).ok_or(Error::Gpu)).is_ok();
        unsafe { *ready = ok as i32 };
        Ok(())
    }

    fn dai_gpu_planes(count: i32, kinds: *const i32, srcs: *const DaiImage, src_bufs: *const u64, dsts: *const DaiImage, dst_bufs: *const u64,
                      maps: *const DaiImage, map_bufs: *const u64, aux: *const u64, aux_lens: *const u32, aux_bufs: *const u64,
                      values: *const f64, dst_offsets: *const i32) {
        if count < 1 {
            return Err(Error::Arg);
        }
        let n = count as usize;
        let read_plane = |i: usize| -> Result<Plane<'_>> {
            let op = match at(kinds, i)? {
                0 => Op::Warp { tables: slice_at(at(aux, i)?, at(aux_lens, i)?)?, tbuf: handle_at(aux_bufs, i) },
                1 => Op::Remap { xy: at(maps, 2 * i)?, xybuf: handle_at(map_bufs, 2 * i), fr: at(maps, 2 * i + 1)?, frbuf: handle_at(map_bufs, 2 * i + 1) },
                2 => Op::Resize { plan: slice_at(at(aux, i)?, at(aux_lens, i)?)?, pbuf: handle_at(aux_bufs, i) },
                _ => return Err(Error::Arg),
            };
            let s = at(srcs, i)?;
            let bval = border_value(s.elem, [at(values, 4 * i)?, at(values, 4 * i + 1)?, at(values, 4 * i + 2)?, at(values, 4 * i + 3)?]);
            let (ox, oy) = if dst_offsets.is_null() { (0, 0) } else { (at(dst_offsets, 2 * i)?, at(dst_offsets, 2 * i + 1)?) };
            Ok(Plane { s, sbuf: handle_at(src_bufs, i), d: at(dsts, i)?, dbuf: handle_at(dst_bufs, i), bval, ox, oy, op })
        };
        let run_batch = |planes: &[Plane<'_>]| -> Result {
            gpu_call(|c| {
                if planes.len() <= 4 {
                    let mut checked: [Option<CheckedOp>; 4] = [None, None, None, None];
                    for (i, p) in planes.iter().enumerate() {
                        checked[i] = Some(check(p)?);
                    }
                    return with_chain(c, &FAMILY, |c, ch| {
                        planes.iter().enumerate().try_for_each(|(i, p)| enqueue(c, ch, p, checked[i].as_ref().unwrap()))
                    });
                }
                let checked: Vec<CheckedOp> = planes.iter().map(check).collect::<Result<_>>()?;
                with_chain(c, &FAMILY, |c, ch| planes.iter().zip(&checked).try_for_each(|(p, op)| enqueue(c, ch, p, op)))
            })
        };
        if n <= 4 {
            let mut stack: [Option<Plane>; 4] = [None, None, None, None];
            for (i, slot) in stack.iter_mut().enumerate().take(n) {
                *slot = Some(read_plane(i)?);
            }
            return match stack {
                [Some(p0), None, None, None] => run_batch(&[p0]),
                [Some(p0), Some(p1), None, None] => run_batch(&[p0, p1]),
                [Some(p0), Some(p1), Some(p2), None] => run_batch(&[p0, p1, p2]),
                [Some(p0), Some(p1), Some(p2), Some(p3)] => run_batch(&[p0, p1, p2, p3]),
                _ => unreachable!(),
            };
        }
        let mut planes = Vec::with_capacity(n);
        for i in 0..n {
            planes.push(read_plane(i)?);
        }
        run_batch(&planes)
    }
}

fn probe(c: &mut Ctx) -> Result<bool> {
    let values = [40.0, 250.0, 7.0, 0.0];
    let bval = border_value(Elem::U8 as u8, values);
    let (w, h) = (6usize, 4usize);
    let tables = affine_tables(&[0.9, 0.1, 1.5, -0.2, 1.1, -0.7], w, h);
    let mut wxy = vec![0i16; 2 * w * h];
    let mut wfr = vec![0u16; w * h];
    for y in 0..h {
        for x in 0..w {
            let ex = tables[2 * w + y].wrapping_add(tables[x]) >> 5;
            let ey = tables[2 * w + h + y].wrapping_add(tables[w + x]) >> 5;
            wxy[2 * (y * w + x)] = (ex >> 5).clamp(-32768, 32767) as i16;
            wxy[2 * (y * w + x) + 1] = (ey >> 5).clamp(-32768, 32767) as i16;
            wfr[y * w + x] = (((ey & 31) << 5) | (ex & 31)) as u16;
        }
    }
    let mut xy: Vec<i16> = (0..2 * w * h).map(|i| ((i * 5) % 13) as i16 - 3).collect();
    let mut fr: Vec<u16> = (0..w * h).map(|i| (i * 97 % 1024) as u16).collect();
    let (xv, fv) = (test_view(&mut xy, w, h, Elem::S16, 2), test_view(&mut fr, w, h, Elem::U16, 1));
    let (wxv, wfv) = (test_view(&mut wxy, w, h, Elem::S16, 2), test_view(&mut wfr, w, h, Elem::U16, 1));
    let mut good = true;
    for cn in [1u8, 3] {
        let mut s: Vec<u8> = (0..7 * 5 * cn as usize).map(|i| ((i * 37 + 11) % 256) as u8).collect();
        let sv = test_view(&mut s, 7, 5, Elem::U8, cn);
        for warp in [true, false] {
            let (mut cpu, mut gpu) = (vec![0u8; w * h * cn as usize], vec![0u8; w * h * cn as usize]);
            let (cv, gv) = (test_view(&mut cpu, w, h, Elem::U8, cn), test_view(&mut gpu, w, h, Elem::U8, cn));
            let (mxy, mfr) = if warp { (&wxv, &wfv) } else { (&xv, &fv) };
            let cpu_status = unsafe { dai_remap_linear(&sv, &cv, mxy, mfr, 0, values.as_ptr()) };
            let r = with_chain(c, &FAMILY, |c, ch| {
                if warp {
                    enqueue_warp(c, ch, &sv, 0, &gv, 0, &tables, 0, bval)
                } else {
                    enqueue_remap(c, ch, &sv, 0, &gv, 0, &xv, 0, &fv, 0, bval)
                }
            });
            good &= cpu_status == 0 && r.is_ok() && cpu == gpu;
        }
    }
    let u16_values = [40123.0, 0.0, 0.0, 0.0];
    let u16_bval = border_value(Elem::U16 as u8, u16_values);
    let mut s16: Vec<u16> = (0..7 * 5).map(|i| ((i * 1997 + 131) % 65536) as u16).collect();
    let sv16 = test_view(&mut s16, 7, 5, Elem::U16, 1);
    for warp in [true, false] {
        let (mut cpu, mut gpu) = (vec![0u16; w * h], vec![0u16; w * h]);
        let (cv, gv) = (test_view(&mut cpu, w, h, Elem::U16, 1), test_view(&mut gpu, w, h, Elem::U16, 1));
        let (mxy, mfr) = if warp { (&wxv, &wfv) } else { (&xv, &fv) };
        let cpu_status = unsafe { dai_remap_linear(&sv16, &cv, mxy, mfr, 0, u16_values.as_ptr()) };
        let r = with_chain(c, &FAMILY, |c, ch| {
            if warp {
                enqueue_warp(c, ch, &sv16, 0, &gv, 0, &tables, 0, u16_bval)
            } else {
                enqueue_remap(c, ch, &sv16, 0, &gv, 0, &xv, 0, &fv, 0, u16_bval)
            }
        });
        good &= cpu_status == 0 && r.is_ok() && cpu == gpu;
    }
    Ok(good && super::resize::probe(c)?)
}
