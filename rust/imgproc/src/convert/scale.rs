// Ported from OpenCV 4.11.0 modules/core/src/convert.simd.hpp, modules/core/src/convert_scale.simd.hpp, modules/core/src/convert.dispatch.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{channels, dst, elem, export, no_overlap, require, src, DaiImage, Elem, Error, Pixel, Result};
use crate::num::{SaturateCast, F16};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

use super::fast;

#[cfg(target_arch = "aarch64")]
const NS_PER_ELEM: f64 = 0.5;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_ELEM: f64 = 0.15;

#[derive(Clone, Copy)]
enum Op {
    Copy,
    SwapCopy,
    Cast,
    Scale(f32, f32),
}

type Args = (*const DaiImage, *const DaiImage, usize, Op, bool);

export! {
    fn dai_convert_scale(src_img: *const DaiImage, dst_img: *const DaiImage, alpha: f64, beta: f64, reverse: i32) {
        let (se, de, ch) = (elem(src_img)?, elem(dst_img)?, channels(src_img)?);
        let reverse = match reverse {
            0 => false,
            1 if ch == 3 && matches!(de, Elem::U8 | Elem::U16 | Elem::F16) => true,
            1 => return Err(Error::Type),
            _ => return Err(Error::Arg),
        };
        let no_scale = (alpha - 1.0).abs() < f64::EPSILON && beta.abs() < f64::EPSILON;
        if !no_scale && (se == Elem::F64 || (se == Elem::S32 && de == Elem::S32)) {
            return Err(Error::Type);
        }
        let op = match (no_scale, se == de, reverse) {
            (true, true, false) => Op::Copy,
            (true, true, true) => Op::SwapCopy,
            (true, false, _) => Op::Cast,
            (false, _, _) => Op::Scale(alpha as f32, beta as f32),
        };
        let args = (src_img, dst_img, ch, op, reverse);
        match se {
            Elem::U8 => to_dst::<u8>(de, args),
            Elem::S8 => to_dst::<i8>(de, args),
            Elem::U16 => to_dst::<u16>(de, args),
            Elem::S16 => to_dst::<i16>(de, args),
            Elem::F16 => to_dst::<F16>(de, args),
            Elem::S32 => to_dst::<i32>(de, args),
            Elem::F32 => to_dst::<f32>(de, args),
            Elem::F64 => to_dst::<f64>(de, args),
        }
    }
}

fn to_dst<S>(de: Elem, args: Args) -> Result
where
    S: Pixel + SaturateCast<u8> + SaturateCast<u16> + SaturateCast<F16> + SaturateCast<i32> + SaturateCast<f32>,
{
    match de {
        Elem::U8 => run::<S, u8>(args),
        Elem::U16 => run::<S, u16>(args),
        Elem::F16 => run::<S, F16>(args),
        Elem::S32 => run::<S, i32>(args),
        Elem::F32 => run::<S, f32>(args),
        _ => Err(Error::Type),
    }
}

fn run<S, D>((s, d, ch, op, reverse): Args) -> Result
where
    S: Pixel + SaturateCast<D> + SaturateCast<f32>,
    D: Pixel,
    f32: SaturateCast<D>,
{
    let (s, mut d) = (src::<S>(s, ch)?, dst::<D>(d, ch)?);
    require(s.width() == d.width() && s.height() == d.height())?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    convert(s, &mut d, op, reverse);
    Ok(())
}

fn convert<S, D>(s: Plane<S>, d: &mut PlaneMut<D>, op: Op, reverse: bool)
where
    S: Pixel + SaturateCast<D> + SaturateCast<f32>,
    D: Pixel,
    f32: SaturateCast<D>,
{
    let elems = d.width() * d.height() * d.channels();
    let bytes = elems * (std::mem::size_of::<S>() + std::mem::size_of::<D>());
    let work_ns = elems as f64 * NS_PER_ELEM;
    let work_ns = if reverse && !matches!(op, Op::SwapCopy) { work_ns } else { par::serial(work_ns) };
    let post_reverse = reverse && !matches!(op, Op::SwapCopy);
    par::rows_mem_mut(d, 1, work_ns, bytes, |mut band, r| {
        for y in 0..band.height() {
            let (i, o) = (s.row(r.start + y), band.row_mut(y));
            convert_row(i, o, op);
            if post_reverse {
                per_frame_level::<S, D, _>(
                    #[inline(always)]
                    || o.chunks_exact_mut(3).for_each(|p| p.swap(0, 2)),
                );
            }
        }
    });
}

#[inline(always)]
fn convert_row<S, D>(i: &[S], o: &mut [D], op: Op)
where
    S: Pixel + SaturateCast<D> + SaturateCast<f32>,
    D: Pixel,
    f32: SaturateCast<D>,
{
    match op {
        Op::Copy => o.copy_from_slice(unsafe_same(i)),
        Op::SwapCopy if S::ELEM == Elem::U8 => {
            let s = unsafe { std::slice::from_raw_parts(i.as_ptr() as *const u8, i.len()) };
            let d = unsafe { std::slice::from_raw_parts_mut(o.as_mut_ptr() as *mut u8, o.len()) };
            crate::color::chmove::swap3_row(s, d);
        }
        Op::SwapCopy => {
            for (p, q) in unsafe_same::<S, D>(i).chunks_exact(3).zip(o.chunks_exact_mut(3)) {
                (q[0], q[1], q[2]) = (p[2], p[1], p[0]);
            }
        }
        Op::Cast if fast_pair::<S, D>() => scale32_fast(i, o, 1.0, 0.0),
        Op::Scale(a, b) if fast_pair::<S, D>() => scale32_fast(i, o, a, b),
        Op::Cast if half_pair::<S, D>() => cast_half(i, o),
        Op::Cast if S::ELEM == Elem::U8 && D::ELEM == Elem::F16 => per_frame_level::<S, D, _>(
            #[inline(always)]
            || {
                let mut f = [0f32; 256];
                for (i, o) in i.chunks(256).zip(o.chunks_mut(256)) {
                    let f = &mut f[..i.len()];
                    f.iter_mut().zip(i).for_each(|(f, &v)| *f = v.sat());
                    cast_half(f, o);
                }
            },
        ),
        Op::Cast => per_frame_level::<S, D, _>(
            #[inline(always)]
            || cast_row(i, o),
        ),
        Op::Scale(a, b) => per_frame_level::<S, D, _>(
            #[inline(always)]
            || scale32_row(i, o, a, b),
        ),
    }
}

#[inline(always)]
fn per_frame<S: Pixel, D: Pixel>() -> bool {
    let frame = |e: Elem| matches!(e, Elem::U8 | Elem::U16 | Elem::F16 | Elem::F32);
    frame(S::ELEM) && frame(D::ELEM)
}

#[inline(always)]
fn per_frame_level<S: Pixel, D: Pixel, R>(f: impl FnOnce() -> R) -> R {
    if per_frame::<S, D>() {
        simd::dispatch(f)
    } else {
        f()
    }
}

#[inline(always)]
fn fast_pair<S: Pixel, D: Pixel>() -> bool {
    S::ELEM == Elem::F32 && matches!(D::ELEM, Elem::U8 | Elem::U16)
}

#[inline(always)]
fn scale32_fast<S: SaturateCast<f32> + Copy, D: Pixel>(i: &[S], o: &mut [D], a: f32, b: f32)
where
    f32: SaturateCast<D>,
{
    let bytes = std::mem::size_of_val(o);
    let (fi, ob) = unsafe { (std::slice::from_raw_parts(i.as_ptr() as *const f32, i.len()), std::slice::from_raw_parts_mut(o.as_mut_ptr() as *mut u8, bytes)) };
    let done = if D::ELEM == Elem::U16 { fast::f32_to_int::<true>(fi, ob, a, b) } else { fast::f32_to_int::<false>(fi, ob, a, b) };
    scale32_row(&i[done..], &mut o[done..], a, b);
}

#[inline(always)]
fn half_pair<S: Pixel, D: Pixel>() -> bool {
    matches!((S::ELEM, D::ELEM), (Elem::F16, Elem::F32) | (Elem::F32, Elem::F16))
}

#[inline(always)]
fn cast_half<S: SaturateCast<D> + Pixel, D: Pixel>(i: &[S], o: &mut [D]) {
    let done = if S::ELEM == Elem::F16 {
        unsafe {
            fast::f16_to_f32(std::slice::from_raw_parts(i.as_ptr() as *const u16, i.len()), std::slice::from_raw_parts_mut(o.as_mut_ptr() as *mut f32, o.len()))
        }
    } else {
        unsafe {
            fast::f32_to_f16(std::slice::from_raw_parts(i.as_ptr() as *const f32, i.len()), std::slice::from_raw_parts_mut(o.as_mut_ptr() as *mut u16, o.len()))
        }
    };
    cast_row(&i[done..], &mut o[done..]);
}

#[inline(always)]
fn unsafe_same<S: Pixel, D: Pixel>(i: &[S]) -> &[D] {
    assert!(S::ELEM == D::ELEM);
    unsafe { std::slice::from_raw_parts(i.as_ptr() as *const D, i.len()) }
}

#[inline(always)]
fn cast_row<S: SaturateCast<D> + Copy, D>(i: &[S], o: &mut [D]) {
    for (o, &v) in o.iter_mut().zip(i) {
        *o = v.sat();
    }
}

#[inline(always)]
fn scale32_row<S: SaturateCast<f32> + Copy, D>(i: &[S], o: &mut [D], a: f32, b: f32)
where
    f32: SaturateCast<D>,
{
    for (o, &v) in o.iter_mut().zip(i) {
        let v: f32 = v.sat();
        *o = (v * a + b).sat();
    }
}
