// Ported from OpenCV 4.11.0 modules/imgproc/src/pyramids.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error, Pixel, Result};
use crate::border::{self, Border};
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

#[cfg(target_arch = "aarch64")]
const NS_PER_VALUE: [f64; 2] = [2.1, 0.37];
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_VALUE: [f64; 2] = [2.3, 0.0];

export! {
    fn dai_filter_pyr_down(src_img: *const DaiImage, dst_img: *const DaiImage) {
        match src::<i16>(src_img, 3) {
            Ok(s) => down(&s, dst::<i16>(dst_img, 3)?, |d, y0| simd::dispatch_avx512(
                #[inline(always)]
                || down_rows_i16(&s, d, y0),
            )),
            Err(Error::Type) => {
                let s = src::<f32>(src_img, 1)?;
                down(&s, dst::<f32>(dst_img, 1)?, |d, y0| simd::dispatch(
                    #[inline(always)]
                    || down_rows_f32(&s, d, y0),
                ))
            }
            Err(e) => Err(e),
        }
    }

    fn dai_filter_pyr_up(src_img: *const DaiImage, dst_img: *const DaiImage) {
        up(src::<i16>(src_img, 3)?, dst::<i16>(dst_img, 3)?)
    }
}

fn down<T: Pixel>(s: &Plane<T>, mut d: PlaneMut<T>, rows: impl Fn(&mut PlaneMut<T>, usize) + Sync) -> Result {
    require(s.width() % 2 == 0 && d.width() == s.width() / 2 && d.height() == s.height().div_ceil(2))?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    let work = (d.width() * d.height() * s.channels()) as f64 * NS_PER_VALUE[0];
    par::rows_mut(&mut d, 1, work, |mut band, r| rows(&mut band, r.start));
    Ok(())
}

#[inline(always)]
fn down_rows_i16(s: &Plane<i16>, d: &mut PlaneMut<i16>, y0: usize) {
    let (sh, all) = (s.height() as i32, s.width() * 3);
    let mut sums = vec![0i32; all];
    let mut pad = vec![0i32; all + 12];
    for y in 0..d.height() {
        let r = |k: i32| &s.row(border::interpolate(2 * (y0 + y) as i32 + k, sh, Border::Reflect101) as usize)[..all];
        let (r0, r1, r2, r3, r4) = (r(-2), r(-1), r(0), r(1), r(2));
        for j in 0..all {
            sums[j] = r2[j] as i32 * 6 + (r1[j] as i32 + r3[j] as i32) * 4 + r0[j] as i32 + r4[j] as i32;
        }
        border::pad_row(&sums, &mut pad, 2, 3, Border::Reflect101);
        let p = |k: usize| &pad[3 * k..3 * k + all];
        let (p0, p1, p2, p3, p4) = (p(0), p(1), p(2), p(3), p(4));
        for j in 0..all {
            sums[j] = (p2[j] * 6 + (p1[j] + p3[j]) * 4 + p0[j] + p4[j] + 128) >> 8;
        }
        for (o, v) in d.row_mut(y).chunks_exact_mut(3).zip(sums.chunks_exact(6)) {
            o.iter_mut().zip(v).for_each(|(o, v)| *o = *v as i16);
        }
    }
}

#[inline(always)]
fn down_rows_f32(s: &Plane<f32>, d: &mut PlaneMut<f32>, y0: usize) {
    let (sw, sh, n) = (s.width(), s.height() as i32, d.width());
    let mut pad = vec![0f32; sw + 4];
    let mut ring = vec![0f32; 5 * n];
    let mut tags = [usize::MAX; 5];
    let mut slots = [0usize; 5];
    for y in 0..d.height() {
        for (k, slot) in slots.iter_mut().enumerate() {
            let sy = border::interpolate(2 * (y0 + y) as i32 - 2 + k as i32, sh, Border::Reflect101) as usize;
            let i = sy % 5;
            if tags[i] != sy {
                tags[i] = sy;
                border::pad_row(s.row(sy), &mut pad, 2, 1, Border::Reflect101);
                let row = &mut ring[i * n..(i + 1) * n];
                let (p0, p2, p4) = (pad.chunks_exact(2), pad[2..].chunks_exact(2), pad[4..].chunks_exact(2));
                for (((r, a), e), c) in row.iter_mut().zip(p0).zip(p2).zip(p4) {
                    *r = e[0] * 6.0 + (a[1] + e[1]) * 4.0 + a[0] + c[0];
                }
            }
            *slot = i;
        }
        let r = |k: usize| &ring[slots[k] * n..(slots[k] + 1) * n];
        let (r0, r1, r2, r3, r4) = (r(0), r(1), r(2), r(3), r(4));
        let out = d.row_mut(y);
        for x in 0..n {
            out[x] = (r2[x] * 6.0 + (r1[x] + r3[x]) * 4.0 + r0[x] + r4[x]) * (1.0 / 256.0);
        }
    }
}

fn up(s: Plane<i16>, d: PlaneMut<i16>) -> Result {
    let (sw, sh) = (s.width(), s.height());
    require(d.width() == 2 * sw && d.height() == 2 * sh)?;
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    let work = (4 * sw * sh * 3) as f64 * NS_PER_VALUE[1];
    let dref = &d;
    par::rows(sh, 1, work, |r| {
        let mut band = unsafe { dref.band(2 * r.start..2 * r.end) };
        up_rows(&s, &mut band, r.start);
    });
    Ok(())
}

#[inline(always)]
fn up_rows(s: &Plane<i16>, d: &mut PlaneMut<i16>, y0: usize) {
    let (sw, sh) = (s.width(), s.height() as i32);
    let m = sw * 3;
    let mut ring = vec![0i32; 3 * 2 * m];
    let mut tags = [usize::MAX; 3];
    let mut slots = [0usize; 3];
    let mut planar = vec![0i16; 4 * m];
    let cast = |v: i32| ((v + 32) >> 6) as i16;
    for y in 0..d.height() / 2 {
        let sy = (y0 + y) as i32;
        for (k, slot) in slots.iter_mut().enumerate() {
            let r = (border::interpolate((sy - 1 + k as i32) * 2, 2 * sh, Border::Reflect101) / 2) as usize;
            let i = r % 3;
            if tags[i] != r {
                tags[i] = r;
                let (ev, od) = ring[i * 2 * m..(i + 1) * 2 * m].split_at_mut(m);
                up_row(s.row(r), ev, od);
            }
            *slot = i;
        }
        let e = |k: usize| &ring[slots[k] * 2 * m..slots[k] * 2 * m + m];
        let o = |k: usize| &ring[slots[k] * 2 * m + m..(slots[k] + 1) * 2 * m];
        let (e0, e1, e2, o0, o1, o2) = (e(0), e(1), e(2), o(0), o(1), o(2));
        let (p0e, rest) = planar.split_at_mut(m);
        let (p0o, rest) = rest.split_at_mut(m);
        let (p1e, p1o) = rest.split_at_mut(m);
        for j in 0..m {
            p0e[j] = cast(e0[j] + e1[j] * 6 + e2[j]);
            p0o[j] = cast(o0[j] + o1[j] * 6 + o2[j]);
        }
        for j in 0..m {
            p1e[j] = cast((e1[j] + e2[j]) * 4);
            p1o[j] = cast((o1[j] + o2[j]) * 4);
        }
        let (d0, d1) = d.rows2_mut(2 * y, 2 * y + 1);
        interleave(p0e, p0o, d0);
        interleave(p1e, p1o, d1);
    }
}

#[inline(always)]
fn interleave(even: &[i16], odd: &[i16], out: &mut [i16]) {
    for (six, (e, o)) in out.chunks_exact_mut(6).zip(even.chunks_exact(3).zip(odd.chunks_exact(3))) {
        six[..3].copy_from_slice(e);
        six[3..].copy_from_slice(o);
    }
}

#[inline(always)]
fn up_row(s: &[i16], ev: &mut [i32], od: &mut [i32]) {
    let sw = s.len() / 3;
    let v = |i: usize| s[i] as i32;
    if sw == 1 {
        for c in 0..3 {
            ev[c] = v(c) * 8;
            od[c] = ev[c];
        }
        return;
    }
    let n = (sw - 2) * 3;
    for j in 0..n {
        ev[3 + j] = v(j) + v(3 + j) * 6 + v(6 + j);
        od[3 + j] = (v(3 + j) + v(6 + j)) * 4;
    }
    for c in 0..3 {
        ev[c] = v(c) * 6 + v(3 + c) * 2;
        od[c] = (v(c) + v(3 + c)) * 4;
        let sx = (sw - 1) * 3 + c;
        ev[sx] = v(sx - 3) + v(sx) * 7;
        od[sx] = v(sx) * 8;
    }
}
