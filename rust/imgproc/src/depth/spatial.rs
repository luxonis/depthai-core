use super::{mix, select};
use crate::abi::{dst, export, DaiImage};
use crate::plane::PlaneMut;
use crate::{par, simd};

const LANES: usize = 16;

#[cfg(target_arch = "aarch64")]
const NS_PER_PX: f64 = 3.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_PX: f64 = 1.0;

export! {
    fn dai_depth_spatial_filter(img: *const DaiImage, alpha: f32, delta: i32, iterations: i32, hole_radius: i32) {
        let p = Params { alpha, beta: 1.0 - alpha, delta, radius: hole_radius as u32 };
        let mut d = dst::<u16>(img, 1)?;
        for _ in 0..iterations.max(0) {
            iteration(&mut d, &p);
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct Params {
    alpha: f32,
    beta: f32,
    delta: i32,
    radius: u32,
}

impl Params {
    #[inline(always)]
    fn blend(&self, c: i32, n: i32) -> i32 {
        (mix(c as f32, self.alpha, n as f32, self.beta) + 0.5) as u32 as u16 as i32
    }
}

fn iteration(d: &mut PlaneMut<u16>, p: &Params) {
    let work = (d.width() * d.height()) as f64 * NS_PER_PX * 0.5;
    par::rows_mut(d, LANES, work, |mut band, _| {
        let mut strip = vec![[0u16; LANES]; band.width()];
        for y in (0..band.height()).step_by(LANES) {
            let n = LANES.min(band.height() - y);
            let mut rows = band.rows_mut(y..y + n);
            simd::dispatch(
                #[inline(always)]
                || horizontal(&mut rows, &mut strip, p),
            );
        }
    });
    simd::dispatch(
        #[inline(always)]
        || vertical(d, p),
    );
}

#[inline(always)]
fn horizontal(rows: &mut PlaneMut<u16>, strip: &mut [[u16; LANES]], p: &Params) {
    let n = rows.height();
    for l in 0..n {
        for (s, v) in strip.iter_mut().zip(rows.row(l)) {
            s[l] = *v;
        }
    }
    left_to_right(strip, *p);
    right_to_left(strip, *p);
    for l in 0..n {
        for (v, s) in rows.row_mut(l).iter_mut().zip(strip.iter()) {
            *v = s[l];
        }
    }
}

#[inline(always)]
fn left_to_right(strip: &mut [[u16; LANES]], p: Params) {
    let w = strip.len();
    if w < 3 {
        return;
    }
    let mut prev = strip[0].map(i32::from);
    let mut fill = [0u32; LANES];
    for s in &mut strip[1..w - 1] {
        let mut out = [0u16; LANES];
        for l in 0..LANES {
            let (n, c) = (prev[l], s[l] as i32);
            let blended = p.blend(c, n);
            let (both, hole) = ((n >= 1) & (c >= 1), (n >= 1) & (c < 1));
            let d = (c - n).abs();
            let f = fill[l] + 1;
            let r = select(both & (d >= 1) & (d <= p.delta), blended, select(hole & (f < p.radius), n, c));
            fill[l] = select(both, 0, select(hole, f, fill[l]));
            out[l] = r as u16;
            prev[l] = r;
        }
        *s = out;
    }
}

#[inline(always)]
fn right_to_left(strip: &mut [[u16; LANES]], p: Params) {
    let w = strip.len();
    let mut next = strip[w - 1].map(i32::from);
    let mut fill = [0u32; LANES];
    for s in strip[..w - 1].iter_mut().rev() {
        let mut out = [0u16; LANES];
        for l in 0..LANES {
            let (n, c) = (next[l], s[l] as i32);
            let blended = p.blend(c, n);
            let (both, hole) = ((n >= 1) & (c > 1), (n >= 1) & (c <= 1));
            let f = fill[l] + 1;
            let r = select(both & ((c - n).abs() <= p.delta), blended, select(hole & (f < p.radius), n, c));
            fill[l] = select(both, 0, select(hole, f, fill[l]));
            out[l] = r as u16;
            next[l] = r;
        }
        *s = out;
    }
}

#[inline(always)]
fn vertical(d: &mut PlaneMut<u16>, p: &Params) {
    let h = d.height();
    for y in 1..h {
        let (n, c) = d.rows2_mut(y - 1, y);
        vertical_row::<false>(c, n, *p);
    }
    for y in (0..h.saturating_sub(1)).rev() {
        let (c, n) = d.rows2_mut(y, y + 1);
        vertical_row::<true>(c, n, *p);
    }
}

#[inline(always)]
fn vertical_row<const UP: bool>(c: &mut [u16], n: &[u16], p: Params) {
    let step = |cv: u16, nv: u16| {
        let (cv, nv) = (cv as i32, nv as i32);
        let valid = !UP | ((cv >= 1) & (nv >= 1));
        select(valid & ((cv - nv).abs() < p.delta), p.blend(cv, nv), cv) as u16
    };
    let (mut cc, mut nc) = (c.chunks_exact_mut(LANES), n.chunks_exact(LANES));
    for (c, n) in (&mut cc).zip(&mut nc) {
        let (mut cv, mut nv) = ([0u16; LANES], [0u16; LANES]);
        cv.copy_from_slice(c);
        nv.copy_from_slice(n);
        for l in 0..LANES {
            cv[l] = step(cv[l], nv[l]);
        }
        c.copy_from_slice(&cv);
    }
    for (c, n) in cc.into_remainder().iter_mut().zip(nc.remainder()) {
        *c = step(*c, *n);
    }
}
