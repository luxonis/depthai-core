// Ported from OpenCV 4.11.0 modules/stitching/src/seam_finders.cpp, modules/imgproc/src/deriv.cpp, modules/imgproc/src/filter.simd.hpp, license: notices/opencv-derived-LICENSE

use super::gcgraph::GcGraph;
use super::read;
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error, Result};
use crate::border::{interpolate, Border};
use crate::par;
use crate::plane::{Plane, PlaneMut};

const GAP: i32 = 10;
const WEIGHT_EPS: f32 = 1.0;
const TERMINAL_COST: f32 = 10000.0;
const BAD_REGION_PENALTY: f32 = 1000.0;
#[cfg(target_arch = "aarch64")]
const GRADIENT_NS_PER_PX: f64 = 8.0;
#[cfg(not(target_arch = "aarch64"))]
const GRADIENT_NS_PER_PX: f64 = 3.0;

#[inline(always)]
fn diff2(a: &[f32; 3], b: &[f32; 3]) -> f32 {
    let (x, y, z) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    x * x + y * y + z * z
}

fn gradient_row(img: &Plane<u8>, y: usize, dx: &mut [f32], dy: &mut [f32]) {
    let (w, h) = (img.width() as i32, img.height() as i32);
    let [r0, r1, r2] = [-1i32, 0, 1].map(|d| img.row(interpolate(y as i32 + d, h, Border::Reflect101) as usize));
    for x in 0..w {
        let (xl, xr) = (interpolate(x - 1, w, Border::Reflect101) as usize * 3, interpolate(x + 1, w, Border::Reflect101) as usize * 3);
        let xc = x as usize * 3;
        let (mut gx, mut gy) = ([0f32; 3], [0f32; 3]);
        for c in 0..3 {
            let row_dx = |r: &[u8]| r[xr + c] as i32 - r[xl + c] as i32;
            let row_sm = |r: &[u8]| r[xl + c] as i32 + r[xc + c] as i32 * 2 + r[xr + c] as i32;
            gx[c] = (row_dx(r0) + row_dx(r1) * 2 + row_dx(r2)) as f32;
            gy[c] = (row_sm(r2) - row_sm(r0)) as f32;
        }
        dx[x as usize] = diff2(&gx, &[0.0; 3]);
        dy[x as usize] = diff2(&gy, &[0.0; 3]);
    }
}

struct Sub {
    img: Vec<[f32; 3]>,
    mask: Vec<bool>,
    dx: Vec<f32>,
    dy: Vec<f32>,
}

fn cut(side: &Side, origin: (i32, i32), w: i32, h: i32) -> Sub {
    let (img, mask) = (&side.img, &side.mask);
    let n = (w * h) as usize;
    let gn = if side.dx.is_some() { n } else { 0 };
    let mut s = Sub { img: vec![[0.0; 3]; n], mask: vec![false; n], dx: vec![0.0; gn], dy: vec![0.0; gn] };
    for y in 0..h {
        let sy = origin.1 + y;
        if sy < 0 || sy >= img.height() as i32 {
            continue;
        }
        let (ir, mr) = (img.row(sy as usize), mask.row(sy as usize));
        let grads = side.dx.as_ref().zip(side.dy.as_ref()).map(|(dx, dy)| (dx.row(sy as usize), dy.row(sy as usize)));
        for x in 0..w {
            let sx = origin.0 + x;
            if sx < 0 || sx >= img.width() as i32 {
                continue;
            }
            let (i, k) = ((y * w + x) as usize, sx as usize);
            s.img[i] = [ir[k * 3] as f32, ir[k * 3 + 1] as f32, ir[k * 3 + 2] as f32];
            s.mask[i] = mr[k] != 0;
            if let Some((xr, yr)) = grads {
                s.dx[i] = xr[k];
                s.dy[i] = yr[k];
            }
        }
    }
    s
}

#[inline(always)]
fn edge_weight(s1: &Sub, s2: &Sub, a: usize, b: usize, grad: Option<(&[f32], &[f32])>) -> f32 {
    let color = diff2(&s1.img[a], &s2.img[a]) + diff2(&s1.img[b], &s2.img[b]);
    let mut weight = match grad {
        None => color + WEIGHT_EPS,
        Some((g1, g2)) => color / (g1[a] + g1[b] + g2[a] + g2[b] + WEIGHT_EPS) + WEIGHT_EPS,
    };
    if !s1.mask[a] || !s1.mask[b] || !s2.mask[a] || !s2.mask[b] {
        weight += BAD_REGION_PENALTY;
    }
    weight
}

fn build_graph(s1: &Sub, s2: &Sub, w: usize, h: usize, color_grad: bool) -> GcGraph {
    let mut g = GcGraph::new(w * h, (h - 1) * w + (w - 1) * h);
    for i in 0..w * h {
        let weight = |s: &Sub| if s.mask[i] { TERMINAL_COST } else { 0.0 };
        g.add_vtx(weight(s1) - weight(s2));
    }
    let (gx, gy) = if color_grad { (Some((&s1.dx[..], &s2.dx[..])), Some((&s1.dy[..], &s2.dy[..]))) } else { (None, None) };
    for y in 0..h {
        for x in 0..w {
            let v = y * w + x;
            if x < w - 1 {
                let weight = edge_weight(s1, s2, v, v + 1, gx);
                g.add_edges(v, v + 1, weight, weight);
            }
            if y < h - 1 {
                let weight = edge_weight(s1, s2, v, v + w, gy);
                g.add_edges(v, v + w, weight, weight);
            }
        }
    }
    g
}

struct Side<'a> {
    img: Plane<'a, u8>,
    dx: Option<Plane<'a, f32>>,
    dy: Option<Plane<'a, f32>>,
    mask: PlaneMut<'a, u8>,
    tl: (i32, i32),
}

fn side<'a>(img: *const DaiImage, dx: *const DaiImage, dy: *const DaiImage, mask: *const DaiImage, tl: (i32, i32), grad: bool) -> Result<Side<'a>> {
    let opt = |p: *const DaiImage| if grad { src::<f32>(p, 1).map(Some) } else { Ok(None) };
    let s = Side { img: src::<u8>(img, 3)?, dx: opt(dx)?, dy: opt(dy)?, mask: dst::<u8>(mask, 1)?, tl };
    let (w, h) = (s.img.width(), s.img.height());
    require(s.mask.width() == w && s.mask.height() == h)?;
    for g in [&s.dx, &s.dy].into_iter().flatten() {
        require(g.width() == w && g.height() == h)?;
    }
    require(w <= i32::MAX as usize / 4 && h <= i32::MAX as usize / 4)?;
    Ok(s)
}

fn overlap(a: &Side, b: &Side) -> Option<(i32, i32, i32, i32)> {
    let (x0, y0) = (a.tl.0.max(b.tl.0), a.tl.1.max(b.tl.1));
    let x1 = (a.tl.0 + a.img.width() as i32).min(b.tl.0 + b.img.width() as i32);
    let y1 = (a.tl.1 + a.img.height() as i32).min(b.tl.1 + b.img.height() as i32);
    (x0 < x1 && y0 < y1).then_some((x0, y0, x1 - x0, y1 - y0))
}

fn find_in_pair(a: &mut Side, b: &mut Side, color_grad: bool) -> Result {
    let Some((rx, ry, rw, rh)) = overlap(a, b) else { return Ok(()) };
    let (w, h) = (rw + 2 * GAP, rh + 2 * GAP);
    let origin = |s: &Side| (rx - s.tl.0 - GAP, ry - s.tl.1 - GAP);
    let s1 = cut(a, origin(a), w, h);
    let s2 = cut(b, origin(b), w, h);
    let mut g = build_graph(&s1, &s2, w as usize, h as usize, color_grad);
    drop((s1, s2));
    g.max_flow().map_err(|_| Error::Arg)?;
    for y in 0..rh {
        let (y1, y2) = ((ry - a.tl.1 + y) as usize, (ry - b.tl.1 + y) as usize);
        for x in 0..rw {
            let (x1, x2) = ((rx - a.tl.0 + x) as usize, (rx - b.tl.0 + x) as usize);
            if g.in_source_segment(((y + GAP) * w + x + GAP) as usize) {
                if a.mask.row(y1)[x1] != 0 {
                    b.mask.row_mut(y2)[x2] = 0;
                }
            } else if b.mask.row(y2)[x2] != 0 {
                a.mask.row_mut(y1)[x1] = 0;
            }
        }
    }
    Ok(())
}

export! {
    fn dai_stitch_seam_gradients(img: *const DaiImage, dx: *const DaiImage, dy: *const DaiImage) {
        let im = src::<u8>(img, 3)?;
        let (gx, gy) = (dst::<f32>(dx, 1)?, dst::<f32>(dy, 1)?);
        require(gx.width() == im.width() && gy.width() == im.width() && gx.height() == im.height() && gy.height() == im.height())?;
        require(im.width() <= i32::MAX as usize / 4 && im.height() <= i32::MAX as usize / 4)?;
        no_overlap(&[gx.byte_range(), gy.byte_range()], &[im.byte_range()])?;
        par::rows(im.height(), 1, (im.width() * im.height()) as f64 * GRADIENT_NS_PER_PX, |rows| {
            let (mut xb, mut yb) = unsafe { (gx.band(rows.clone()), gy.band(rows.clone())) };
            for (i, y) in rows.enumerate() {
                gradient_row(&im, y, xb.row_mut(i), yb.row_mut(i));
            }
        });
        Ok(())
    }

    fn dai_stitch_graphcut_pair(img1: *const DaiImage, dx1: *const DaiImage, dy1: *const DaiImage, mask1: *const DaiImage,
                                img2: *const DaiImage, dx2: *const DaiImage, dy2: *const DaiImage, mask2: *const DaiImage,
                                tl: *const i32, cost: i32) {
        let tl = read::<i32, 4>(tl)?;
        let mut a = side(img1, dx1, dy1, mask1, (tl[0], tl[1]), cost == 1)?;
        let mut b = side(img2, dx2, dy2, mask2, (tl[2], tl[3]), cost == 1)?;
        if !(0..2).contains(&cost) {
            return Err(Error::Arg);
        }
        require(tl.iter().all(|v| v.unsigned_abs() <= (i32::MAX / 4) as u32))?;
        let mut inputs = vec![a.img.byte_range(), b.img.byte_range()];
        inputs.extend([&a.dx, &a.dy, &b.dx, &b.dy].into_iter().flatten().map(|g| g.byte_range()));
        no_overlap(&[a.mask.byte_range(), b.mask.byte_range()], &inputs)?;
        find_in_pair(&mut a, &mut b, cost == 1)
    }
}
