// Ported from OpenCV 4.11.0 modules/imgproc/src/drawing.cpp, modules/imgproc/include/opencv2/imgproc.hpp, license: notices/opencv-derived-LICENSE

use super::points::ints;
use crate::abi::{dst, export, DaiImage, Error, Result};
use crate::plane::PlaneMut;

pub(super) const XY_SHIFT: u32 = 16;
pub(super) const XY_ONE: i64 = 1 << XY_SHIFT;
const MAX_POINTS: usize = 16;

export! {
    fn dai_contour_fill_poly(img: *const DaiImage, points: *const DaiImage, value: u8) {
        let p = ints(points)?;
        if p.len() > MAX_POINTS {
            return Err(Error::Size);
        }
        let mut d = dst::<u8>(img, 1)?;
        let v: Vec<[i64; 2]> = p.iter().map(|q| [q[0] as i64, q[1] as i64]).collect();
        fill_poly(&mut d, &v, value)
    }
}

#[derive(Clone, Copy)]
struct Edge {
    y0: i32,
    y1: i32,
    x: i64,
    dx: i64,
    next: usize,
}

const NIL: usize = usize::MAX;

fn fill_poly(img: &mut PlaneMut<u8>, v: &[[i64; 2]], value: u8) -> Result {
    let mut edges = collect_edges(img, v, value)?;
    fill_edges(img, &mut edges, value);
    Ok(())
}

fn collect_edges(img: &mut PlaneMut<u8>, v: &[[i64; 2]], value: u8) -> Result<Vec<Edge>> {
    let (w, h) = (img.width() as i64, img.height() as i64);
    let mut edges = Vec::with_capacity(v.len() + 2);
    let mut p0 = v[v.len() - 1];
    for &p1 in v {
        line(img, p0, p1, value)?;
        let (mut c0, mut c1) = (p0, p1);
        clip_line(w, h, &mut c0, &mut c1)?;
        if c0[1] == c1[1] {
            (c0[1], c1[1]) = (p0[1], p1[1]);
        }
        if p0[1] != p1[1] {
            let dx = ((c1[0] - c0[0]) << XY_SHIFT) / (c1[1] - c0[1]);
            let (top, bottom, c) = if p0[1] < p1[1] { (p0, p1, c0) } else { (p1, p0, c1) };
            edges.push(Edge { y0: top[1] as i32, y1: bottom[1] as i32, x: (c[0] << XY_SHIFT) + (top[1] - c[1]) * dx, dx, next: NIL });
        }
        p0 = p1;
    }
    Ok(edges)
}

pub(super) fn clip_line(w: i64, h: i64, p1: &mut [i64; 2], p2: &mut [i64; 2]) -> Result<bool> {
    let (right, bottom) = (w - 1, h - 1);
    let [mut x1, mut y1] = *p1;
    let [mut x2, mut y2] = *p2;
    let code = |x: i64, y: i64| (x < 0) as i32 + (x > right) as i32 * 2 + (y < 0) as i32 * 4 + (y > bottom) as i32 * 8;
    let (mut c1, mut c2) = (code(x1, y1), code(x2, y2));
    if (c1 & c2) == 0 && (c1 | c2) != 0 {
        if c1 & 12 != 0 {
            let a = if c1 < 8 { 0 } else { bottom };
            x1 += ((a - y1) as f64 * (x2 - x1) as f64 / (y2 - y1) as f64) as i64;
            y1 = a;
            c1 = (x1 < 0) as i32 + (x1 > right) as i32 * 2;
        }
        if c2 & 12 != 0 {
            let a = if c2 < 8 { 0 } else { bottom };
            x2 += ((a - y2) as f64 * (x2 - x1) as f64 / (y2 - y1) as f64) as i64;
            y2 = a;
            c2 = (x2 < 0) as i32 + (x2 > right) as i32 * 2;
        }
        if (c1 & c2) == 0 {
            if c1 != 0 {
                let a = if c1 == 1 { 0 } else { right };
                y1 += ((a - x1) as f64 * (y2 - y1) as f64 / (x2 - x1) as f64) as i64;
                x1 = a;
                c1 = 0;
            }
            if c2 != 0 {
                let a = if c2 == 1 { 0 } else { right };
                y2 += ((a - x2) as f64 * (y2 - y1) as f64 / (x2 - x1) as f64) as i64;
                x2 = a;
                c2 = 0;
            }
        }
        if !((c1 & c2) != 0 || (x1 | y1 | x2 | y2) >= 0) {
            return Err(Error::Arg);
        }
    }
    *p1 = [x1, y1];
    *p2 = [x2, y2];
    Ok((c1 | c2) == 0)
}

fn line(img: &mut PlaneMut<u8>, a: [i64; 2], b: [i64; 2], value: u8) -> Result {
    let (w, h) = (img.width() as i64, img.height() as i64);
    let (mut p1, mut p2) = (a, b);
    if !clip_line(w, h, &mut p1, &mut p2)? {
        return Ok(());
    }
    let (mut dx, mut dy) = (p2[0] - p1[0], p2[1] - p1[1]);
    let (mut sx, mut sy) = (1i64, 1i64);
    if dx < 0 {
        dx = -dx;
        dy = -dy;
        p1 = p2;
    }
    if dy < 0 {
        dy = -dy;
        sy = -1;
    }
    let vert = dy > dx;
    if vert {
        std::mem::swap(&mut dx, &mut dy);
        std::mem::swap(&mut sx, &mut sy);
    }
    let (minus, plus) = if vert { ([0, sx], [sy, 0]) } else { ([sx, 0], [0, sy]) };
    let mut err = dx - (dy + dy);
    let (plus_delta, minus_delta) = (dx + dx, -(dy + dy));
    let [mut x, mut y] = p1;
    for _ in 0..=dx {
        img.row_mut(y as usize)[x as usize] = value;
        let more = err < 0;
        err += minus_delta + if more { plus_delta } else { 0 };
        x += minus[0] + if more { plus[0] } else { 0 };
        y += minus[1] + if more { plus[1] } else { 0 };
    }
    Ok(())
}

#[inline(always)]
pub(super) fn hline<E: Copy, const C: usize>(img: &mut PlaneMut<E>, y: i64, x1: i64, x2: i64, color: &[E; C]) {
    if x2 < x1 {
        return;
    }
    let row = &mut img.row_mut(y as usize)[x1 as usize * C..(x2 as usize + 1) * C];
    if C == 1 {
        row.fill(color[0]);
    } else {
        row.as_chunks_mut::<C>().0.fill(*color);
    }
}

fn fill_edges(img: &mut PlaneMut<u8>, edges: &mut Vec<Edge>, value: u8) {
    let total = edges.len();
    if total < 2 {
        return;
    }
    let (w, h) = (img.width() as i32, img.height() as i32);
    let (mut y_min, mut y_max, mut x_min, mut x_max) = (i32::MAX, i32::MIN, i64::MAX, -1i64);
    for e in edges.iter() {
        let x1 = e.x + (e.y1 - e.y0) as i64 * e.dx;
        y_min = y_min.min(e.y0);
        y_max = y_max.max(e.y1);
        x_min = x_min.min(e.x).min(x1);
        x_max = x_max.max(e.x).max(x1);
    }
    if y_max < 0 || y_min >= h || x_max < 0 || x_min >= (w as i64) << XY_SHIFT {
        return;
    }
    edges.sort_by(|a, b| a.y0.cmp(&b.y0).then(a.x.cmp(&b.x)).then(a.dx.cmp(&b.dx)));
    let head = total + 1;
    edges.push(Edge { y0: i32::MAX, y1: 0, x: 0, dx: 0, next: NIL });
    edges.push(Edge { y0: i32::MAX, y1: 0, x: 0, dx: 0, next: NIL });
    let mut i = 0usize;
    let y_max = y_max.min(h);
    let delta = XY_ONE - 1;
    let mut y = edges[0].y0;
    while y < y_max {
        let mut draw = false;
        let clipline = y < 0;
        let mut prelast = head;
        let mut last = edges[head].next;
        while last != NIL || edges[i].y0 == y {
            if last != NIL && edges[last].y1 == y {
                edges[prelast].next = edges[last].next;
                last = edges[last].next;
                continue;
            }
            let keep = prelast;
            if last != NIL && (edges[i].y0 > y || edges[last].x < edges[i].x) {
                prelast = last;
                last = edges[last].next;
            } else if i < total {
                edges[prelast].next = i;
                edges[i].next = last;
                prelast = i;
                i += 1;
            } else {
                break;
            }
            if draw {
                if !clipline {
                    let (a, b) = (edges[keep].x, edges[prelast].x);
                    let (x1, x2) = if a > b {
                        (((b + delta) >> XY_SHIFT) as i32, (a >> XY_SHIFT) as i32)
                    } else {
                        (((a + delta) >> XY_SHIFT) as i32, (b >> XY_SHIFT) as i32)
                    };
                    hline(img, y as i64, x1.max(0) as i64, x2.min(w - 1) as i64, &[value]);
                }
                edges[keep].x += edges[keep].dx;
                edges[prelast].x += edges[prelast].dx;
            }
            draw = !draw;
        }
        bubble_sort(edges, head);
        y += 1;
    }
}

fn bubble_sort(edges: &mut [Edge], head: usize) {
    let mut keep = NIL;
    loop {
        let mut prelast = head;
        let mut last = edges[head].next;
        let mut last_exchange = NIL;
        while last != keep && edges[last].next != NIL {
            let te = edges[last].next;
            if edges[last].x > edges[te].x {
                edges[prelast].next = te;
                edges[last].next = edges[te].next;
                edges[te].next = last;
                prelast = te;
                last_exchange = prelast;
            } else {
                prelast = last;
                last = te;
            }
        }
        if last_exchange == NIL {
            break;
        }
        keep = last_exchange;
    }
}
