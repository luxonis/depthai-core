// Ported from OpenCV 4.11.0 modules/stitching/src/seam_finders.cpp, modules/core/include/opencv2/core/operations.hpp, modules/imgproc/src/color_rgb.simd.hpp, modules/imgproc/src/filter.simd.hpp, license: notices/opencv-derived-LICENSE

use std::collections::{BTreeMap, BTreeSet};

use super::read;
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error};
use crate::border::{interpolate, Border};
use crate::num::cv_round;
use crate::plane::{Plane, PlaneMut};

const FIRST: u8 = 1;
const SECOND: u8 = 2;
const INTERS: u8 = 4;
const BAD_REGION_COST: f32 = 195075.0;

type Pt = (i32, i32);

struct Grid<T> {
    w: i32,
    h: i32,
    v: Vec<T>,
}

impl<T: Copy + PartialEq> Grid<T> {
    fn new(w: i32, h: i32, fill: T) -> Grid<T> {
        Grid { w, h, v: vec![fill; (w * h) as usize] }
    }
    #[inline(always)]
    fn at(&self, y: i32, x: i32) -> T {
        self.v[(y * self.w + x) as usize]
    }
    #[inline(always)]
    fn set(&mut self, y: i32, x: i32, val: T) {
        self.v[(y * self.w + x) as usize] = val;
    }
    fn flood_fill(&mut self, seed: Pt, new: T) {
        let old = self.at(seed.1, seed.0);
        let w = self.w as usize;
        let mut stack = vec![seed];
        while let Some((x, y)) = stack.pop() {
            let row = y as usize * w;
            if self.v[row + x as usize] != old {
                continue;
            }
            let (mut l, mut r) = (x as usize, x as usize);
            while l > 0 && self.v[row + l - 1] == old {
                l -= 1;
            }
            while r + 1 < w && self.v[row + r + 1] == old {
                r += 1;
            }
            self.v[row + l..=row + r].fill(new);
            for ny in [y - 1, y + 1] {
                if ny < 0 || ny >= self.h {
                    continue;
                }
                let nrow = ny as usize * w;
                for i in l..=r {
                    if self.v[nrow + i] == old && (i == l || self.v[nrow + i - 1] != old) {
                        stack.push((i as i32, ny));
                    }
                }
            }
        }
    }
}

struct Image<'a> {
    px: Plane<'a, u8>,
    tl: Pt,
    gx: Grid<f32>,
    gy: Grid<f32>,
}

impl Image<'_> {
    #[inline(always)]
    fn pixel(&self, y: i32, x: i32) -> [i32; 3] {
        let r = &self.px.row(y as usize)[x as usize * 3..x as usize * 3 + 3];
        [r[0] as i32, r[1] as i32, r[2] as i32]
    }
    fn size(&self) -> (i32, i32) {
        (self.px.width() as i32, self.px.height() as i32)
    }
}

#[inline(always)]
fn diff(a: [i32; 3], b: [i32; 3]) -> f32 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) as f32
}

fn gradients(px: &Plane<u8>) -> (Grid<f32>, Grid<f32>) {
    let (w, h) = (px.width() as i32, px.height() as i32);
    let mut gray = Grid::new(w, h, 0f32);
    for y in 0..h {
        let r = px.row(y as usize);
        for x in 0..w {
            let p = &r[x as usize * 3..];
            gray.set(y, x, p[0] as f32 * 0.114 + p[1] as f32 * 0.587 + p[2] as f32 * 0.299);
        }
    }
    let at = |y: i32, x: i32| gray.at(interpolate(y, h, Border::Reflect101), interpolate(x, w, Border::Reflect101));
    let (mut rx, mut ry) = (Grid::new(w, h, 0f32), Grid::new(w, h, 0f32));
    for y in 0..h {
        for x in 0..w {
            rx.set(y, x, at(y, x + 1) - at(y, x - 1));
            let s = if w % 2 == 1 && x == w - 1 { at(y, x) * 2.0 + (at(y, x + 1) + at(y, x - 1)) } else { at(y, x - 1) + at(y, x) * 2.0 + at(y, x + 1) };
            ry.set(y, x, s);
        }
    }
    let (mut gx, mut gy) = (Grid::new(w, h, 0f32), Grid::new(w, h, 0f32));
    for y in 0..h {
        let (y0, y2) = (interpolate(y - 1, h, Border::Reflect101), interpolate(y + 1, h, Border::Reflect101));
        for x in 0..w {
            gx.set(y, x, rx.at(y0, x) + rx.at(y, x) * 2.0 + rx.at(y2, x));
            gy.set(y, x, ry.at(y2, x) - ry.at(y0, x));
        }
    }
    (gx, gy)
}

fn partition(pts: &[Pt]) -> (Vec<usize>, usize) {
    let close = |a: Pt, b: Pt| (a.0 - b.0) * (a.0 - b.0) + (a.1 - b.1) * (a.1 - b.1) < 100;
    let mut labels = vec![usize::MAX; pts.len()];
    let mut nclasses = 0;
    for i in 0..pts.len() {
        if labels[i] != usize::MAX {
            continue;
        }
        labels[i] = nclasses;
        let mut stack = vec![i];
        while let Some(k) = stack.pop() {
            for j in 0..pts.len() {
                if labels[j] == usize::MAX && close(pts[k], pts[j]) {
                    labels[j] = nclasses;
                    stack.push(j);
                }
            }
        }
        nclasses += 1;
    }
    (labels, nclasses)
}

struct Dp {
    color_grad: bool,
    union_tl: Pt,
    w: i32,
    h: i32,
    contour1: Grid<bool>,
    contour2: Grid<bool>,
    labels: Grid<i32>,
    states: Vec<u8>,
    tls: Vec<Pt>,
    brs: Vec<Pt>,
    contours: Vec<Vec<Pt>>,
    edges: BTreeSet<(i32, i32)>,
}

fn contour(mask: &Grid<bool>) -> Grid<bool> {
    let (w, h) = (mask.w as usize, mask.h as usize);
    let mut c = Grid::new(mask.w, mask.h, false);
    for y in 0..h {
        let row = &mask.v[y * w..(y + 1) * w];
        let up = (y > 0).then(|| &mask.v[(y - 1) * w..y * w]);
        let down = (y + 1 < h).then(|| &mask.v[(y + 1) * w..(y + 2) * w]);
        let out = &mut c.v[y * w..(y + 1) * w];
        for x in 0..w {
            if row[x] {
                out[x] = x == 0 || !row[x - 1] || x == w - 1 || !row[x + 1] || up.is_none_or(|r| !r[x]) || down.is_none_or(|r| !r[x]);
            }
        }
    }
    c
}

impl Dp {
    #[inline(always)]
    fn is_border_of(&self, y: i32, x: i32, l: i32) -> bool {
        let lab = &self.labels;
        (x == 0 || lab.at(y, x - 1) != l)
            || (x == self.w - 1 || lab.at(y, x + 1) != l)
            || (y == 0 || lab.at(y - 1, x) != l)
            || (y == self.h - 1 || lab.at(y + 1, x) != l)
    }

    #[inline(always)]
    fn touches(&self, y: i32, x: i32, pred: impl Fn(i32) -> bool) -> bool {
        let lab = &self.labels;
        (x > 0 && pred(lab.at(y, x - 1)))
            || (y > 0 && pred(lab.at(y - 1, x)))
            || (x < self.w - 1 && pred(lab.at(y, x + 1)))
            || (y < self.h - 1 && pred(lab.at(y + 1, x)))
    }

    fn find_components(&mut self, m1: &Grid<bool>, m2: &Grid<bool>) {
        let top = i32::MAX;
        for i in 0..self.labels.v.len() {
            self.labels.v[i] = match (m1.v[i], m2.v[i]) {
                (true, true) => top,
                (true, false) => top - 1,
                (false, true) => top - 2,
                _ => 0,
            };
        }
        let w = self.w as usize;
        for y in 0..self.h {
            for x in 0..self.w {
                let i = y as usize * w + x as usize;
                let v = self.labels.v[i];
                if v >= top - 2 {
                    self.states.push(if v == top {
                        INTERS
                    } else if v == top - 1 {
                        FIRST
                    } else {
                        SECOND
                    });
                    self.labels.flood_fill((x, y), self.states.len() as i32);
                    self.tls.push((x, y));
                    self.brs.push((x + 1, y + 1));
                    self.contours.push(Vec::new());
                }
                let l = self.labels.v[i];
                if l != 0 {
                    let ci = (l - 1) as usize;
                    self.grow_box(ci, x, y);
                    if self.is_border_of(y, x, l) {
                        self.contours[ci].push((x, y));
                    }
                }
            }
        }
    }

    fn grow_box(&mut self, ci: usize, x: i32, y: i32) {
        let (tl, br) = (&mut self.tls[ci], &mut self.brs[ci]);
        *tl = (tl.0.min(x), tl.1.min(y));
        *br = (br.0.max(x + 1), br.1.max(y + 1));
    }

    fn find_edges(&mut self) {
        for ci in 0..self.contours.len() {
            let l = ci as i32 + 1;
            for &(x, y) in &self.contours[ci] {
                for (nx, ny, ok) in [(x - 1, y, x > 0), (x, y - 1, y > 0), (x + 1, y, x < self.w - 1), (x, y + 1, y < self.h - 1)] {
                    let n = if ok { self.labels.at(ny, nx) } else { 0 };
                    if n != 0 && n != l {
                        self.edges.insert((ci as i32, n - 1));
                        self.edges.insert((n - 1, ci as i32));
                    }
                }
            }
        }
    }

    fn has_only_one_neighbor(&self, comp: i32) -> bool {
        self.edges.range((comp, i32::MIN)..=(comp, i32::MAX)).count() == 1
    }

    fn close_to_contour(&self, y: i32, x: i32, c: &Grid<bool>) -> bool {
        (-2..=2).any(|dy| y + dy >= 0 && y + dy < self.h && (-2..=2).any(|dx| x + dx >= 0 && x + dx < self.w && c.at(y + dy, x + dx)))
    }

    fn seam_tips(&self, comp1: i32, comp2: i32) -> Option<(Pt, Pt)> {
        let l2 = comp2 + 1;
        let special: Vec<Pt> = self.contours[comp1 as usize]
            .iter()
            .copied()
            .filter(|&(x, y)| self.close_to_contour(y, x, &self.contour1) && self.close_to_contour(y, x, &self.contour2) && self.touches(y, x, |n| n == l2))
            .collect();
        let (labels, nlabels) = partition(&special);
        if nlabels < 2 {
            return None;
        }
        let mut sum = vec![(0i32, 0i32); nlabels];
        let mut points = vec![Vec::<Pt>::new(); nlabels];
        for (p, &l) in special.iter().zip(&labels) {
            sum[l] = (sum[l].0 + p.0, sum[l].1 + p.1);
            points[l].push(*p);
        }
        let center = |i: usize| {
            let size = points[i].len() as f64;
            (cv_round(sum[i].0 as f64 / size) as f64, cv_round(sum[i].1 as f64 / size) as f64)
        };
        let (mut idx, mut max_dist) = ([0usize, 0usize], -f64::MAX);
        for i in 0..nlabels - 1 {
            for j in i + 1..nlabels {
                let ((cx1, cy1), (cx2, cy2)) = (center(i), center(j));
                let dist = (cx1 - cx2) * (cx1 - cx2) + (cy1 - cy2) * (cy1 - cy2);
                if dist > max_dist {
                    max_dist = dist;
                    idx = [i, j];
                }
            }
        }
        let closest = |i: usize| {
            let (cx, cy) = center(i);
            let (mut best, mut min_dist) = (0usize, f64::MAX);
            for (j, p) in points[i].iter().enumerate() {
                let dist = (p.0 as f64 - cx) * (p.0 as f64 - cx) + (p.1 as f64 - cy) * (p.1 as f64 - cy);
                if dist < min_dist {
                    min_dist = dist;
                    best = j;
                }
            }
            points[i][best]
        };
        Some((closest(idx[0]), closest(idx[1])))
    }

    fn costs(&self, a: &Image, b: &Image, comp: i32) -> (Grid<f32>, Grid<f32>) {
        let l = comp + 1;
        let (tl, br) = (self.tls[comp as usize], self.brs[comp as usize]);
        let (rw, rh) = (br.0 - tl.0, br.1 - tl.1);
        let (d1, d2) = ((self.union_tl.0 - a.tl.0, self.union_tl.1 - a.tl.1), (self.union_tl.0 - b.tl.0, self.union_tl.1 - b.tl.1));
        let mut cost_v = Grid::new(rw + 1, rh, BAD_REGION_COST);
        for y in tl.1..br.1 {
            for x in tl.0..br.0 + 1 {
                if x > 0 && x < self.w && self.labels.at(y, x) == l && self.labels.at(y, x - 1) == l {
                    let color = (diff(a.pixel(y + d1.1, x + d1.0 - 1), b.pixel(y + d2.1, x + d2.0))
                        + diff(a.pixel(y + d1.1, x + d1.0), b.pixel(y + d2.1, x + d2.0 - 1)))
                        / 2.0;
                    let c = if self.color_grad {
                        let g = a.gx.at(y + d1.1, x + d1.0).abs()
                            + a.gx.at(y + d1.1, x + d1.0 - 1).abs()
                            + b.gx.at(y + d2.1, x + d2.0).abs()
                            + b.gx.at(y + d2.1, x + d2.0 - 1).abs()
                            + 1.0;
                        color / g
                    } else {
                        color
                    };
                    cost_v.set(y - tl.1, x - tl.0, c);
                }
            }
        }
        let mut cost_h = Grid::new(rw, rh + 1, BAD_REGION_COST);
        for y in tl.1..br.1 + 1 {
            for x in tl.0..br.0 {
                if y > 0 && y < self.h && self.labels.at(y, x) == l && self.labels.at(y - 1, x) == l {
                    let color = (diff(a.pixel(y + d1.1 - 1, x + d1.0), b.pixel(y + d2.1, x + d2.0))
                        + diff(a.pixel(y + d1.1, x + d1.0), b.pixel(y + d2.1 - 1, x + d2.0)))
                        / 2.0;
                    let c = if self.color_grad {
                        let g = a.gy.at(y + d1.1, x + d1.0).abs()
                            + a.gy.at(y + d1.1 - 1, x + d1.0).abs()
                            + b.gy.at(y + d2.1, x + d2.0).abs()
                            + b.gy.at(y + d2.1 - 1, x + d2.0).abs()
                            + 1.0;
                        color / g
                    } else {
                        color
                    };
                    cost_h.set(y - tl.1, x - tl.0, c);
                }
            }
        }
        (cost_v, cost_h)
    }

    fn estimate_seam(&self, a: &Image, b: &Image, comp: i32, p1: Pt, p2: Pt) -> Option<(Vec<Pt>, bool)> {
        let (cost_v, cost_h) = self.costs(a, b, comp);
        let tl = self.tls[comp as usize];
        let (mut s, mut d) = ((p1.0 - tl.0, p1.1 - tl.1), (p2.0 - tl.0, p2.1 - tl.1));
        let horizontal = (d.0 - s.0).abs() > (d.1 - s.1).abs();
        let swapped = if horizontal { s.0 > d.0 } else { s.1 > d.1 };
        if swapped {
            std::mem::swap(&mut s, &mut d);
        }
        let control = self.seam_steps(&cost_v, &cost_h, comp, s, d, horizontal)?;
        Some((trace_seam(&control, tl, s, d, horizontal), horizontal))
    }

    fn seam_steps(&self, cost_v: &Grid<f32>, cost_h: &Grid<f32>, comp: i32, s: Pt, d: Pt, horizontal: bool) -> Option<Grid<u8>> {
        let (tl, br) = (self.tls[comp as usize], self.brs[comp as usize]);
        let (rw, rh) = (br.0 - tl.0, br.1 - tl.1);
        let l = comp + 1;
        let yx = |o: i32, i: i32| if horizontal { (i, o) } else { (o, i) };
        let at = |g: &Grid<f32>, o: i32, i: i32| {
            let (y, x) = yx(o, i);
            g.at(y, x)
        };
        let (along, across) = if horizontal { (cost_h, cost_v) } else { (cost_v, cost_h) };
        let (mut control, mut reachable, mut cost) = (Grid::new(rw, rh, 0u8), Grid::new(rw, rh, false), Grid::new(rw, rh, 0f32));
        let reach = |r: &Grid<bool>, o: i32, i: i32| {
            let (y, x) = yx(o, i);
            r.at(y, x)
        };
        reachable.set(s.1, s.0, true);
        let pick = |steps: &[(f32, u8)]| {
            let mut best = steps[0];
            for &st in &steps[1..] {
                if st.0 < best.0 {
                    best = st;
                }
            }
            best
        };
        let ((o0, o1), n_inner) = if horizontal { ((s.0, d.0), rh) } else { ((s.1, d.1), rw) };
        let mut steps = [(0f32, 0u8); 3];
        for o in o0 + 1..=o1 {
            for i in 0..n_inner {
                let (y, x) = yx(o, i);
                let mut n = 0;
                if self.labels.at(y + tl.1, x + tl.0) == l {
                    if reach(&reachable, o - 1, i) {
                        steps[n] = (at(&cost, o - 1, i) + at(along, o - 1, i), 1);
                        n += 1;
                    }
                    if i > 0 && reach(&reachable, o - 1, i - 1) {
                        steps[n] = (at(&cost, o - 1, i - 1) + at(along, o - 1, i - 1) + at(across, o, i - 1), 2);
                        n += 1;
                    }
                    if i < n_inner - 1 && reach(&reachable, o - 1, i + 1) {
                        steps[n] = (at(&cost, o - 1, i + 1) + at(along, o - 1, i + 1) + at(across, o, i), 3);
                        n += 1;
                    }
                }
                if n > 0 {
                    let opt = pick(&steps[..n]);
                    cost.set(y, x, opt.0);
                    control.set(y, x, opt.1);
                    reachable.set(y, x, true);
                }
            }
        }
        reachable.at(d.1, d.0).then_some(control)
    }

    fn update_labels_using_seam(&mut self, comp1: i32, comp2: i32, seam: &[Pt], horizontal: bool) {
        let (tl, br) = (self.tls[comp1 as usize], self.brs[comp1 as usize]);
        let mut mask = Grid::new(br.0 - tl.0, br.1 - tl.1, 0i32);
        let contour = std::mem::take(&mut self.contours[comp1 as usize]);
        for &(x, y) in contour.iter().chain(seam) {
            mask.set(y - tl.1, x - tl.0, 255);
        }
        let (l1, l2) = (comp1 + 1, comp2 + 1);
        let mut ncomps = 0;
        for y in 0..mask.h {
            for x in 0..mask.w {
                if mask.at(y, x) == 0 && self.labels.at(y + tl.1, x + tl.0) == l1 {
                    ncomps += 1;
                    mask.flood_fill((x, y), ncomps);
                }
            }
        }
        const DX: [i32; 8] = [-1, 1, 0, 0, -1, 1, -1, 1];
        const DY: [i32; 8] = [0, 0, -1, 1, -1, -1, 1, 1];
        for &(cx, cy) in &contour {
            let (x, y) = (cx - tl.0, cy - tl.1);
            let mut ok = false;
            for j in 0..8 {
                let (c, r) = (x + DX[j], y + DY[j]);
                if c >= 0 && c < mask.w && r >= 0 && r < mask.h && mask.at(r, c) != 0 && mask.at(r, c) != 255 {
                    ok = true;
                    let v = mask.at(r, c);
                    mask.set(y, x, v);
                }
            }
            if !ok {
                mask.set(y, x, 0);
            }
        }
        for &(sx, sy) in seam {
            let (x, y) = (sx - tl.0, sy - tl.1);
            let (nx, ny, inside) = if horizontal { (x, y + 1, y < mask.h - 1) } else { (x + 1, y, x < mask.w - 1) };
            let v = if inside { mask.at(ny, nx) } else { 0 };
            mask.set(y, x, if v != 255 { v } else { 0 });
        }
        let adjacent = self.adjacent_parts(&mask, &contour, ncomps, tl, l1, l2);
        for y in 0..mask.h {
            for x in 0..mask.w {
                let m = mask.at(y, x);
                if m != 0 && adjacent[m as usize] {
                    self.labels.set(y + tl.1, x + tl.0, l2);
                }
            }
        }
    }

    fn adjacent_parts(&self, mask: &Grid<i32>, contour: &[Pt], ncomps: i32, tl: Pt, l1: i32, l2: i32) -> Vec<bool> {
        let mut connect2: BTreeMap<i32, i32> = (1..=ncomps).map(|i| (i, 0)).collect();
        let mut connect_other = connect2.clone();
        for &(x, y) in contour {
            let m = mask.at(y - tl.1, x - tl.0);
            if self.touches(y, x, |n| n == l2) {
                *connect2.entry(m).or_insert(0) += 1;
            }
            if self.touches(y, x, |n| n != l1 && n != l2) {
                *connect_other.entry(m).or_insert(0) += 1;
            }
        }
        let len = contour.len() as f64;
        let mut adjacent = vec![false; ncomps as usize + 1];
        for (&k, &count) in &connect2 {
            let other = connect_other.get(&k);
            adjacent[k as usize] = count as f64 / len > 0.05 && other.is_some_and(|&o| (o as f64 / len) < 0.1);
        }
        adjacent
    }

    fn rescan(&mut self, c: usize) {
        let (l, (x0, y0), (x1, y1)) = (c as i32 + 1, self.tls[c], self.brs[c]);
        self.tls[c] = (i32::MAX, i32::MAX);
        self.brs[c] = (i32::MIN, i32::MIN);
        self.contours[c].clear();
        for y in y0..y1 {
            for x in x0..x1 {
                if self.labels.at(y, x) == l {
                    self.grow_box(c, x, y);
                    if self.is_border_of(y, x, l) {
                        self.contours[c].push((x, y));
                    }
                }
            }
        }
    }

    fn resolve_conflicts(&mut self, a: &Image, b: &Image) {
        loop {
            let conflict = self
                .edges
                .iter()
                .copied()
                .find(|&(c1, c2)| self.states[c1 as usize] & INTERS != 0 && (self.states[c1 as usize] & !INTERS) != self.states[c2 as usize]);
            let Some((c1, c2)) = conflict else { return };
            let (l1, l2) = (c1 + 1, c2 + 1);
            let other = if self.states[c2 as usize] == FIRST { SECOND } else { FIRST };
            if self.has_only_one_neighbor(c1) {
                let (tl, br) = (self.tls[c1 as usize], self.brs[c1 as usize]);
                for y in tl.1..br.1 {
                    for x in tl.0..br.0 {
                        if self.labels.at(y, x) == l1 {
                            self.labels.set(y, x, l2);
                        }
                    }
                }
            } else {
                if let Some((p1, p2)) = self.seam_tips(c1, c2) {
                    if let Some((seam, horizontal)) = self.estimate_seam(a, b, c1, p1, p2) {
                        self.update_labels_using_seam(c1, c2, &seam, horizontal);
                    }
                }
                self.states[c1 as usize] = INTERS | other;
            }
            self.rescan(c1 as usize);
            self.rescan(c2 as usize);
            self.edges.remove(&(c1, c2));
            self.edges.remove(&(c2, c1));
        }
    }
}

fn process(a: &Image, b: &Image, m1: &mut PlaneMut<u8>, m2: &mut PlaneMut<u8>, color_grad: bool) {
    let ((w1, h1), (w2, h2)) = (a.size(), b.size());
    let (it, ib) = ((a.tl.0.max(b.tl.0), a.tl.1.max(b.tl.1)), ((a.tl.0 + w1).min(b.tl.0 + w2), (a.tl.1 + h1).min(b.tl.1 + h2)));
    if it.0 >= ib.0 || it.1 >= ib.1 {
        return;
    }
    let ut = (a.tl.0.min(b.tl.0), a.tl.1.min(b.tl.1));
    let ub = ((a.tl.0 + w1).max(b.tl.0 + w2), (a.tl.1 + h1).max(b.tl.1 + h2));
    let (w, h) = (ub.0 - ut.0, ub.1 - ut.1);
    let place = |m: &PlaneMut<u8>, tl: Pt| {
        let mut g = Grid::new(w, h, false);
        for y in 0..m.height() as i32 {
            for (x, &v) in m.row(y as usize).iter().enumerate() {
                g.set(y + tl.1 - ut.1, x as i32 + tl.0 - ut.0, v != 0);
            }
        }
        g
    };
    let (u1, u2) = (place(m1, a.tl), place(m2, b.tl));
    let mut dp = Dp {
        color_grad,
        union_tl: ut,
        w,
        h,
        contour1: contour(&u1),
        contour2: contour(&u2),
        labels: Grid::new(w, h, 0),
        states: Vec::new(),
        tls: Vec::new(),
        brs: Vec::new(),
        contours: Vec::new(),
        edges: BTreeSet::new(),
    };
    dp.find_components(&u1, &u2);
    dp.find_edges();
    dp.resolve_conflicts(a, b);
    update_masks(&dp, a.tl, b.tl, m1, m2);
}

fn update_masks(dp: &Dp, tl1: Pt, tl2: Pt, m1: &mut PlaneMut<u8>, m2: &mut PlaneMut<u8>) {
    let (d1, d2) = ((dp.union_tl.0 - tl1.0, dp.union_tl.1 - tl1.1), (dp.union_tl.0 - tl2.0, dp.union_tl.1 - tl2.1));
    for y in 0..m2.height() as i32 {
        for x in 0..m2.width() as i32 {
            let l = dp.labels.at(y - d2.1, x - d2.0);
            if l > 0 && dp.states[(l - 1) as usize] & FIRST != 0 && m1.row((y - d2.1 + d1.1) as usize)[(x - d2.0 + d1.0) as usize] != 0 {
                m2.row_mut(y as usize)[x as usize] = 0;
            }
        }
    }
    for y in 0..m1.height() as i32 {
        for x in 0..m1.width() as i32 {
            let l = dp.labels.at(y - d1.1, x - d1.0);
            if l > 0 && dp.states[(l - 1) as usize] & SECOND != 0 && m2.row((y - d1.1 + d2.1) as usize)[(x - d1.0 + d2.0) as usize] != 0 {
                m1.row_mut(y as usize)[x as usize] = 0;
            }
        }
    }
}

fn trace_seam(control: &Grid<u8>, tl: Pt, s: Pt, d: Pt, horizontal: bool) -> Vec<Pt> {
    let mut p = d;
    let mut seam = vec![(p.0 + tl.0, p.1 + tl.1)];
    if horizontal {
        while p.0 != s.0 {
            match control.at(p.1, p.0) {
                2 => p.1 -= 1,
                3 => p.1 += 1,
                _ => {}
            }
            p.0 -= 1;
            seam.push((p.0 + tl.0, p.1 + tl.1));
        }
    } else {
        while p.1 != s.1 {
            match control.at(p.1, p.0) {
                2 => p.0 -= 1,
                3 => p.0 += 1,
                _ => {}
            }
            p.1 -= 1;
            seam.push((p.0 + tl.0, p.1 + tl.1));
        }
    }
    seam
}

export! {
    fn dai_stitch_dp_pair(img1: *const DaiImage, mask1: *const DaiImage, img2: *const DaiImage, mask2: *const DaiImage, tl: *const i32, cost: i32) {
        let tl = read::<i32, 4>(tl)?;
        let (p1, p2) = (src::<u8>(img1, 3)?, src::<u8>(img2, 3)?);
        let (mut m1, mut m2) = (dst::<u8>(mask1, 1)?, dst::<u8>(mask2, 1)?);
        require(m1.width() == p1.width() && m1.height() == p1.height() && m2.width() == p2.width() && m2.height() == p2.height())?;
        let limit = 1i64 << 28;
        require([p1.width(), p1.height(), p2.width(), p2.height()].iter().all(|&v| v as i64 <= limit) && tl.iter().all(|&v| (v as i64).abs() <= limit))?;
        if !(0..2).contains(&cost) {
            return Err(Error::Arg);
        }
        no_overlap(&[m1.byte_range(), m2.byte_range()], &[p1.byte_range(), p2.byte_range()])?;
        let color_grad = cost == 1;
        let image = |px: Plane<'static, u8>, tl: Pt| {
            let (gx, gy) = if color_grad { gradients(&px) } else { (Grid::new(0, 0, 0.0), Grid::new(0, 0, 0.0)) };
            Image { px, tl, gx, gy }
        };
        let (a, b) = (image(p1, (tl[0], tl[1])), image(p2, (tl[2], tl[3])));
        process(&a, &b, &mut m1, &mut m2, color_grad);
        Ok(())
    }
}
