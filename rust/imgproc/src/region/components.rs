// Ported from OpenCV 4.11.0 modules/imgproc/src/connectedcomponents.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, values_mut, DaiImage, Error};
use crate::plane::{Plane, PlaneMut};

use super::scan;

pub const STAT_COLUMNS: usize = 5;

export! {
    fn dai_region_components8(src_img: *const DaiImage, labels_img: *const DaiImage, stats: *mut i32, capacity: i32, count: *mut i32) {
        let (s, mut l) = (src::<u8>(src_img, 1)?, dst::<i32>(labels_img, 1)?);
        require(s.width() == l.width() && s.height() == l.height() && capacity >= 0)?;
        if stats.is_null() || count.is_null() {
            return Err(Error::Null);
        }
        let rows = capacity as usize * STAT_COLUMNS;
        let table = (stats as *const u8, stats.wrapping_add(rows) as *const u8);
        no_overlap(&[l.byte_range(), table], &[s.byte_range()])?;
        let out = values_mut(stats, rows)?;
        let runs = Runs::new(&s);
        let roots = runs.roots();
        let n = roots.len() + 1;
        values_mut(count, 1)?[0] = n as i32;
        require(n * STAT_COLUMNS <= out.len())?;
        label(&runs, &roots, &mut l, out);
        Ok(())
    }
}

struct Runs {
    width: usize,
    span: Vec<(u32, u32)>,
    rows: Vec<usize>,
    parent: Vec<u32>,
}

impl Runs {
    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] as usize != x {
            let p = self.parent[self.parent[x] as usize];
            self.parent[x] = p;
            x = p as usize;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        self.parent[ra.max(rb)] = ra.min(rb) as u32;
    }

    fn join(&mut self, y: usize) {
        let (mut i, mut j) = (self.rows[y - 1], self.rows[y]);
        while i < self.rows[y] && j < self.span.len() {
            let ((a0, a1), (b0, b1)) = (self.span[i], self.span[j]);
            if a0 <= b1 && b0 <= a1 {
                self.union(i, j);
            }
            if a1 <= b1 {
                i += 1;
            } else {
                j += 1;
            }
        }
    }

    fn new(s: &Plane<u8>) -> Runs {
        let mut r = Runs { width: s.width(), span: Vec::new(), rows: Vec::with_capacity(s.height() + 1), parent: Vec::new() };
        for y in 0..s.height() {
            r.rows.push(r.span.len());
            for (a, b) in scan::nonzero_runs(s.row(y)) {
                r.parent.push(r.span.len() as u32);
                r.span.push((a as u32, b as u32));
            }
            if y > 0 {
                r.join(y);
            }
        }
        r.rows.push(r.span.len());
        for x in 0..r.parent.len() {
            r.parent[x] = r.parent[r.parent[x] as usize];
        }
        r
    }
}

impl Runs {
    fn roots(&self) -> Vec<usize> {
        let blocks_per_row = self.width.div_ceil(2);
        let mut first = vec![u64::MAX; self.span.len()];
        for y in 0..self.rows.len() - 1 {
            for r in self.rows[y]..self.rows[y + 1] {
                let root = self.parent[r] as usize;
                let key = (y / 2 * blocks_per_row + self.span[r].0 as usize / 2) as u64;
                first[root] = first[root].min(key);
            }
        }
        let mut roots: Vec<usize> = (0..self.span.len()).filter(|&r| self.parent[r] as usize == r).collect();
        roots.sort_unstable_by_key(|&r| first[r]);
        roots
    }
}

fn label(runs: &Runs, roots: &[usize], l: &mut PlaneMut<i32>, out: &mut [i32]) {
    let mut number = vec![0i32; runs.span.len()];
    for (k, &r) in roots.iter().enumerate() {
        number[r] = k as i32 + 1;
    }
    let mut stats = vec![Stat::EMPTY; roots.len() + 1];
    for y in 0..l.height() {
        let row = l.row_mut(y);
        row.fill(0);
        let mut covered = 0;
        for r in runs.rows[y]..runs.rows[y + 1] {
            let label = number[runs.parent[r] as usize];
            let (a, b) = (runs.span[r].0 as usize, runs.span[r].1 as usize);
            row[a..b].fill(label);
            stats[label as usize].add(y, a, b);
            covered += b - a;
        }
        background(&mut stats[0], y, runs.width, &runs.span[runs.rows[y]..runs.rows[y + 1]], covered);
    }
    for (o, st) in out.chunks_exact_mut(STAT_COLUMNS).zip(&stats) {
        o.copy_from_slice(&st.finish());
    }
}

#[derive(Clone, Copy)]
struct Stat {
    left: i32,
    top: i32,
    right: i32,
    bottom: i32,
    area: i32,
}

impl Stat {
    const EMPTY: Stat = Stat { left: i32::MAX, top: i32::MAX, right: i32::MIN, bottom: i32::MIN, area: 0 };

    fn add(&mut self, y: usize, a: usize, b: usize) {
        self.left = self.left.min(a as i32);
        self.right = self.right.max(b as i32 - 1);
        self.top = self.top.min(y as i32);
        self.bottom = self.bottom.max(y as i32);
        self.area += (b - a) as i32;
    }

    fn finish(&self) -> [i32; STAT_COLUMNS] {
        if self.area > 0 {
            [self.left, self.top, self.right - self.left + 1, self.bottom - self.top + 1, self.area]
        } else {
            [-1, self.top, 0, 0, 0]
        }
    }
}

fn background(bg: &mut Stat, y: usize, w: usize, spans: &[(u32, u32)], covered: usize) {
    if covered == w {
        return;
    }
    let left = if spans.first().is_some_and(|s| s.0 == 0) { spans[0].1 as usize } else { 0 };
    let right = if spans.last().is_some_and(|s| s.1 as usize == w) { spans[spans.len() - 1].0 as usize - 1 } else { w - 1 };
    bg.add(y, left, right + 1);
    bg.area += (w - covered) as i32 - (right + 1 - left) as i32;
}
