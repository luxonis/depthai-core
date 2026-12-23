// Ported from OpenCV 4.11.0 modules/imgproc/include/opencv2/imgproc/detail/gcgraph.hpp, license: notices/opencv-derived-LICENSE

const NULL: u32 = u32::MAX;
const TERMINAL: i32 = -1;
const ORPHAN: i32 = -2;

#[repr(C, align(32))]
struct Vtx {
    next: u32,
    parent: i32,
    first: i32,
    ts: i32,
    dist: i32,
    weight: f32,
    t: u8,
}

const ZERO_VTX: Vtx = Vtx { next: NULL, parent: 0, first: 0, ts: 0, dist: 0, weight: 0.0, t: 0 };

#[derive(Clone)]
struct Edge {
    dst: i32,
    next: i32,
    weight: f32,
}

pub struct Broken;

pub struct GcGraph {
    vtcs: Vec<Vtx>,
    edges: Vec<Edge>,
}

impl GcGraph {
    pub fn new(vtx_count: usize, edge_count: usize) -> GcGraph {
        let mut edges = Vec::with_capacity(edge_count + 2);
        edges.resize(2, Edge { dst: 0, next: 0, weight: 0.0 });
        GcGraph { vtcs: Vec::with_capacity(vtx_count + 1), edges }
    }

    pub fn add_vtx(&mut self, weight: f32) {
        self.vtcs.push(Vtx { weight, ..ZERO_VTX });
    }

    pub fn add_edges(&mut self, i: usize, j: usize, w: f32, revw: f32) {
        assert!(self.edges.len() < i32::MAX as usize - 2);
        let n = self.edges.len() as i32;
        self.edges.push(Edge { dst: j as i32, next: self.vtcs[i].first, weight: w });
        self.vtcs[i].first = n;
        self.edges.push(Edge { dst: i as i32, next: self.vtcs[j].first, weight: revw });
        self.vtcs[j].first = n + 1;
    }

    pub fn in_source_segment(&self, i: usize) -> bool {
        self.vtcs[i].t == 0
    }

    pub fn max_flow(&mut self) -> Result<(), Broken> {
        let n = self.vtcs.len();
        let nil = n as u32;
        self.vtcs.push(Vtx { next: nil, ..ZERO_VTX });
        Flow { v: Slots(&mut self.vtcs), e: Slots(&mut self.edges), nil, last: nil, orphans: Vec::new() }.run(n)
    }
}

struct Slots<'a, T>(&'a mut [T]);

impl<T> std::ops::Index<usize> for Slots<'_, T> {
    type Output = T;
    #[inline(always)]
    fn index(&self, i: usize) -> &T {
        debug_assert!(i < self.0.len());
        unsafe { self.0.get_unchecked(i) }
    }
}

impl<T> std::ops::IndexMut<usize> for Slots<'_, T> {
    #[inline(always)]
    fn index_mut(&mut self, i: usize) -> &mut T {
        debug_assert!(i < self.0.len());
        unsafe { self.0.get_unchecked_mut(i) }
    }
}

struct Flow<'a> {
    v: Slots<'a, Vtx>,
    e: Slots<'a, Edge>,
    nil: u32,
    last: u32,
    orphans: Vec<u32>,
}

impl Flow<'_> {
    fn push_active(&mut self, u: u32) {
        self.v[u as usize].next = self.nil;
        self.v[self.last as usize].next = u;
        self.last = u;
    }

    fn run(&mut self, n: usize) -> Result<(), Broken> {
        for i in 0..n {
            if self.v[i].weight != 0.0 {
                let last = self.last as usize;
                self.v[last].next = i as u32;
                self.last = i as u32;
                let v = &mut self.v[i];
                v.dist = 1;
                v.parent = TERMINAL;
                v.t = (v.weight < 0.0) as u8;
            }
        }
        let mut first = self.v[self.nil as usize].next;
        self.v[self.last as usize].next = self.nil;
        self.v[self.nil as usize].next = NULL;
        let mut curr_ts = 0;
        loop {
            let (e0, f) = self.grow(first);
            first = f;
            if e0 <= 0 {
                return Ok(());
            }
            self.augment(e0)?;
            curr_ts += 1;
            self.adopt(curr_ts);
        }
    }

    fn grow(&mut self, mut first: u32) -> (i32, u32) {
        while first != self.nil {
            let v = first as usize;
            if self.v[v].parent != 0 {
                let vt = self.v[v].t as i32;
                let mut ei = self.v[v].first;
                while ei != 0 {
                    if self.e[(ei ^ vt) as usize].weight != 0.0 {
                        let u = self.e[ei as usize].dst as usize;
                        let (ts, dist) = (self.v[v].ts, self.v[v].dist);
                        let uu = &mut self.v[u];
                        let free = uu.parent == 0;
                        if !free && uu.t as i32 != vt {
                            return (ei ^ vt, first);
                        }
                        if free || (uu.dist > dist + 1 && uu.ts <= ts) {
                            uu.t = vt as u8;
                            uu.parent = ei ^ 1;
                            uu.ts = ts;
                            uu.dist = dist + 1;
                        }
                        if free && uu.next == NULL {
                            self.push_active(u as u32);
                        }
                    }
                    ei = self.e[ei as usize].next;
                }
            }
            first = self.v[v].next;
            self.v[v].next = NULL;
        }
        (-1, first)
    }

    fn augment(&mut self, e0: i32) -> Result<(), Broken> {
        let mut min_weight = self.e[e0 as usize].weight;
        positive(min_weight)?;
        for k in [1, 0] {
            let mut v = self.e[(e0 ^ k) as usize].dst as usize;
            loop {
                let ei = self.v[v].parent;
                if ei < 0 {
                    break;
                }
                min_weight = min(min_weight, self.e[(ei ^ k) as usize].weight);
                positive(min_weight)?;
                v = self.e[ei as usize].dst as usize;
            }
            min_weight = min(min_weight, self.v[v].weight.abs());
            positive(min_weight)?;
        }
        self.e[e0 as usize].weight -= min_weight;
        self.e[(e0 ^ 1) as usize].weight += min_weight;
        for k in [1, 0] {
            let mut v = self.e[(e0 ^ k) as usize].dst as usize;
            loop {
                let ei = self.v[v].parent;
                if ei < 0 {
                    break;
                }
                self.e[(ei ^ (k ^ 1)) as usize].weight += min_weight;
                self.e[(ei ^ k) as usize].weight -= min_weight;
                if self.e[(ei ^ k) as usize].weight == 0.0 {
                    self.orphans.push(v as u32);
                    self.v[v].parent = ORPHAN;
                }
                v = self.e[ei as usize].dst as usize;
            }
            let vv = &mut self.v[v];
            vv.weight += min_weight * (1 - k * 2) as f32;
            if vv.weight == 0.0 {
                vv.parent = ORPHAN;
                self.orphans.push(v as u32);
            }
        }
        Ok(())
    }

    fn adopt(&mut self, curr_ts: i32) {
        while let Some(v2) = self.orphans.pop() {
            let v2 = v2 as usize;
            let vt = self.v[v2].t as i32;
            let (e0, min_dist) = self.best_parent(v2, vt, curr_ts);
            self.v[v2].parent = e0;
            if e0 > 0 {
                self.v[v2].ts = curr_ts;
                self.v[v2].dist = min_dist;
                continue;
            }
            self.v[v2].ts = 0;
            let mut ei = self.v[v2].first;
            while ei != 0 {
                let u = self.e[ei as usize].dst as usize;
                let ej = self.v[u].parent;
                if self.v[u].t as i32 == vt && ej != 0 {
                    if self.e[(ei ^ (vt ^ 1)) as usize].weight != 0.0 && self.v[u].next == NULL {
                        self.push_active(u as u32);
                    }
                    if ej > 0 && self.e[ej as usize].dst as usize == v2 {
                        self.orphans.push(u as u32);
                        self.v[u].parent = ORPHAN;
                    }
                }
                ei = self.e[ei as usize].next;
            }
        }
    }

    fn best_parent(&mut self, v2: usize, vt: i32, curr_ts: i32) -> (i32, i32) {
        let (mut e0, mut min_dist) = (0, i32::MAX);
        let mut ei = self.v[v2].first;
        while ei != 0 {
            let next = self.e[ei as usize].next;
            let mut u = self.e[ei as usize].dst as usize;
            if self.e[(ei ^ (vt ^ 1)) as usize].weight == 0.0 || self.v[u].t as i32 != vt || self.v[u].parent == 0 {
                ei = next;
                continue;
            }
            let mut d = 0i32;
            loop {
                if self.v[u].ts == curr_ts {
                    d = d.saturating_add(self.v[u].dist);
                    break;
                }
                let ej = self.v[u].parent;
                d += 1;
                if ej < 0 {
                    if ej == ORPHAN {
                        d = i32::MAX - 1;
                    } else {
                        self.v[u].ts = curr_ts;
                        self.v[u].dist = 1;
                    }
                    break;
                }
                u = self.e[ej as usize].dst as usize;
            }
            d = d.saturating_add(1);
            if d < i32::MAX {
                if d < min_dist {
                    min_dist = d;
                    e0 = ei;
                }
                let mut u = self.e[ei as usize].dst as usize;
                while self.v[u].ts != curr_ts {
                    self.v[u].ts = curr_ts;
                    d -= 1;
                    self.v[u].dist = d;
                    u = self.e.0[self.v[u].parent as usize].dst as usize;
                }
            }
            ei = next;
        }
        (e0, min_dist)
    }
}

fn positive(w: f32) -> Result<(), Broken> {
    if w > 0.0 {
        Ok(())
    } else {
        Err(Broken)
    }
}

#[inline(always)]
fn min(a: f32, b: f32) -> f32 {
    if a > b {
        b
    } else {
        a
    }
}
