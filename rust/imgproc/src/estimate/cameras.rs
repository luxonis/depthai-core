// Ported from OpenCV 4.11.0 modules/stitching/src/motion_estimators.cpp, modules/stitching/src/autocalib.cpp, modules/stitching/src/util.cpp, modules/stitching/include/opencv2/stitching/detail/util_inl.hpp, modules/stitching/src/stitcher.cpp, license: notices/opencv-derived-LICENSE

use super::dense;
use super::homography::Pt;
use super::levmarq::{LevMarq, Request, Sparsity};
use crate::calib::rodrigues::{rodrigues_to_matrix, rodrigues_to_vector};
use crate::linalg::{eigen, svd, Mat};
use crate::mat3::{mul_f32, Mat3};

pub struct Image<'a> {
    pub width: i32,
    pub height: i32,
    pub points: &'a [Pt],
}

#[derive(Clone, Copy)]
pub struct Pair<'a> {
    pub h: Option<[f64; 9]>,
    pub num_inliers: i32,
    pub confidence: f64,
    pub matches: &'a [[i32; 2]],
    pub mask: &'a [u8],
}

pub type Edge = (i32, i32);

pub struct Camera {
    pub focal: f64,
    pub ppx: f64,
    pub ppy: f64,
    pub r: [f32; 9],
}

pub enum Failure {
    Adjust,
    Exception,
}

struct DisjointSets {
    parent: Vec<usize>,
    rank: Vec<i32>,
    size: Vec<i32>,
}

impl DisjointSets {
    fn new(n: usize) -> DisjointSets {
        DisjointSets { parent: (0..n).collect(), rank: vec![0; n], size: vec![1; n] }
    }

    fn find(&self, mut set: usize) -> usize {
        while set != self.parent[set] {
            set = self.parent[set];
        }
        set
    }

    fn merge(&mut self, mut s1: usize, mut s2: usize) {
        if self.rank[s2] < self.rank[s1] {
            std::mem::swap(&mut s1, &mut s2);
        }
        if self.rank[s1] == self.rank[s2] {
            self.rank[s2] += 1;
        }
        self.parent[s1] = s2;
        self.size[s2] += self.size[s1];
    }
}

pub fn biggest_component(n: usize, confidence: &[f64], threshold: f32) -> Vec<usize> {
    let mut comps = DisjointSets::new(n);
    for i in 0..n {
        for j in 0..n {
            if confidence[i * n + j] < threshold as f64 {
                continue;
            }
            let (c1, c2) = (comps.find(i), comps.find(j));
            if c1 != c2 {
                comps.merge(c1, c2);
            }
        }
    }
    let mut max_comp = 0;
    for (k, &s) in comps.size.iter().enumerate() {
        if s > comps.size[max_comp] {
            max_comp = k;
        }
    }
    (0..n).filter(|&i| comps.find(i) == max_comp).collect()
}

pub struct Tree {
    adj: Vec<Vec<usize>>,
    pub centers: Vec<usize>,
}

impl Tree {
    fn walk(&self, start: usize, mut body: impl FnMut(usize, usize)) {
        let mut was = vec![false; self.adj.len()];
        let mut queue = std::collections::VecDeque::new();
        was[start] = true;
        queue.push_back(start);
        while let Some(v) = queue.pop_front() {
            for &to in &self.adj[v] {
                if !was[to] {
                    body(v, to);
                    was[to] = true;
                    queue.push_back(to);
                }
            }
        }
    }
}

pub fn spanning_tree(n: usize, sorted: &[Edge]) -> Option<Tree> {
    let mut comps = DisjointSets::new(n);
    let mut tree = Tree { adj: vec![Vec::new(); n], centers: Vec::new() };
    for &(from, to) in sorted {
        let (from, to) = (from as usize, to as usize);
        let (c1, c2) = (comps.find(from), comps.find(to));
        if c1 != c2 {
            comps.merge(c1, c2);
            tree.adj[from].push(to);
            tree.adj[to].push(from);
        }
    }
    let mut max_dists = vec![0; n];
    for leaf in (0..n).filter(|&i| tree.adj[i].len() == 1) {
        let mut cur = vec![0; n];
        tree.walk(leaf, |from, to| cur[to] = cur[from] + 1);
        for j in 0..n {
            max_dists[j] = max_dists[j].max(cur[j]);
        }
    }
    let min_max = max_dists.iter().copied().min().unwrap_or(0);
    tree.centers = (0..n).filter(|&i| max_dists[i] == min_max).collect();
    (!tree.centers.is_empty() && tree.centers.len() <= 2).then_some(tree)
}

fn focals_from_homography(h: &[f64; 9]) -> Option<(f64, f64)> {
    let pick = |mut v1: f64, mut v2: f64, mut d1: f64, mut d2: f64| {
        if v1 < v2 {
            std::mem::swap(&mut v1, &mut v2);
            std::mem::swap(&mut d1, &mut d2);
        }
        if v1 > 0.0 && v2 > 0.0 {
            Some(if d1.abs() > d2.abs() { v1 } else { v2 }.sqrt())
        } else if v1 > 0.0 {
            Some(v1.sqrt())
        } else {
            None
        }
    };
    let d1 = h[6] * h[7];
    let d2 = (h[7] - h[6]) * (h[7] + h[6]);
    let v1 = -(h[0] * h[1] + h[3] * h[4]) / d1;
    let v2 = (h[0] * h[0] + h[3] * h[3] - h[1] * h[1] - h[4] * h[4]) / d2;
    let f1 = pick(v1, v2, d1, d2);
    let d1 = h[0] * h[3] + h[1] * h[4];
    let d2 = h[0] * h[0] + h[1] * h[1] - h[3] * h[3] - h[4] * h[4];
    let v1 = -h[2] * h[5] / d1;
    let v2 = (h[5] * h[5] - h[2] * h[2]) / d2;
    let f0 = pick(v1, v2, d1, d2);
    Some((f0?, f1?))
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    if v.len() % 2 == 1 {
        v[v.len() / 2]
    } else {
        (v[v.len() / 2 - 1] + v[v.len() / 2]) * 0.5
    }
}

fn estimate_focal(images: &[Image], pairs: &[Pair]) -> f64 {
    let n = images.len();
    let mut all = Vec::new();
    for p in pairs {
        if let Some((f0, f1)) = p.h.as_ref().and_then(focals_from_homography) {
            all.push((f0 * f1).sqrt());
        }
    }
    if all.len() as i64 >= n as i64 - 1 {
        median(all)
    } else {
        let sum: f64 = images.iter().fold(0.0, |s, im| s + (im.width + im.height) as f64);
        sum / n as f64
    }
}

fn inverse_or_zero(m: &Mat3) -> Mat3 {
    m.inverse().unwrap_or(Mat3([0.0; 9]))
}

fn homography_estimator(images: &[Image], pairs: &[Pair], tree: &Tree) -> Vec<Camera> {
    let n = images.len();
    let focal = estimate_focal(images, pairs);
    let k = Mat3([focal, 0.0, 0.0, 0.0, focal, 0.0, 0.0, 0.0, 1.0]);
    let k_inv = inverse_or_zero(&k);
    let mut rs = vec![Mat3::IDENTITY; n];
    tree.walk(tree.centers[0], |from, to| {
        let h = pairs[from * n + to].h.map(Mat3).unwrap_or(Mat3([0.0; 9]));
        rs[to] = rs[from].mul(&k_inv.mul(&inverse_or_zero(&h)).mul(&k));
    });
    let camera = |(im, r): (&Image, Mat3)| Camera { focal, ppx: 0.5 * im.width as f64, ppy: 0.5 * im.height as f64, r: r.0.map(|v| v as f32) };
    images.iter().zip(rs).map(camera).collect()
}

struct Ray<'a> {
    images: &'a [Image<'a>],
    edges: Vec<(usize, usize)>,
    rows: Vec<usize>,
    inliers: Vec<Vec<[usize; 2]>>,
}

#[inline(always)]
fn ray(h: &Mat3, q: Pt) -> [f64; 3] {
    let (x, y) = (q[0] as f64, q[1] as f64);
    let h = &h.0;
    let (mut a, mut b, mut c) = (h[0] * x + h[1] * y + h[2], h[3] * x + h[4] * y + h[5], h[6] * x + h[7] * y + h[8]);
    let len = (a * a + b * b + c * c).sqrt();
    a /= len;
    b /= len;
    c /= len;
    [a, b, c]
}

#[inline(always)]
fn ray_error(mult: f64, r1: &[f64; 3], r2: &[f64; 3], out: &mut [f64]) {
    out[0] = mult * (r1[0] - r2[0]);
    out[1] = mult * (r1[1] - r2[1]);
    out[2] = mult * (r1[2] - r2[2]);
}

impl Ray<'_> {
    fn h_of(&self, p: &[f64], i: usize) -> Mat3 {
        let r = Mat3(rodrigues_to_matrix(&[p[i * 4 + 1], p[i * 4 + 2], p[i * 4 + 3]]));
        let f = p[i * 4];
        let im = &self.images[i];
        let k = Mat3([f, 0.0, im.width as f64 * 0.5, 0.0, f, im.height as f64 * 0.5, 0.0, 0.0, 1.0]);
        r.mul(&inverse_or_zero(&k))
    }

    fn rays(&self, hs: &[Mat3]) -> Vec<Vec<[[f64; 3]; 2]>> {
        let mut out = Vec::with_capacity(self.edges.len());
        for (e, &(a, b)) in self.edges.iter().enumerate() {
            let (pa, pb) = (self.images[a].points, self.images[b].points);
            out.push(self.inliers[e].iter().map(|q| [ray(&hs[a], pa[q[0]]), ray(&hs[b], pb[q[1]])]).collect());
        }
        out
    }

    fn errors(&self, p: &[f64], rays: &[Vec<[[f64; 3]; 2]>], err: &mut [f64]) {
        for (e, &(a, b)) in self.edges.iter().enumerate() {
            let mult = (p[a * 4] * p[b * 4]).sqrt();
            for (k, r) in rays[e].iter().enumerate() {
                ray_error(mult, &r[0], &r[1], &mut err[self.rows[e] + 3 * k..]);
            }
        }
    }

    fn edge_errors_moved(&self, p: &[f64], e: usize, i: usize, h: &Mat3, rays: &[[[f64; 3]; 2]], out: &mut [f64]) {
        let (a, b) = self.edges[e];
        let mult = (p[a * 4] * p[b * 4]).sqrt();
        let pts = self.images[i].points;
        for (k, (q, r)) in self.inliers[e].iter().zip(rays).enumerate() {
            let o = &mut out[3 * k..3 * k + 3];
            if i == a {
                ray_error(mult, &ray(h, pts[q[0]]), &r[1], o);
            } else {
                ray_error(mult, &r[0], &ray(h, pts[q[1]]), o);
            }
        }
    }

    fn jacobian(&self, p: &mut [f64], rays: &[Vec<[[f64; 3]; 2]>], base: &[f64], jac: &mut [f64]) {
        const STEP: f64 = 1e-3;
        let np = p.len();
        let mut e1 = vec![0.0; base.len()];
        let mut e2 = vec![0.0; base.len()];
        for i in 0..self.images.len() {
            for j in 0..4 {
                let col = i * 4 + j;
                let val = p[col];
                p[col] = val - STEP;
                let h_minus = self.h_of(p, i);
                p[col] = val + STEP;
                let h_plus = self.h_of(p, i);
                for (e, edge_rays) in rays.iter().enumerate() {
                    let (a, b) = self.edges[e];
                    let rows = self.rows[e]..self.rows[e + 1];
                    if a != i && b != i {
                        for r in rows {
                            #[allow(clippy::eq_op, reason = "OpenCV computes (e - e) / h here: 0, or NaN for a non-finite error")]
                            let d = (base[r] - base[r]) / (2.0 * STEP);
                            jac[r * np + col] = d;
                        }
                        continue;
                    }
                    p[col] = val - STEP;
                    self.edge_errors_moved(p, e, i, &h_minus, edge_rays, &mut e1[rows.clone()]);
                    p[col] = val + STEP;
                    self.edge_errors_moved(p, e, i, &h_plus, edge_rays, &mut e2[rows.clone()]);
                    for r in rows {
                        jac[r * np + col] = (e2[r] - e1[r]) / (2.0 * STEP);
                    }
                }
                p[col] = val;
            }
        }
    }
}

fn initial_params(c: &Camera) -> [f64; 4] {
    let (u, vt) = svd(&Mat::from_vec(3, 3, c.r.to_vec()));
    let mut r = mul_f32(&std::array::from_fn(|i| u.data[i]), &std::array::from_fn(|i| vt.data[i]));
    if Mat3::from_f32(&r).det() < 0.0 {
        dense::scale_f32(&mut r, -1.0);
    }
    let v = rodrigues_to_vector(&r);
    [c.focal, v[0] as f64, v[1] as f64, v[2] as f64]
}

fn bundle_adjust(images: &[Image], pairs: &[Pair], tree: &Tree, cams: &mut [Camera], conf_thresh: f64) -> Result<(), Failure> {
    let n = images.len();
    let mut edges = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            if pairs[i * n + j].confidence > conf_thresh {
                edges.push((i, j));
            }
        }
    }
    let mut rows = vec![0usize];
    for &(i, j) in &edges {
        rows.push(rows.last().unwrap() + 3 * pairs[i * n + j].num_inliers.max(0) as usize);
    }
    let total = *rows.last().unwrap();
    if total == 0 {
        return Err(Failure::Exception);
    }
    for (e, &(i, j)) in edges.iter().enumerate() {
        let p = &pairs[i * n + j];
        if p.mask.len() != p.matches.len() || p.mask.iter().filter(|&&m| m != 0).count() * 3 != rows[e + 1] - rows[e] {
            return Err(Failure::Exception);
        }
    }
    let inliers = edges
        .iter()
        .map(|&(i, j)| {
            let p = &pairs[i * n + j];
            p.matches.iter().zip(p.mask).filter(|(_, &m)| m != 0).map(|(m, _)| [m[0] as usize, m[1] as usize]).collect()
        })
        .collect();
    let sparsity = Sparsity { edges: edges.iter().enumerate().map(|(e, &(a, b))| (a, b, rows[e]..rows[e + 1])).collect() };
    let ray = Ray { images, edges, rows, inliers };
    let params: Vec<f64> = cams.iter().flat_map(initial_params).collect();
    let mut lm = LevMarq::new(params, total, sparsity);
    let mut p = lm.param.clone();
    while let Some(req) = lm.update() {
        p.copy_from_slice(&lm.param);
        let hs: Vec<Mat3> = (0..n).map(|i| ray.h_of(&p, i)).collect();
        let rays = ray.rays(&hs);
        let mut err = std::mem::take(&mut lm.err);
        ray.errors(&p, &rays, &mut err);
        if req == Request::ErrAndJac {
            let mut jac = std::mem::take(&mut lm.j);
            ray.jacobian(&mut p, &rays, &err, &mut jac);
            lm.j = jac;
        }
        lm.err = err;
    }
    p.copy_from_slice(&lm.param);
    if p.iter().any(|v| v.is_nan()) {
        return Err(Failure::Adjust);
    }
    for (i, c) in cams.iter_mut().enumerate() {
        c.focal = p[i * 4];
        c.r = rodrigues_to_matrix(&[p[i * 4 + 1], p[i * 4 + 2], p[i * 4 + 3]]).map(|v| v as f32);
    }
    let r_inv = Mat3::from_f32(&cams[tree.centers[0]].r).inverse().map_or([0.0; 9], Mat3::to_f32);
    for c in cams.iter_mut() {
        c.r = mul_f32(&r_inv, &c.r);
    }
    Ok(())
}

fn wave_correct(cams: &mut [Camera]) {
    let mut moment = [0.0f32; 9];
    for Camera { r, .. } in cams.iter() {
        let col = [r[0], r[3], r[6]];
        for a in 0..3 {
            for b in 0..3 {
                moment[a * 3 + b] += col[a] * col[b];
            }
        }
    }
    let (_, vecs) = eigen(moment.to_vec(), 3);
    let mut rg1 = [vecs[6], vecs[7], vecs[8]];
    let mut img_k = [0.0f32; 3];
    for Camera { r, .. } in cams.iter() {
        img_k[0] += r[2];
        img_k[1] += r[5];
        img_k[2] += r[8];
    }
    let mut rg0 = dense::cross_f32(&rg1, &img_k);
    let rg0_norm = dense::norm_l2_f32(&rg0);
    if rg0_norm <= f64::MIN_POSITIVE {
        return;
    }
    dense::scale_f32(&mut rg0, 1.0 / rg0_norm);
    let rg2 = dense::cross_f32(&rg0, &rg1);
    let conf = cams.iter().fold(0.0, |s, c| s + (0..3).fold(0.0, |d, k| d + rg0[k] as f64 * c.r[k * 3] as f64));
    if conf < 0.0 {
        dense::scale_f32(&mut rg0, -1.0);
        dense::scale_f32(&mut rg1, -1.0);
    }
    let rot = [rg0[0], rg0[1], rg0[2], rg1[0], rg1[1], rg1[2], rg2[0], rg2[1], rg2[2]];
    for c in cams.iter_mut() {
        c.r = mul_f32(&rot, &c.r);
    }
}

pub fn estimate(images: &[Image], pairs: &[Pair], sorted_edges: &[Edge], conf_thresh: f64, wave: bool) -> Result<Vec<Camera>, Failure> {
    let tree = spanning_tree(images.len(), sorted_edges).ok_or(Failure::Exception)?;
    let mut cams = homography_estimator(images, pairs, &tree);
    bundle_adjust(images, pairs, &tree, &mut cams, conf_thresh)?;
    if wave {
        wave_correct(&mut cams);
    }
    Ok(cams)
}
