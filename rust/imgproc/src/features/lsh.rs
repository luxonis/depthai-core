// Ported from OpenCV 4.11.0 modules/flann/include/opencv2/flann/lsh_index.h, modules/stitching/src/matchers.cpp, modules/features2d/src/matchers.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{export, require, src, DaiImage, Error};
use crate::par;
use crate::plane::Plane;
use crate::rng::Rng;

const TABLES: usize = 12;
const KEY_BITS: usize = 20;
const DESC_BYTES: usize = 32;
const NONE: (i32, u32) = (i32::MAX, 0);
#[cfg(target_arch = "aarch64")]
const NS_PER_QUERY: f64 = 10000.0;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_QUERY: f64 = 5000.0;

pub struct Match {
    pub query: i32,
    pub train: i32,
}

export! {
    fn dai_features_match(desc1: *const DaiImage, desc2: *const DaiImage, match_conf: f32, rng_state: *mut u64, queries: *mut i32, trains: *mut i32, capacity: u32, count: *mut u32) {
        let (d1, d2) = (src::<u8>(desc1, 1)?, src::<u8>(desc2, 1)?);
        require(d1.width() == DESC_BYTES && d2.width() == DESC_BYTES && d1.height() >= 2 && d2.height() >= 2)?;
        require(capacity as usize >= d1.height() + d2.height())?;
        if rng_state.is_null() || queries.is_null() || trains.is_null() || count.is_null() {
            return Err(Error::Null);
        }
        unsafe {
            let mut rng = Rng { state: *rng_state };
            let m = match_pair(&d1, &d2, match_conf, &mut rng);
            for (i, x) in m.iter().enumerate() {
                *queries.add(i) = x.query;
                *trains.add(i) = x.train;
            }
            *count = m.len() as u32;
            *rng_state = rng.state;
        }
        Ok(())
    }
}

pub fn match_pair(d1: &Plane<u8>, d2: &Plane<u8>, match_conf: f32, rng: &mut Rng) -> Vec<Match> {
    let ratio = 1.0f32 - match_conf;
    let mut out = Vec::new();
    let mut pairs = std::collections::HashSet::new();
    let clear = |m0: (i32, u32), m1: (i32, u32)| m1 != NONE && (m0.0 as f32) < ratio * m1.0 as f32;
    for (i, [m0, m1]) in Index::build(d2, rng).knn2_all(d1).into_iter().enumerate() {
        if clear(m0, m1) {
            out.push(Match { query: i as i32, train: m0.1 as i32 });
            pairs.insert((i as u32, m0.1));
        }
    }
    for (j, [m0, m1]) in Index::build(d1, rng).knn2_all(d2).into_iter().enumerate() {
        if clear(m0, m1) && !pairs.contains(&(m0.1, j as u32)) {
            out.push(Match { query: m0.1 as i32, train: j as i32 });
        }
    }
    out
}

struct Table {
    bits: [u16; KEY_BITS],
    used: Vec<u64>,
    rank: Vec<u32>,
    starts: Vec<u32>,
    features: Vec<u32>,
}

impl Table {
    fn new(rng: &mut Rng) -> Table {
        let mut idx: Vec<i32> = (0..(DESC_BYTES * 8) as i32).collect();
        rng.shuffle(&mut idx);
        let mut bits: [u16; KEY_BITS] = std::array::from_fn(|i| idx[i] as u16);
        bits.sort_unstable();
        let words = (1 << KEY_BITS) / 64;
        Table { bits, used: vec![0u64; words], rank: vec![0u32; words], starts: Vec::new(), features: Vec::new() }
    }

    #[inline(always)]
    fn key(&self, f: &[u8]) -> u32 {
        let mut key = 0u32;
        for (k, &b) in self.bits.iter().enumerate() {
            key |= (((f[(b >> 3) as usize] >> (b & 7)) & 1) as u32) << k;
        }
        key
    }

    fn add_all(&mut self, data: &Plane<u8>) {
        let mut entries: Vec<(u32, u32)> = (0..data.height()).map(|i| (self.key(data.row(i)), i as u32)).collect();
        entries.sort_by_key(|e| e.0);
        for (i, &(k, f)) in entries.iter().enumerate() {
            if i == 0 || entries[i - 1].0 != k {
                self.starts.push(i as u32);
                self.used[(k >> 6) as usize] |= 1 << (k & 63);
            }
            self.features.push(f);
        }
        self.starts.push(entries.len() as u32);
        let mut before = 0u32;
        for (r, w) in self.rank.iter_mut().zip(&self.used) {
            *r = before;
            before += w.count_ones();
        }
    }

    #[inline(always)]
    fn bucket(&self, key: u32) -> &[u32] {
        let (word, bit) = ((key >> 6) as usize, key & 63);
        let w = self.used[word];
        if (w >> bit) & 1 == 0 {
            return &[];
        }
        let r = (self.rank[word] + (w & ((1u64 << bit) - 1)).count_ones()) as usize;
        &self.features[self.starts[r] as usize..self.starts[r + 1] as usize]
    }
}

struct Index<'a> {
    data: Plane<'a, u8>,
    tables: Vec<Table>,
    xor_masks: Vec<u32>,
}

impl<'a> Index<'a> {
    fn build(data: &Plane<'a, u8>, rng: &mut Rng) -> Index<'a> {
        let tables = (0..TABLES)
            .map(|_| {
                let mut t = Table::new(rng);
                t.add_all(data);
                t
            })
            .collect();
        let mut xor_masks = Vec::new();
        fill_xor_mask(0, KEY_BITS as i32, 2, &mut xor_masks);
        Index { data: *data, tables, xor_masks }
    }

    fn knn2_all(&self, queries: &Plane<u8>) -> Vec<[(i32, u32); 2]> {
        let mut out = vec![[NONE; 2]; queries.height()];
        let ptr = SendPtr(out.as_mut_ptr());
        par::rows(queries.height(), 1, queries.height() as f64 * NS_PER_QUERY, |r| {
            let p = &ptr;
            for i in r {
                unsafe { *p.0.add(i) = self.knn2(queries.row(i)) };
            }
        });
        out
    }

    #[inline(always)]
    fn knn2(&self, q: &[u8]) -> [(i32, u32); 2] {
        let mut best = [NONE; 2];
        for t in &self.tables {
            let key = t.key(q);
            for &m in &self.xor_masks {
                for &f in t.bucket(key ^ m) {
                    let c = (hamming(q, self.data.row(f as usize)), f);
                    if c.0 < best[1].0 && c != best[0] {
                        best = if c < best[0] { [c, best[0]] } else { [best[0], c] };
                    }
                }
            }
        }
        best
    }
}

struct SendPtr<T>(*mut T);
unsafe impl<T> Sync for SendPtr<T> {}

fn fill_xor_mask(key: u32, lowest_index: i32, level: u32, out: &mut Vec<u32>) {
    out.push(key);
    if level == 0 {
        return;
    }
    for index in (0..lowest_index).rev() {
        fill_xor_mask(key | (1 << index), index, level - 1, out);
    }
}

#[inline(always)]
fn hamming(a: &[u8], b: &[u8]) -> i32 {
    let mut n = 0;
    for (x, y) in a[..DESC_BYTES].chunks_exact(8).zip(b[..DESC_BYTES].chunks_exact(8)) {
        let (x, y) = (u64::from_le_bytes(x.try_into().unwrap()), u64::from_le_bytes(y.try_into().unwrap()));
        n += (x ^ y).count_ones() as i32;
    }
    n
}
