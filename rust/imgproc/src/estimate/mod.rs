mod cameras;
mod dense;
mod homography;
mod levmarq;

use std::sync::Mutex;

use crate::abi::{export, values, values_mut, Error, Result};
use crate::par;
use homography::Pt;

const NS_PER_MATCH: f64 = 2_060.0;

fn count(n: i32) -> Result<usize> {
    if n < 0 {
        return Err(Error::Size);
    }
    Ok(n as usize)
}

fn check_offsets(offsets: &[i32]) -> Result<usize> {
    if offsets.first() != Some(&0) || offsets.windows(2).any(|w| w[1] < w[0]) {
        return Err(Error::Arg);
    }
    Ok(*offsets.last().unwrap() as usize)
}

fn points(xy: &[f32]) -> &[Pt] {
    unsafe { std::slice::from_raw_parts(xy.as_ptr() as *const Pt, xy.len() / 2) }
}

export! {
    fn dai_estimate_match_pairs(
        n_pairs: i32,
        offsets: *const i32,
        pts1: *const f32,
        pts2: *const f32,
        sizes: *const i32,
        mask: *mut u8,
        h: *mut f64,
        has_h: *mut u8,
        num_inliers: *mut i32,
        confidence: *mut f64,
    ) {
        let np = count(n_pairs)?;
        let off = values(offsets, np + 1)?;
        let total = check_offsets(off)?;
        let (p1, p2) = (points(values(pts1, total * 2)?), points(values(pts2, total * 2)?));
        let sz = values(sizes, np * 4)?;
        let (mask, h) = (values_mut(mask, total)?, values_mut(h, np * 9)?);
        let (has_h, num_inliers, confidence) = (values_mut(has_h, np)?, values_mut(num_inliers, np)?, values_mut(confidence, np)?);
        let results: Vec<Mutex<homography::PairResult>> = (0..np).map(|_| Mutex::default()).collect();
        let work = |k: usize| {
            let r = off[k] as usize..off[k + 1] as usize;
            let centre = |p: &[Pt], w: i32, hh: i32| -> Vec<Pt> {
                p.iter().map(|q| [q[0] - w as f32 * 0.5f32, q[1] - hh as f32 * 0.5f32]).collect()
            };
            let s = centre(&p1[r.clone()], sz[k * 4], sz[k * 4 + 1]);
            let d = centre(&p2[r], sz[k * 4 + 2], sz[k * 4 + 3]);
            *results[k].lock().unwrap() = homography::match_pair(&s, &d);
        };
        par::run(np, par::threads_for(total as f64 * NS_PER_MATCH).min(np.max(1)), &work);
        for (k, res) in results.into_iter().enumerate() {
            let res = res.into_inner().unwrap();
            let r = off[k] as usize..off[k + 1] as usize;
            if !res.mask.is_empty() {
                mask[r].copy_from_slice(&res.mask);
            }
            has_h[k] = res.h.is_some() as u8;
            h[k * 9..k * 9 + 9].copy_from_slice(&res.h.unwrap_or([0.0; 9]));
            num_inliers[k] = res.num_inliers;
            confidence[k] = res.confidence;
        }
        Ok(())
    }

    fn dai_estimate_component(n: i32, confidence: *const f64, threshold: f32, indices: *mut i32, kept: *mut i32) {
        let n = count(n)?;
        let conf = values(confidence, n * n)?;
        let (indices, kept) = (values_mut(indices, n)?, values_mut(kept, 1)?);
        let comp = cameras::biggest_component(n, conf, threshold);
        for (o, &i) in indices.iter_mut().zip(&comp) {
            *o = i as i32;
        }
        kept[0] = comp.len() as i32;
        Ok(())
    }

    fn dai_estimate_cameras(
        n: i32,
        sizes: *const i32,
        kp_offsets: *const i32,
        kp: *const f32,
        h: *const f64,
        has_h: *const u8,
        num_inliers: *const i32,
        confidence: *const f64,
        m_offsets: *const i32,
        matches: *const i32,
        mask: *const u8,
        n_edges: i32,
        edges: *const i32,
        conf_thresh: f64,
        wave: i32,
        cams: *mut f64,
        status: *mut i32,
    ) {
        let n = count(n)?;
        if n < 2 || !(0..=1).contains(&wave) {
            return Err(Error::Arg);
        }
        let sz = values(sizes, n * 2)?;
        let kp_off = values(kp_offsets, n + 1)?;
        let kp_all = points(values(kp, check_offsets(kp_off)? * 2)?);
        let (hh, has, inl, conf) = (values(h, n * n * 9)?, values(has_h, n * n)?, values(num_inliers, n * n)?, values(confidence, n * n)?);
        let m_off = values(m_offsets, n * n + 1)?;
        let nm = check_offsets(m_off)?;
        let (mt, mk) = (values(matches, nm * 2)?, values(mask, nm)?);
        let ne = count(n_edges)?;
        let ed = values(edges, ne * 2)?;
        let (cams, status) = (values_mut(cams, n * 13)?, values_mut(status, 1)?);
        let images: Vec<cameras::Image> = (0..n)
            .map(|i| cameras::Image { width: sz[i * 2], height: sz[i * 2 + 1], points: &kp_all[kp_off[i] as usize..kp_off[i + 1] as usize] })
            .collect();
        let mt: &[[i32; 2]] = unsafe { std::slice::from_raw_parts(mt.as_ptr() as *const [i32; 2], nm) };
        let mut pairs = Vec::with_capacity(n * n);
        for k in 0..n * n {
            let r = m_off[k] as usize..m_off[k + 1] as usize;
            let (i, j) = (k / n, k % n);
            if i < j {
                for m in &mt[r.clone()] {
                    if m[0] as usize >= images[i].points.len() || m[1] as usize >= images[j].points.len() {
                        return Err(Error::Arg);
                    }
                }
            }
            pairs.push(cameras::Pair {
                h: (has[k] != 0).then(|| hh[k * 9..k * 9 + 9].try_into().unwrap()),
                num_inliers: inl[k],
                confidence: conf[k],
                matches: &mt[r.clone()],
                mask: &mk[r],
            });
        }
        let mut sorted = Vec::with_capacity(ne);
        for e in 0..ne {
            let (a, b) = (ed[e * 2], ed[e * 2 + 1]);
            if a as usize >= n || b as usize >= n {
                return Err(Error::Arg);
            }
            sorted.push((a, b));
        }
        match cameras::estimate(&images, &pairs, &sorted, conf_thresh, wave == 1) {
            Ok(est) => {
                for (c, out) in est.iter().zip(cams.chunks_exact_mut(13)) {
                    out[..4].copy_from_slice(&[c.focal, 1.0, c.ppx, c.ppy]);
                    for (o, &r) in out[4..].iter_mut().zip(&c.r) {
                        *o = r as f64;
                    }
                }
                status[0] = 0;
                Ok(())
            }
            Err(cameras::Failure::Adjust) => {
                status[0] = 3;
                Ok(())
            }
            Err(cameras::Failure::Exception) => Err(Error::Arg),
        }
    }
}
