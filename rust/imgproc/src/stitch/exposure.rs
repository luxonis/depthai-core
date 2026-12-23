// Ported from OpenCV 4.11.0 modules/stitching/src/exposure_compensate.cpp, license: notices/opencv-derived-LICENSE

use super::by3;
use crate::abi::{dst, export, no_overlap, require, src, values, values_mut, zeros, DaiImage, Error, Result};
use crate::linalg::solve_lu;
use crate::num::saturate_cast;
use crate::plane::Plane;
use crate::{par, simd};

const ALPHA: f64 = 0.01;
const BETA: f64 = 100.0;
#[cfg(target_arch = "aarch64")]
const APPLY_NS_PER_PX: f64 = 3.0;
#[cfg(not(target_arch = "aarch64"))]
const APPLY_NS_PER_PX: f64 = 1.0;

struct Block<'a> {
    img: Plane<'a, u8>,
    mask: Plane<'a, u8>,
    tl: (i32, i32),
}

struct Grid {
    first: usize,
    tl: (i32, i32),
    size: (i32, i32),
    step: (i32, i32),
    cols: i32,
}

impl Grid {
    fn touching(&self, x0: i32, y0: i32, x1: i32, y1: i32) -> impl Iterator<Item = usize> + '_ {
        let range = |a: i32, b: i32, tl: i32, size: i32, step: i32| {
            let (a, b) = ((a - tl).max(0), (b - tl).min(size));
            if a >= b {
                0..0
            } else {
                a / step..(b - 1) / step + 1
            }
        };
        let rx = range(x0, x1, self.tl.0, self.size.0, self.step.0);
        let ry = range(y0, y1, self.tl.1, self.size.1, self.step.1);
        ry.flat_map(move |by| rx.clone().map(move |bx| self.first + (by * self.cols + bx) as usize))
    }
}

fn blocks<'a>(images: &[Plane<'a, u8>], masks: &[Plane<'a, u8>], corners: &[(i32, i32)], bw: i32, bh: i32) -> (Vec<Block<'a>>, Vec<Grid>) {
    let (mut out, mut grids) = (Vec::new(), Vec::new());
    for ((img, mask), &c) in images.iter().zip(masks).zip(corners) {
        let (w, h) = (img.width() as i32, img.height() as i32);
        let (nx, ny) = ((w + bw - 1) / bw, (h + bh - 1) / bh);
        let (sw, sh) = ((w + nx - 1) / nx, (h + ny - 1) / ny);
        grids.push(Grid { first: out.len(), tl: c, size: (w, h), step: (sw, sh), cols: nx });
        for by in 0..ny {
            for bx in 0..nx {
                let (x0, y0) = (bx * sw, by * sh);
                let (x1, y1) = ((x0 + sw).min(w), (y0 + sh).min(h));
                let crop = |p: &Plane<'a, u8>| p.crop(x0 as usize, y0 as usize, (x1 - x0) as usize, (y1 - y0) as usize);
                out.push(Block { img: crop(img), mask: crop(mask), tl: (c.0 + x0, c.1 + y0) });
            }
        }
    }
    (out, grids)
}

fn pair_sums(a: &Block, b: &Block) -> (i32, f64, f64) {
    let (x0, y0) = (a.tl.0.max(b.tl.0), a.tl.1.max(b.tl.1));
    let x1 = (a.tl.0 + a.img.width() as i32).min(b.tl.0 + b.img.width() as i32);
    let y1 = (a.tl.1 + a.img.height() as i32).min(b.tl.1 + b.img.height() as i32);
    let (mut count, mut s1, mut s2) = (0i32, 0f64, 0f64);
    let norm = |p: &[u8]| (p[0] as f64 * p[0] as f64 + p[1] as f64 * p[1] as f64 + p[2] as f64 * p[2] as f64).sqrt();
    for y in y0..y1 {
        let (ya, yb) = ((y - a.tl.1) as usize, (y - b.tl.1) as usize);
        let (ia, ib, ma, mb) = (a.img.row(ya), b.img.row(yb), a.mask.row(ya), b.mask.row(yb));
        for x in x0..x1 {
            let (xa, xb) = ((x - a.tl.0) as usize, (x - b.tl.0) as usize);
            if ma[xa] == 255 && mb[xb] == 255 {
                count += 1;
                s1 += norm(&ia[xa * 3..xa * 3 + 3]);
                s2 += norm(&ib[xb * 3..xb * 3 + 3]);
            }
        }
    }
    (count, s1, s2)
}

struct Pair {
    j: usize,
    n: i32,
    iij: f64,
    iji: f64,
}

fn gains(blocks: &[Block], grids: &[Grid]) -> Result<Vec<f64>> {
    let n = blocks.len();
    let mut adj: Vec<Vec<Pair>> = (0..n).map(|_| Vec::new()).collect();
    let mut skip = vec![true; n];
    for i in 0..n {
        let a = &blocks[i];
        let (x0, y0) = a.tl;
        let (x1, y1) = (x0 + a.img.width() as i32, y0 + a.img.height() as i32);
        for g in grids {
            for j in g.touching(x0, y0, x1, y1).filter(|&j| j >= i) {
                let (count, s1, s2) = pair_sums(a, &blocks[j]);
                let nij = count.max(1);
                let (iij, iji) = (s1 / nij as f64, s2 / nij as f64);
                if count != 0 && i != j {
                    skip[i] = false;
                    skip[j] = false;
                }
                adj[i].push(Pair { j, n: nij, iij, iji });
                if i != j {
                    adj[j].push(Pair { j: i, n: nij, iij: iji, iji: iij });
                }
            }
        }
    }
    let mut out = vec![1f64; n];
    let mut index = vec![usize::MAX; n];
    let used: Vec<usize> = (0..n).filter(|&i| !skip[i]).collect();
    for (k, &i) in used.iter().enumerate() {
        index[i] = k;
    }
    let m = used.len();
    if m == 0 {
        return Ok(out);
    }
    let mut a: Vec<f64> = zeros(m.checked_mul(m).ok_or(Error::Size)?)?;
    let mut b = vec![0f64; m];
    for (ki, &i) in used.iter().enumerate() {
        for p in adj[i].iter().filter(|p| !skip[p.j]) {
            let (nij, kj) = (p.n as f64, index[p.j]);
            b[ki] += BETA * nij;
            a[ki * m + ki] += BETA * nij;
            if p.j != i {
                a[ki * m + ki] += 2.0 * ALPHA * p.iij * p.iij * nij;
                a[ki * m + kj] -= 2.0 * ALPHA * p.iij * p.iji * nij;
            }
        }
    }
    for (&i, x) in used.iter().zip(solve_lu(a, b)) {
        out[i] = x;
    }
    Ok(out)
}

fn planes<'a>(p: *const DaiImage, count: usize, channels: usize) -> Result<Vec<Plane<'a, u8>>> {
    if p.is_null() {
        return Err(Error::Null);
    }
    (0..count).map(|i| src::<u8>(unsafe { p.add(i) }, channels)).collect()
}

export! {
    fn dai_stitch_block_gains(images: *const DaiImage, masks: *const DaiImage, corners: *const i32, count: i32,
                              block_w: i32, block_h: i32, gains_out: *mut f64, gains_len: i32) {
        require(count > 0 && block_w > 0 && block_h > 0)?;
        let n = count as usize;
        let (imgs, msks) = (planes(images, n, 3)?, planes(masks, n, 1)?);
        let c = values(corners, 2 * n)?;
        let corners: Vec<(i32, i32)> = c.chunks(2).map(|p| (p[0], p[1])).collect();
        for (i, m) in imgs.iter().zip(&msks) {
            require(i.width() == m.width() && i.height() == m.height() && i.width() > 0 && i.height() > 0)?;
            require(i.width() < 1 << 20 && i.height() < 1 << 20)?;
        }
        require(corners.iter().all(|p| p.0.unsigned_abs() < 1 << 28 && p.1.unsigned_abs() < 1 << 28))?;
        let (bl, grids) = blocks(&imgs, &msks, &corners, block_w, block_h);
        require(gains_len >= 0 && bl.len() == gains_len as usize)?;
        let g = gains(&bl, &grids)?;
        values_mut(gains_out, g.len())?.copy_from_slice(&g);
        Ok(())
    }

    fn dai_stitch_apply_gain(image: *const DaiImage, gain: *const DaiImage) {
        let mut im = dst::<u8>(image, 3)?;
        let g = src::<f32>(gain, 1)?;
        require(g.width() == im.width() && g.height() == im.height())?;
        no_overlap(&[im.byte_range()], &[g.byte_range()])?;
        let (w, h) = (im.width(), im.height());
        par::rows_mut(&mut im, 1, (w * h) as f64 * APPLY_NS_PER_PX, |mut band, rows| {
            simd::dispatch(
                #[inline(always)]
                || {
                    for (i, y) in rows.clone().enumerate() {
                        let r = band.row_mut(i);
                        by3(g.row(y), |e, k3| {
                            for (v, &k) in r[e].iter_mut().zip(k3) {
                                *v = saturate_cast::<u8, f32>(*v as f32 * k);
                            }
                        });
                    }
                },
            );
        });
        Ok(())
    }
}
