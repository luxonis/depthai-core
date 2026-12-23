// Ported from OpenCV 4.11.0 modules/imgproc/src/contours_new.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, no_overlap, require, src, values_mut, DaiImage, Error};
use crate::plane::Plane;
use crate::region::scan::find_ne;
use crate::simd;

const NEW: u8 = 2;
const RIGHT: u8 = 0x82;
const FLAGS: u8 = 0xFE;
const CHAIN: [(i32, i32); 8] = [(1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1), (0, 1), (1, 1)];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    External,
    List,
}

export! {
    fn dai_contour_find(img: *const DaiImage, scratch: *const DaiImage, mode: i32, value: i32, points: *const DaiImage,
                        sizes: *const DaiImage, counts: *mut i32) {
        let counts = values_mut(counts, 2)?;
        let mode = match mode {
            0 => Mode::External,
            1 => Mode::List,
            _ => return Err(Error::Arg),
        };
        if !(-1..=255).contains(&value) {
            return Err(Error::Arg);
        }
        let image = src::<u8>(img, 1)?;
        let mut work = dst::<u8>(scratch, 1)?;
        let mut pts = dst::<i32>(points, 2)?;
        let mut szs = dst::<i32>(sizes, 1)?;
        let (w, h) = (image.width(), image.height());
        let cells = (w + 2).checked_mul(h + 2).ok_or(Error::Size)?;
        require(work.height() == 1 && work.width() >= cells && pts.height() == 1 && szs.height() == 1)?;
        no_overlap(&[work.byte_range(), pts.byte_range(), szs.byte_range()], &[image.byte_range()])?;
        let mut out = Out { pts: pts.row_mut(0), sizes: szs.row_mut(0), n_pts: 0, n_contours: 0 };
        let grid = &mut work.row_mut(0)[..cells];
        binarize(&image, grid, value);
        scan(grid, w + 2, h + 2, mode, &mut out);
        counts[0] = out.n_pts as i32;
        counts[1] = out.n_contours as i32;
        require(out.n_pts <= out.pts.len() / 2 && out.n_contours <= out.sizes.len())
    }
}

struct Out<'a> {
    pts: &'a mut [i32],
    sizes: &'a mut [i32],
    n_pts: usize,
    n_contours: usize,
}

impl Out<'_> {
    #[inline(always)]
    fn point(&mut self, x: i32, y: i32) {
        if let Some(p) = self.pts.get_mut(2 * self.n_pts..2 * self.n_pts + 2) {
            p[0] = x;
            p[1] = y;
        }
        self.n_pts += 1;
    }
    fn contour(&mut self, n: usize) {
        if let Some(s) = self.sizes.get_mut(self.n_contours) {
            *s = n as i32;
        }
        self.n_contours += 1;
    }
}

fn binarize(image: &Plane<u8>, grid: &mut [u8], value: i32) {
    let (w, h, ws) = (image.width(), image.height(), image.width() + 2);
    grid[..ws].fill(0);
    grid[(h + 1) * ws..].fill(0);
    simd::dispatch(
        #[inline(always)]
        || {
            for y in 0..h {
                let row = &mut grid[(y + 1) * ws..(y + 2) * ws];
                row[0] = 0;
                row[ws - 1] = 0;
                binarize_row(image.row(y), &mut row[1..=w], value);
            }
        },
    );
}

#[inline(always)]
fn binarize_row(src: &[u8], dst: &mut [u8], value: i32) {
    if value < 0 {
        dst.iter_mut().zip(src).for_each(|(d, &s)| *d = (s != 0) as u8);
    } else {
        let v = value as u8;
        dst.iter_mut().zip(src).for_each(|(d, &s)| *d = (s == v) as u8);
    }
}

fn scan(grid: &mut [u8], ws: usize, hs: usize, mode: Mode, out: &mut Out) {
    let deltas = CHAIN.map(|(dx, dy)| dx as isize + dy as isize * ws as isize);
    let width = ws - 1;
    for y in 1..hs - 1 {
        let row = y * ws;
        let mut x = 1;
        let mut prev = 0u8;
        let mut last_x = 0usize;
        while x < width {
            x = find_ne(&grid[row..row + width], x, prev);
            if x >= width {
                break;
            }
            let p = grid[row + x];
            let start = if prev == 0 && p == 1 {
                Some(false)
            } else if p == 0 && (prev as i8) >= 1 {
                Some(true)
            } else {
                None
            };
            let take = match (start, mode) {
                (None, _) | (Some(true), Mode::External) => false,
                (Some(false), Mode::External) => (grid[row + last_x] as i8) <= 0,
                (Some(_), Mode::List) => true,
            };
            if let (true, Some(hole)) = (take, start) {
                let sx = x - hole as usize;
                last_x = sx;
                trace(grid, row + sx, hole, (sx as i32 - 1, y as i32 - 1), &deltas, out);
                prev = grid[row + x];
            } else {
                prev = p;
                if prev & FLAGS != 0 {
                    last_x = x;
                }
            }
            x += 1;
        }
    }
}

#[inline(always)]
fn step(i: usize, deltas: &[isize; 8], s: u8) -> usize {
    i.wrapping_add_signed(deltas[(s & 7) as usize])
}

fn trace(grid: &mut [u8], i0: usize, hole: bool, origin: (i32, i32), deltas: &[isize; 8], out: &mut Out) {
    let first = out.n_pts;
    let mut s_end: u8 = if hole { 0 } else { 4 };
    let mut s = s_end;
    let mut i1;
    loop {
        s = s.wrapping_sub(1) & 7;
        i1 = step(i0, deltas, s);
        if grid[i1] != 0 || s == s_end {
            break;
        }
    }
    if s == s_end {
        grid[i0] = RIGHT;
        out.point(origin.0, origin.1);
    } else {
        let (mut i3, mut prev_s, mut pt) = (i0, s ^ 4, origin);
        loop {
            s_end = s;
            let mut i4 = i3;
            while s < 15 {
                s += 1;
                i4 = step(i3, deltas, s);
                if grid[i4] != 0 {
                    break;
                }
            }
            s &= 7;
            if (s as u32).wrapping_sub(1) < s_end as u32 {
                grid[i3] = RIGHT;
            } else if grid[i3] == 1 {
                grid[i3] = NEW;
            }
            if s != prev_s {
                out.point(pt.0, pt.1);
            }
            prev_s = s;
            pt = (pt.0 + CHAIN[s as usize].0, pt.1 + CHAIN[s as usize].1);
            if i4 == i0 && i3 == i1 {
                break;
            }
            i3 = i4;
            s = (s + 4) & 7;
        }
    }
    out.contour(out.n_pts - first);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::abi::Elem;

    fn view<T>(p: *const T, w: usize, h: usize, elem: Elem, ch: u8) -> DaiImage {
        let stride = (w * ch as usize * elem.size()) as i64;
        DaiImage { data: p as *mut u8, stride, width: w as i32, height: h as i32, elem: elem as u8, channels: ch, reserved: [0; 6] }
    }

    #[test]
    fn small_capacity_reports_the_counts() {
        let img = [1u8; 16];
        let mut scratch = [0u8; 36];
        let (mut pts, mut sizes, mut counts) = ([0i32; 2], [0i32; 1], [0i32; 2]);
        let st = unsafe {
            dai_contour_find(
                &view(img.as_ptr(), 4, 4, Elem::U8, 1),
                &view(scratch.as_mut_ptr(), 36, 1, Elem::U8, 1),
                0,
                -1,
                &view(pts.as_mut_ptr(), 1, 1, Elem::S32, 2),
                &view(sizes.as_mut_ptr(), 1, 1, Elem::S32, 1),
                counts.as_mut_ptr(),
            )
        };
        assert_eq!((st, counts), (Error::Size as i32, [4, 1]));
        assert_eq!(pts, [0, 0]);
    }
}
