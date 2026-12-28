// Ported from OpenCV 4.11.0 modules/stitching/src/seam_finders.cpp, license: notices/opencv-derived-LICENSE

use super::read;
use crate::abi::{dst, export, no_overlap, require, src, DaiImage, Error, Result};
use crate::plane::PlaneMut;

const GAP: i32 = 10;

fn overlap(m1: (usize, usize), m2: (usize, usize), tl: [i32; 4]) -> Result<Option<[i32; 4]>> {
    let lim = 1i64 << 28;
    require(tl.iter().all(|&v| (v as i64).abs() < lim) && [m1.0, m1.1, m2.0, m2.1].iter().all(|&v| (v as i64) < lim))?;
    let (x0, y0) = (tl[0].max(tl[2]), tl[1].max(tl[3]));
    let (x1, y1) = ((tl[0] + m1.0 as i32).min(tl[2] + m2.0 as i32), (tl[1] + m1.1 as i32).min(tl[3] + m2.1 as i32));
    Ok((x0 < x1 && y0 < y1).then_some([x0, y0, x1 - x0, y1 - y0]))
}

fn sizes(a: &PlaneMut<u8>, b: &PlaneMut<u8>) -> ((usize, usize), (usize, usize)) {
    ((a.width(), a.height()), (b.width(), b.height()))
}

export! {
    fn dai_stitch_voronoi_sources(mask1: *const DaiImage, mask2: *const DaiImage, tl: *const i32, zero1: *const DaiImage, zero2: *const DaiImage) {
        let tl = read::<i32, 4>(tl)?;
        let (m1, m2) = (src::<u8>(mask1, 1)?, src::<u8>(mask2, 1)?);
        let (mut z1, mut z2) = (dst::<u8>(zero1, 1)?, dst::<u8>(zero2, 1)?);
        let roi = overlap((m1.width(), m1.height()), (m2.width(), m2.height()), tl)?.ok_or(Error::Size)?;
        let (w, h) = (roi[2] + 2 * GAP, roi[3] + 2 * GAP);
        require(z1.width() as i32 == w && z1.height() as i32 == h && z2.width() as i32 == w && z2.height() as i32 == h)?;
        no_overlap(&[z1.byte_range(), z2.byte_range()], &[m1.byte_range(), m2.byte_range()])?;
        let cut = |m: &crate::plane::Plane<u8>, ox: i32, oy: i32, y: i32, x: i32| {
            let (yy, xx) = (roi[1] - oy + y, roi[0] - ox + x);
            if yy >= 0 && xx >= 0 && yy < m.height() as i32 && xx < m.width() as i32 {
                m.row(yy as usize)[xx as usize]
            } else {
                0
            }
        };
        for y in -GAP..roi[3] + GAP {
            for x in -GAP..roi[2] + GAP {
                let (a, b) = (cut(&m1, tl[0], tl[1], y, x), cut(&m2, tl[2], tl[3], y, x));
                let collision = a != 0 && b != 0;
                let (u1, u2) = (if collision { 0 } else { a }, if collision { 0 } else { b });
                z1.row_mut((y + GAP) as usize)[(x + GAP) as usize] = if u1 == 0 { 255 } else { 0 };
                z2.row_mut((y + GAP) as usize)[(x + GAP) as usize] = if u2 == 0 { 255 } else { 0 };
            }
        }
        Ok(())
    }

    fn dai_stitch_voronoi_cut(dist1: *const DaiImage, dist2: *const DaiImage, mask1: *const DaiImage, mask2: *const DaiImage, tl: *const i32) {
        let tl = read::<i32, 4>(tl)?;
        let (d1, d2) = (src::<f32>(dist1, 1)?, src::<f32>(dist2, 1)?);
        let (mut m1, mut m2) = (dst::<u8>(mask1, 1)?, dst::<u8>(mask2, 1)?);
        let (s1, s2) = sizes(&m1, &m2);
        let roi = overlap(s1, s2, tl)?.ok_or(Error::Size)?;
        let (w, h) = (roi[2] + 2 * GAP, roi[3] + 2 * GAP);
        require(d1.width() as i32 == w && d1.height() as i32 == h && d2.width() as i32 == w && d2.height() as i32 == h)?;
        no_overlap(&[m1.byte_range(), m2.byte_range()], &[d1.byte_range(), d2.byte_range()])?;
        for y in 0..roi[3] {
            let (r1, r2) = (d1.row((y + GAP) as usize), d2.row((y + GAP) as usize));
            for x in 0..roi[2] {
                let i = (x + GAP) as usize;
                if r1[i] < r2[i] {
                    m2.row_mut((roi[1] - tl[3] + y) as usize)[(roi[0] - tl[2] + x) as usize] = 0;
                } else {
                    m1.row_mut((roi[1] - tl[1] + y) as usize)[(roi[0] - tl[0] + x) as usize] = 0;
                }
            }
        }
        Ok(())
    }
}
