// Ported from OpenCV 4.11.0 modules/imgproc/src/floodfill.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{dst, export, DaiImage, Error, Result};
use crate::plane::PlaneMut;

use super::scan;

export! {
    fn dai_region_flood_fill4(img: *const DaiImage, x: i32, y: i32, new_val: u8) {
        fill(&mut dst::<u8>(img, 1)?, x, y, new_val)
    }
}

struct Segment {
    y: i32,
    l: i32,
    r: i32,
    pl: i32,
    pr: i32,
    dir: i32,
}

fn fill(img: &mut PlaneMut<u8>, x: i32, y: i32, new: u8) -> Result {
    let (w, h) = (img.width(), img.height());
    if x as usize >= w || y as usize >= h {
        return Err(Error::Arg);
    }
    let old = img.row(y as usize)[x as usize];
    if old == new {
        return Ok(());
    }
    let mut stack = Vec::new();
    let row = img.row_mut(y as usize);
    let (l, r) = (x as usize - scan::run_left(row, x as usize, old), scan::find_ne(row, x as usize + 1, old));
    row[l..r].fill(new);
    stack.push(Segment { y, l: l as i32, r: r as i32 - 1, pl: r as i32, pr: r as i32 - 1, dir: 1 });
    while let Some(s) = stack.pop() {
        for (dir, a, b) in [(-s.dir, s.l, s.r), (s.dir, s.l, s.pl - 1), (s.dir, s.pr + 1, s.r)] {
            let ny = s.y + dir;
            if ny as usize >= h || a > b {
                continue;
            }
            fill_row(img.row_mut(ny as usize), a as usize, b as usize, old, new, |l, r| {
                stack.push(Segment { y: ny, l: l as i32, r: r as i32, pl: s.l, pr: s.r, dir: -dir })
            });
        }
    }
    Ok(())
}

fn fill_row(row: &mut [u8], a: usize, b: usize, old: u8, new: u8, mut found: impl FnMut(usize, usize)) {
    let mut i = a;
    while i <= b {
        i = scan::find_eq(&row[..b + 1], i, old);
        if i > b {
            return;
        }
        let (l, e) = (i - scan::run_left(row, i, old), scan::find_ne(row, i + 1, old));
        row[l..e].fill(new);
        found(l, e - 1);
        i = e + 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bad_arguments() {
        let mut d = [0u8; 12];
        let mut f = [0f32; 12];
        let view = |p: *mut u8, elem: crate::abi::Elem, size: usize| DaiImage {
            data: p,
            stride: (4 * size) as i64,
            width: 4,
            height: 3,
            elem: elem as u8,
            channels: 1,
            reserved: [0; 6],
        };
        let (u8v, f32v) = (view(d.as_mut_ptr(), crate::abi::Elem::U8, 1), view(f.as_mut_ptr() as *mut u8, crate::abi::Elem::F32, 4));
        unsafe {
            assert_eq!(dai_region_flood_fill4(&u8v, 4, 0, 1), Error::Arg as i32);
            assert_eq!(dai_region_flood_fill4(&u8v, 0, -1, 1), Error::Arg as i32);
            assert_eq!(dai_region_flood_fill4(&f32v, 0, 0, 1), Error::Type as i32);
        }
    }
}
