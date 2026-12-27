#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Border {
    Constant = 0,
    Replicate = 1,
    Reflect = 2,
    Reflect101 = 4,
}

impl Border {
    pub fn from_c(v: i32) -> Option<Border> {
        match v {
            0 => Some(Border::Constant),
            2 => Some(Border::Reflect),
            _ => None,
        }
    }
}

#[inline(always)]
pub fn interpolate(p: i32, len: i32, border: Border) -> i32 {
    debug_assert!(len > 0);
    if (p as u32) < (len as u32) {
        return p;
    }
    outside(p, len, border)
}

#[inline(always)]
pub fn pad_row<T: Copy>(row: &[T], pad: &mut [T], before: usize, cn: usize, border: Border) {
    let w = row.len() / cn;
    pad[before * cn..(before + w) * cn].copy_from_slice(row);
    for j in (0..before).chain(before + w..pad.len() / cn) {
        let x = interpolate(j as i32 - before as i32, w as i32, border) as usize;
        pad[j * cn..(j + 1) * cn].copy_from_slice(&row[x * cn..(x + 1) * cn]);
    }
}

#[cold]
#[inline(never)]
fn outside(p: i32, len: i32, border: Border) -> i32 {
    match border {
        Border::Replicate => {
            if p < 0 {
                0
            } else {
                len - 1
            }
        }
        Border::Reflect | Border::Reflect101 => {
            let delta = (border == Border::Reflect101) as i32;
            if len == 1 {
                return 0;
            }
            let mut p = p;
            loop {
                if p < 0 {
                    p = -p - 1 + delta;
                } else {
                    p = len - 1 - (p - len) - delta;
                }
                if (p as u32) < (len as u32) {
                    return p;
                }
            }
        }
        Border::Constant => -1,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_opencv_doc_patterns() {
        let row = |b: Border| (-6..14).map(|p| interpolate(p, 8, b)).collect::<Vec<_>>();
        assert_eq!(row(Border::Replicate), [0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 7, 7, 7, 7, 7, 7]);
        assert_eq!(row(Border::Reflect), [5, 4, 3, 2, 1, 0, 0, 1, 2, 3, 4, 5, 6, 7, 7, 6, 5, 4, 3, 2]);
        assert_eq!(row(Border::Reflect101), [6, 5, 4, 3, 2, 1, 0, 1, 2, 3, 4, 5, 6, 7, 6, 5, 4, 3, 2, 1]);
        assert_eq!(interpolate(-1, 8, Border::Constant), -1);
        assert_eq!(interpolate(-3, 1, Border::Reflect101), 0);
        assert_eq!(interpolate(-17, 3, Border::Reflect101), 1);
        assert_eq!(Border::from_c(3), None);
    }
}
