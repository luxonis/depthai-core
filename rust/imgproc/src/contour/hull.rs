// Ported from OpenCV 4.11.0 modules/imgproc/src/convhull.cpp, license: notices/opencv-derived-LICENSE

use super::points::SMALL;

pub const WORK: usize = 3 * SMALL + 2;

fn sklansky(p: &[[i32; 2]], order: &[usize], start: usize, end: usize, stack: &mut [usize], nsign: i32, sign2: i64) -> usize {
    let at = |i: usize| p[order[i]];
    if at(start) == at(end) {
        stack[0] = start;
        return 1;
    }
    let incr: isize = if end > start { 1 } else { -1 };
    let (mut pprev, mut pcur) = (start as isize, start as isize + incr);
    let mut pnext = pcur + incr;
    let after = end as isize + incr;
    stack[0] = pprev as usize;
    stack[1] = pcur as usize;
    stack[2] = pnext as usize;
    let mut size = 3usize;
    while pnext != after {
        let (prv, cur, nxt) = (at(pprev as usize), at(pcur as usize), at(pnext as usize));
        let by = nxt[1] - cur[1];
        if by.signum() != nsign {
            let ax = cur[0] - prv[0];
            let bx = nxt[0] - cur[0];
            let ay = cur[1] - prv[1];
            let convexity = ay as i64 * bx as i64 - ax as i64 * by as i64;
            if convexity.signum() == sign2 {
                pprev = pcur;
                pcur = pnext;
                pnext += incr;
                stack[size] = pnext as usize;
                size += 1;
            } else if pprev == start as isize {
                pcur = pnext;
                stack[1] = pcur as usize;
                pnext += incr;
                stack[2] = pnext as usize;
            } else {
                stack[size - 2] = pnext as usize;
                pcur = pprev;
                pprev = stack[size - 4] as isize;
                size -= 1;
            }
        } else {
            pnext += incr;
            stack[size - 1] = pnext as usize;
        }
    }
    size - 1
}

pub(super) fn convex_hull<'w>(p: &[[i32; 2]], work: &'w mut [usize]) -> &'w [usize] {
    let total = p.len();
    if total == 0 {
        return &[];
    }
    let (order, rest) = work.split_at_mut(total);
    let (stack, hull) = rest.split_at_mut(total + 2);
    for (i, o) in order.iter_mut().enumerate() {
        *o = i;
    }
    order.sort_unstable_by_key(|&i| (p[i], i));
    let (mut miny, mut maxy) = (0, 0);
    for i in 1..total {
        let y = p[order[i]][1];
        if p[order[miny]][1] > y {
            miny = i;
        }
        if p[order[maxy]][1] < y {
            maxy = i;
        }
    }
    let mut nout = 0;
    let mut push = |hull: &mut [usize], v: usize| {
        hull[nout] = v;
        nout += 1;
    };
    if p[order[0]] == p[order[total - 1]] {
        push(hull, 0);
        return &hull[..1];
    }
    let tl = sklansky(p, order, 0, maxy, stack, -1, 1);
    let tr = sklansky(p, order, total - 1, maxy, &mut stack[tl..], -1, -1);
    let (a, b) = ((tl, tr), (0, tl));
    for i in 0..a.1 - 1 {
        push(hull, order[stack[a.0 + i]]);
    }
    for i in (1..b.1).rev() {
        push(hull, order[stack[b.0 + i]]);
    }
    let stop = if b.1 > 2 {
        Some(stack[b.0 + 1])
    } else if a.1 > 2 {
        Some(stack[a.0 + a.1 - 2])
    } else {
        None
    };
    let bl = sklansky(p, order, 0, miny, stack, 1, -1);
    let br = sklansky(p, order, total - 1, miny, &mut stack[bl..], 1, 1);
    let (mut c, mut d) = ((0, bl), (bl, br));
    if let Some(stop) = stop {
        let check = if c.1 > 2 { stack[c.0 + 1] } else { stack[d.0 + 2 - c.1] };
        if p[order[check]] == p[order[stop]] {
            c.1 = c.1.min(2);
            d.1 = d.1.min(2);
        }
    }
    for i in 0..c.1 - 1 {
        push(hull, order[stack[c.0 + i]]);
    }
    for i in (1..d.1).rev() {
        push(hull, order[stack[d.0 + i]]);
    }
    let hull = &mut hull[..nout];
    cyclic_shift(hull, stack);
    hull
}

fn cyclic_shift(h: &mut [usize], rotated: &mut [usize]) {
    let n = h.len();
    if n < 3 {
        return;
    }
    let (mut min_i, mut max_i) = (0usize, 0usize);
    for i in 1..n {
        if h[i] < h[min_i] {
            min_i = i;
        }
        if h[i] > h[max_i] {
            max_i = i;
        }
    }
    let ascending = (max_i + 1) % n == min_i;
    let i0 = if ascending { min_i } else { max_i };
    let rotated = &mut rotated[..n];
    let mut j = i0;
    for (i, slot) in rotated.iter_mut().enumerate() {
        let curr = h[j];
        *slot = curr;
        let next_j = if j + 1 < n { j + 1 } else { 0 };
        if i < n - 1 && ascending != (curr < h[next_j]) {
            return;
        }
        j = next_j;
    }
    h.copy_from_slice(rotated);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hull_gives_the_indices_of_opencv() {
        let mut w = [0usize; 14];
        assert_eq!(convex_hull(&[[3, 1], [0, 0], [2, 5], [1, 1]], &mut w), &[2, 1, 0]);
        assert_eq!(convex_hull(&[[0, 2], [0, 2]], &mut w), &[0]);
    }
}
