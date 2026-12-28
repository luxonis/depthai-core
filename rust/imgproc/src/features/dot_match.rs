use crate::abi::{export, no_overlap, require, values, values_mut, zeros, Error};
use crate::{features::Shared, par, simd};

const BLOCK: usize = 8;
const ROWS: usize = 4;
const UNIT: usize = 128;
#[cfg(target_arch = "aarch64")]
const NS_PER_MAC: f64 = 0.08;
#[cfg(not(target_arch = "aarch64"))]
const NS_PER_MAC: f64 = 0.04;

export! {
    fn dai_features_dot_match(reference: *const f64, reference_count: u32, target: *const f64, target_count: u32, size: u32, best_target: *mut u32, best_value: *mut f64, best_reference: *mut u32) {
        let (n, m, d) = (reference_count as usize, target_count as usize, size as usize);
        require(n > 0 && m > 0)?;
        let (na, nb) = (n.checked_mul(d).ok_or(Error::Size)?, m.checked_mul(d).ok_or(Error::Size)?);
        no_overlap(&[bytes(best_target, n), bytes(best_value, n), bytes(best_reference, m)], &[bytes(reference, na), bytes(target, nb)])?;
        let (a, b) = (values(reference, na)?, values(target, nb)?);
        dot_match(a, b, d, values_mut(best_target, n)?, values_mut(best_value, n)?, values_mut(best_reference, m)?)
    }
}

fn bytes<T>(p: *const T, n: usize) -> (*const u8, *const u8) {
    (p.cast(), p.wrapping_add(n).cast())
}

fn dot_match(a: &[f64], b: &[f64], d: usize, best_target: &mut [u32], best_value: &mut [f64], best_reference: &mut [u32]) -> crate::abi::Result {
    let (n, m) = (best_target.len(), best_reference.len());
    let (lanes, units) = (m.div_ceil(BLOCK) * BLOCK, n.div_ceil(UNIT));
    let mut t = zeros::<f64>(lanes * d)?;
    for (j, src) in b.chunks_exact(d.max(1)).take(m).enumerate() {
        for (c, &v) in src[..d].iter().enumerate() {
            t[(j / BLOCK * d + c) * BLOCK + j % BLOCK] = v;
        }
    }
    let (mut cv, mut ci) = (zeros::<f64>(units * lanes)?, zeros::<u64>(units * lanes)?);
    let out = (Shared(best_target.as_mut_ptr()), Shared(best_value.as_mut_ptr()), Shared(cv.as_mut_ptr()), Shared(ci.as_mut_ptr()));
    par::rows(n, UNIT, n as f64 * m as f64 * d.max(1) as f64 * NS_PER_MAC, |band| {
        let out = &out;
        simd::dispatch_avx512(
            #[inline(always)]
            || {
                for i0 in band.clone().step_by(UNIT) {
                    let (rows, u) = (i0..(i0 + UNIT).min(band.end), i0 / UNIT);
                    let (bt, bv, cv, ci) = unsafe {
                        (
                            std::slice::from_raw_parts_mut(out.0 .0.add(i0), rows.len()),
                            std::slice::from_raw_parts_mut(out.1 .0.add(i0), rows.len()),
                            std::slice::from_raw_parts_mut(out.2 .0.add(u * lanes), lanes),
                            std::slice::from_raw_parts_mut(out.3 .0.add(u * lanes), lanes),
                        )
                    };
                    unit(&a[i0 * d..rows.end * d], &t, d, m, i0, bt, bv, cv, ci);
                }
            },
        )
    });
    for (j, br) in best_reference.iter_mut().enumerate() {
        let (mut v, mut i) = (cv[j], ci[j]);
        for (&pv, &pi) in cv[j..].iter().zip(&ci[j..]).step_by(lanes).skip(1) {
            if wins(pv, v) {
                (v, i) = (pv, pi);
            }
        }
        *br = i as u32;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments, reason = "one band of references and its outputs")]
#[inline(always)]
fn unit(a: &[f64], t: &[f64], d: usize, m: usize, first: usize, bt: &mut [u32], bv: &mut [f64], cv: &mut [f64], ci: &mut [u64]) {
    let (n, size) = (bt.len(), BLOCK * d);
    cv.fill(f64::NEG_INFINITY);
    ci.fill(first as u64);
    bv.fill(f64::NEG_INFINITY);
    bt.fill(0);
    for k in 0..m.div_ceil(BLOCK) {
        let (j0, valid, tb) = (k * BLOCK, BLOCK.min(m - k * BLOCK), &t[k * size..][..size]);
        let mut v: [f64; BLOCK] = cv[j0..j0 + BLOCK].try_into().unwrap();
        let mut x: [u64; BLOCK] = ci[j0..j0 + BLOCK].try_into().unwrap();
        for i0 in (0..n).step_by(ROWS) {
            let count = ROWS.min(n - i0);
            let q: [&[f64]; ROWS] = simd::array(|r| &a[(i0 + r.min(count - 1)) * d..][..d]);
            let acc = tile(&q, tb, d);
            for (r, s) in acc.iter().enumerate().take(count) {
                for j in 0..BLOCK {
                    let up = wins(s[j], v[j]);
                    v[j] = if up { s[j] } else { v[j] };
                    x[j] = if up { (first + i0 + r) as u64 } else { x[j] };
                }
                let (rv, ri) = (&mut bv[i0 + r], &mut bt[i0 + r]);
                if above(s, &[*rv; BLOCK]) != 0 {
                    for (j, &sj) in s.iter().enumerate().take(valid) {
                        if wins(sj, *rv) {
                            (*rv, *ri) = (sj, (j0 + j) as u32);
                        }
                    }
                }
            }
        }
        cv[j0..j0 + BLOCK].copy_from_slice(&v);
        ci[j0..j0 + BLOCK].copy_from_slice(&x);
    }
}

#[inline(always)]
fn wins(v: f64, best: f64) -> bool {
    !best.is_nan() & ((v > best) | v.is_nan())
}

#[inline(always)]
fn above(s: &[f64; BLOCK], best: &[f64; BLOCK]) -> u64 {
    s.iter().zip(best).fold(0, |h, (&v, &b)| h | ((v > b) | v.is_nan()) as u64)
}

#[inline(always)]
fn tile(q: &[&[f64]; ROWS], t: &[f64], d: usize) -> [[f64; BLOCK]; ROWS] {
    let mut acc = [[0.0f64; BLOCK]; ROWS];
    let q: [&[f64]; ROWS] = simd::array(|r| &q[r][..d]);
    for (k, tk) in t.chunks_exact(BLOCK).enumerate() {
        for r in 0..ROWS {
            let x = q[r][k];
            for (s, &t) in acc[r].iter_mut().zip(tk) {
                *s += x * t;
            }
        }
    }
    acc
}
