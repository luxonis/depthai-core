use super::linear;
use super::plan::{Method, PlanRef, Resizable, Scratch};
use crate::abi::Result;
use crate::plane::{Plane, PlaneMut};
use crate::{par, simd};

const CHUNK: usize = 32;

fn chunks<T: Resizable>(p: &PlanRef, s: Plane<T>, f: impl Fn(std::ops::Range<usize>, &Scratch<T>) + Sync) {
    par::rows(p.dh, 1, p.work_ns(), |r| {
        let mut buf = Scratch::<T>::new(p.dw * p.channels(), CHUNK.min(r.len()));
        let mut y = r.start;
        while y < r.end {
            let rows = y..(y + CHUNK).min(r.end);
            T::band(p, &s, &mut buf, rows.clone());
            f(rows.clone(), &buf);
            y = rows.end;
        }
    });
}

pub(super) fn mask_paint(p: &PlanRef, s: Plane<f32>, m: &mut PlaneMut<u8>, unassigned: u8, value: u8) -> Result {
    p.check::<f32>(s.width(), s.height(), 1, m.width(), m.height())?;
    if p.method == Method::LinearFloat {
        par::rows_mut(m, 1, p.work_ns(), |mut band, r| {
            let mut pos = vec![0u8; p.dw];
            linear::rows_float(p, &s, r, |j, h0, h1, b0, b1| {
                simd::dispatch(
                    #[inline(always)]
                    || {
                        pos.iter_mut().zip(h0).zip(h1).for_each(|((m, &a), &b)| *m = (a * b0 + b * b1 > 0.0) as u8);
                        paint(band.row_mut(j), &pos, unassigned, value);
                    },
                )
            })
        });
        return Ok(());
    }
    let m = &*m;
    chunks(p, s, |rows, buf| {
        let mut band = unsafe { m.band(rows.clone()) };
        let mut pos = vec![0u8; p.dw];
        for j in 0..rows.len() {
            pos.iter_mut().zip(buf.get(j)).for_each(|(m, &v)| *m = (v > 0.0) as u8);
            paint(band.row_mut(j), &pos, unassigned, value);
        }
    });
    Ok(())
}

#[inline(always)]
fn paint(o: &mut [u8], pos: &[u8], unassigned: u8, value: u8) {
    for (o, &m) in o.iter_mut().zip(pos) {
        *o = if m != 0 && *o == unassigned { value } else { *o };
    }
}
