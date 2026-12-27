mod blend;
mod dp;
mod exposure;
mod gcgraph;
mod graphcut;
mod voronoi;
mod warp;

use crate::abi::{Error, Result};

fn read<T: Copy, const N: usize>(p: *const T) -> Result<[T; N]> {
    if p.is_null() {
        return Err(Error::Null);
    }
    Ok(unsafe { std::ptr::read_unaligned(p as *const [T; N]) })
}

#[inline(always)]
fn by3<T: Copy + Default>(k: &[T], mut f: impl FnMut(std::ops::Range<usize>, &[T])) {
    const C: usize = 64;
    let mut k3 = [T::default(); 3 * C];
    for (i, kc) in k.chunks(C).enumerate() {
        for (t, &v) in k3.chunks_exact_mut(3).zip(kc) {
            t.copy_from_slice(&[v; 3]);
        }
        f(3 * C * i..3 * C * i + 3 * kc.len(), &k3[..3 * kc.len()]);
    }
}
