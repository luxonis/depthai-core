mod check;
mod decimate;
mod disparity;
mod levels;
mod mask;
mod spatial;
pub mod temporal;
mod transpose;

#[inline(always)]
pub fn mix(c: f32, a: f32, n: f32, b: f32) -> f32 {
    c.mul_add(a, n * b)
}

#[inline(always)]
pub fn select<V>(cond: bool, a: V, b: V) -> V {
    if cond {
        a
    } else {
        b
    }
}
