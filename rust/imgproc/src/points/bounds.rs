use crate::abi::{export, values, values_mut, Error};
use crate::simd;

export! {
    fn dai_points_bounds(points: *const u8, bytes: u64, point_bytes: i32, bounds: *mut f32) {
        let step = match point_bytes {
            12 => 3,
            16 => 4,
            _ => return Err(Error::Arg),
        };
        let data = values(points, usize::try_from(bytes).map_err(|_| Error::Size)?)?;
        let floats = data.len() / (4 * step) * step;
        let r = simd::dispatch(
            #[inline(always)]
            || lanes(&data[..4 * floats], step),
        );
        values_mut(bounds, 6)?.copy_from_slice(&r);
        Ok(())
    }
}

#[inline(always)]
fn lanes(data: &[u8], step: usize) -> [f32; 6] {
    let value = |b: &[u8]| f32::from_ne_bytes([b[0], b[1], b[2], b[3]]);
    if data.is_empty() {
        return [0.0; 6];
    }
    let first = [value(data), value(&data[4..]), value(&data[8..]), 0.0];
    let mut lo: [f32; 12] = std::array::from_fn(|k| first[k % step]);
    let mut hi = lo;
    let mut blocks = data.chunks_exact(48);
    for block in &mut blocks {
        for (k, b) in block.chunks_exact(4).enumerate() {
            let v = value(b);
            lo[k] = if v < lo[k] { v } else { lo[k] };
            hi[k] = if hi[k] < v { v } else { hi[k] };
        }
    }
    for (k, b) in blocks.remainder().chunks_exact(4).enumerate() {
        let v = value(b);
        lo[k] = if v < lo[k] { v } else { lo[k] };
        hi[k] = if hi[k] < v { v } else { hi[k] };
    }
    for k in step..12 {
        let c = k % step;
        lo[c] = if lo[k] < lo[c] { lo[k] } else { lo[c] };
        hi[c] = if hi[c] < hi[k] { hi[k] } else { hi[c] };
    }
    [lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]]
}
