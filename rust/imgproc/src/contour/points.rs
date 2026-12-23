// Ported from OpenCV 4.11.0 modules/imgproc/src/convhull.cpp, license: notices/opencv-derived-LICENSE

use crate::abi::{elem, src, DaiImage, Elem, Error, Result};

pub const SMALL: usize = 128;

pub enum Pt<'a> {
    Int(&'a [[i32; 2]]),
    Float(&'a [[f32; 2]]),
}

pub fn read<'a>(p: *const DaiImage) -> Result<Pt<'a>> {
    match elem(p)? {
        Elem::S32 => Ok(Pt::Int(ints(p)?)),
        Elem::F32 => {
            let row = src::<f32>(p, 2)?;
            if row.height() != 1 {
                return Err(Error::Size);
            }
            Ok(Pt::Float(row.row(0).as_chunks::<2>().0))
        }
        _ => Err(Error::Type),
    }
}

pub fn ints<'a>(p: *const DaiImage) -> Result<&'a [[i32; 2]]> {
    let row = src::<i32>(p, 2)?;
    if row.height() != 1 {
        return Err(Error::Size);
    }
    let v = row.row(0).as_chunks::<2>().0;
    if v.iter().flatten().any(|&c| c.unsigned_abs() >= 1 << 30) {
        return Err(Error::Arg);
    }
    Ok(v)
}

pub fn with_buf<T: Copy + Default, const N: usize, R>(len: usize, f: impl FnOnce(&mut [T]) -> R) -> R {
    if len <= N {
        let mut a = [T::default(); N];
        f(&mut a[..len])
    } else {
        f(&mut vec![T::default(); len])
    }
}
