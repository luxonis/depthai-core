use crate::abi::{optional, Error, Pixel, Result};
use crate::border::Border;
use crate::num::SaturateCast;
use crate::plane::Plane;

#[derive(Clone, Copy)]
pub struct Source<'a, T> {
    pub data: &'a [T],
    pub stride: usize,
    pub width: usize,
    pub height: usize,
}

impl<'a, T> Source<'a, T> {
    pub fn new(p: &Plane<'a, T>) -> Result<Self> {
        if p.stride() < 0 && p.height() > 1 {
            return Err(Error::Stride);
        }
        let stride = if p.height() > 1 { p.stride() as usize } else { p.width() * p.channels() };
        let len = stride * (p.height() - 1) + p.width() * p.channels();
        let data = unsafe { std::slice::from_raw_parts(p.as_ptr(), len) };
        Ok(Source { data, stride, width: p.width(), height: p.height() })
    }
}

#[derive(Clone, Copy)]
pub struct BorderSpec<T> {
    pub kind: Border,
    pub value: [T; 4],
}

impl<T: Pixel> BorderSpec<T> {
    pub fn from_c(kind: i32, value: *const f64) -> Result<Self>
    where
        f64: SaturateCast<T>,
    {
        let kind = Border::from_c(kind).ok_or(Error::Arg)?;
        Ok(BorderSpec { kind, value: read_value(value)? })
    }
}

pub fn read_value<T: Pixel>(value: *const f64) -> Result<[T; 4]>
where
    f64: SaturateCast<T>,
{
    Ok(optional::<f64, 4>(value)?.unwrap_or_default().map(|x| x.sat()))
}

pub fn read_value_f32(value: *const f64) -> Result<[f32; 4]> {
    Ok(optional::<f64, 4>(value)?.unwrap_or_default().map(|x| x as f32))
}
