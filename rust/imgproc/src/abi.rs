use crate::num::F16;
use crate::plane::{Plane, PlaneMut};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct DaiImage {
    pub data: *mut u8,
    pub stride: i64,
    pub width: i32,
    pub height: i32,
    pub elem: u8,
    pub channels: u8,
    pub reserved: [u8; 6],
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Elem {
    U8 = 0,
    S8 = 1,
    U16 = 2,
    S16 = 3,
    F16 = 4,
    S32 = 5,
    F32 = 6,
    F64 = 7,
}

impl Elem {
    pub fn from_u8(v: u8) -> Option<Elem> {
        [Elem::U8, Elem::S8, Elem::U16, Elem::S16, Elem::F16, Elem::S32, Elem::F32, Elem::F64].get(v as usize).copied()
    }
    pub const fn size(self) -> usize {
        match self {
            Elem::U8 | Elem::S8 => 1,
            Elem::U16 | Elem::S16 | Elem::F16 => 2,
            Elem::S32 | Elem::F32 => 4,
            Elem::F64 => 8,
        }
    }
}

#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Null = -1,
    Size = -2,
    Type = -3,
    Stride = -4,
    Overlap = -5,
    Arg = -6,
    Panic = -7,
    #[cfg(feature = "gpu")]
    Gpu = -8,
}

pub type Result<T = ()> = std::result::Result<T, Error>;

pub trait Pixel: Copy + Send + Sync + 'static {
    const ELEM: Elem;
}
macro_rules! pixel {
    ($($t:ty => $e:ident),*) => { $(impl Pixel for $t { const ELEM: Elem = Elem::$e; })* };
}
pixel!(u8 => U8, i8 => S8, u16 => U16, i16 => S16, F16 => F16, i32 => S32, f32 => F32, f64 => F64);

fn check(p: *const DaiImage, elem: Elem, channels: usize) -> Result<DaiImage> {
    if p.is_null() {
        return Err(Error::Null);
    }
    let v = unsafe { p.read_unaligned() };
    if v.data.is_null() {
        return Err(Error::Null);
    }
    if v.width <= 0 || v.height <= 0 {
        return Err(Error::Size);
    }
    if v.elem != elem as u8 || v.channels as usize != channels {
        return Err(Error::Type);
    }
    let row = v.width as u64 * channels as u64 * elem.size() as u64;
    let es = elem.size() as i64;
    if (v.height > 1 && v.stride.unsigned_abs() < row) || v.stride % es != 0 || (v.data as usize) % elem.size() != 0 {
        return Err(Error::Stride);
    }
    if v.stride.unsigned_abs().max(row).checked_mul(v.height as u64).is_none_or(|b| b > isize::MAX as u64) {
        return Err(Error::Size);
    }
    Ok(v)
}

pub fn src<'a, T: Pixel>(p: *const DaiImage, channels: usize) -> Result<Plane<'a, T>> {
    let v = check(p, T::ELEM, channels)?;
    let es = std::mem::size_of::<T>() as i64;
    Ok(unsafe { Plane::from_raw(v.data as *const T, (v.stride / es) as isize, v.width as usize, v.height as usize, channels) })
}

pub fn dst<'a, T: Pixel>(p: *const DaiImage, channels: usize) -> Result<PlaneMut<'a, T>> {
    let v = check(p, T::ELEM, channels)?;
    let es = std::mem::size_of::<T>() as i64;
    Ok(unsafe { PlaneMut::from_raw(v.data as *mut T, (v.stride / es) as isize, v.width as usize, v.height as usize, channels) })
}

pub fn channels(p: *const DaiImage) -> Result<usize> {
    match header(p)?.channels {
        0 => Err(Error::Type),
        n => Ok(n as usize),
    }
}

pub fn elem(p: *const DaiImage) -> Result<Elem> {
    Elem::from_u8(header(p)?.elem).ok_or(Error::Type)
}

pub fn header(p: *const DaiImage) -> Result<DaiImage> {
    if p.is_null() {
        return Err(Error::Null);
    }
    Ok(unsafe { p.read_unaligned() })
}

pub fn values<'a, T>(p: *const T, n: usize) -> Result<&'a [T]> {
    if !array_ok(p, n)? {
        return Ok(&[]);
    }
    Ok(unsafe { std::slice::from_raw_parts(p, n) })
}

pub fn values_mut<'a, T>(p: *mut T, n: usize) -> Result<&'a mut [T]> {
    if !array_ok(p, n)? {
        return Ok(&mut []);
    }
    Ok(unsafe { std::slice::from_raw_parts_mut(p, n) })
}

fn array_ok<T>(p: *const T, n: usize) -> Result<bool> {
    if n == 0 {
        return Ok(false);
    }
    if p.is_null() {
        return Err(Error::Null);
    }
    if !p.is_aligned() {
        return Err(Error::Stride);
    }
    require(n.checked_mul(std::mem::size_of::<T>()).is_some_and(|b| b <= isize::MAX as usize))?;
    Ok(true)
}

pub fn array<T: Copy, const N: usize>(p: *const T) -> Result<[T; N]> {
    values(p, N)?.try_into().map_err(|_| Error::Size)
}

pub fn table<'a, T, const N: usize>(p: *const T) -> Result<&'a [T; N]> {
    values(p, N)?.try_into().map_err(|_| Error::Size)
}

pub fn optional<T: Copy, const N: usize>(p: *const T) -> Result<Option<[T; N]>> {
    if p.is_null() {
        return Ok(None);
    }
    array(p).map(Some)
}

pub fn zeros<T: Copy + Default>(n: usize) -> Result<Vec<T>> {
    let mut v = Vec::new();
    v.try_reserve_exact(n).map_err(|_| Error::Size)?;
    v.resize(n, T::default());
    Ok(v)
}

pub fn require(cond: bool) -> Result {
    if cond {
        Ok(())
    } else {
        Err(Error::Size)
    }
}

pub fn byte_span<T>(p: *const T, n: usize) -> (*const u8, *const u8) {
    (p as *const u8, (p as *const u8).wrapping_add(n.wrapping_mul(std::mem::size_of::<T>())))
}

pub fn no_overlap(outputs: &[(*const u8, *const u8)], inputs: &[(*const u8, *const u8)]) -> Result {
    let hit = |a: &(*const u8, *const u8), b: &(*const u8, *const u8)| a.0 < b.1 && b.0 < a.1;
    for (i, o) in outputs.iter().enumerate() {
        if inputs.iter().chain(&outputs[i + 1..]).any(|x| hit(o, x)) {
            return Err(Error::Overlap);
        }
    }
    Ok(())
}

pub fn status(r: std::thread::Result<Result>) -> i32 {
    match r {
        Ok(Ok(())) => 0,
        Ok(Err(e)) => e as i32,
        Err(_) => Error::Panic as i32,
    }
}

macro_rules! export {
    ($(fn $name:ident($($arg:ident: $ty:ty),* $(,)?) $body:block)*) => {
        $(
            #[no_mangle]
            pub(crate) unsafe extern "C" fn $name($($arg: $ty),*) -> i32 {
                $crate::abi::status(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| -> $crate::abi::Result { $body })))
            }
        )*
    };
}
pub(crate) use export;

#[cfg(test)]
mod tests {
    use super::*;

    fn view(data: *mut u8, stride: i64, w: i32, h: i32, elem: Elem, ch: u8) -> DaiImage {
        DaiImage { data, stride, width: w, height: h, elem: elem as u8, channels: ch, reserved: [0; 6] }
    }

    #[test]
    fn checks() {
        let mut buf = vec![0u16; 64];
        let p = buf.as_mut_ptr() as *mut u8;
        assert_eq!(src::<u16>(std::ptr::null(), 1).err(), Some(Error::Null));
        assert_eq!(src::<u16>(&view(std::ptr::null_mut(), 8, 4, 4, Elem::U16, 1), 1).err(), Some(Error::Null));
        assert_eq!(src::<u16>(&view(p, 8, 0, 4, Elem::U16, 1), 1).err(), Some(Error::Size));
        assert_eq!(src::<u16>(&view(p, 8, 4, 4, Elem::U8, 1), 1).err(), Some(Error::Type));
        assert_eq!(src::<u16>(&view(p, 8, 4, 4, Elem::U16, 2), 1).err(), Some(Error::Type));
        assert_eq!(src::<u16>(&view(p, 6, 4, 4, Elem::U16, 1), 1).err(), Some(Error::Stride));
        assert_eq!(src::<u16>(&view(p, 9, 4, 1, Elem::U16, 1), 1).err(), Some(Error::Stride));
        assert_eq!(src::<u16>(&view(p.wrapping_add(1), 8, 4, 4, Elem::U16, 1), 1).err(), Some(Error::Stride));
        assert!(src::<u16>(&view(p, 6, 4, 1, Elem::U16, 1), 1).is_ok(), "one row needs no full stride");
        assert!(src::<u16>(&view(p.wrapping_add(56), -8, 4, 4, Elem::U16, 1), 1).is_ok());
        assert_eq!(channels(&view(p, 8, 4, 4, Elem::U16, 3)), Ok(3));
        assert_eq!(elem(&view(p, 8, 4, 4, Elem::U16, 3)), Ok(Elem::U16));
        assert_eq!(elem(&view(p, 8, 4, 4, Elem::U16, 3).with_elem(9)).err(), Some(Error::Type));
        assert_eq!(elem(std::ptr::null()).err(), Some(Error::Null));
        assert_eq!(src::<u16>(&view(p, i64::MIN, 4, 2, Elem::U16, 1), 1).err(), Some(Error::Size));
        assert_eq!(src::<u16>(&view(p, 1 << 40, 4, 1 << 30, Elem::U16, 1), 1).err(), Some(Error::Size));
        let pl = src::<u16>(&view(p, 8, 4, 4, Elem::U16, 1), 1).unwrap();
        assert_eq!((pl.width(), pl.height(), pl.row(3).len()), (4, 4, 4));
    }

    impl DaiImage {
        fn with_elem(mut self, e: u8) -> DaiImage {
            self.elem = e;
            self
        }
    }

    #[test]
    fn arrays() {
        let v = [1.0f64, 2.0, 3.0];
        assert_eq!(values(v.as_ptr(), 3), Ok(&v[..]));
        assert_eq!(values::<f64>(std::ptr::null(), 0), Ok(&[][..]));
        assert_eq!(values::<f64>(std::ptr::null(), 1).err(), Some(Error::Null));
        assert_eq!(values((v.as_ptr() as *const u8).wrapping_add(1) as *const f64, 1).err(), Some(Error::Stride));
        assert_eq!(values(v.as_ptr(), usize::MAX / 4).err(), Some(Error::Size), "more than isize::MAX bytes");
        assert_eq!(array::<f64, 2>(v.as_ptr()), Ok([1.0, 2.0]));
        assert_eq!(zeros::<u32>(3), Ok(vec![0; 3]));
        assert_eq!(zeros::<u64>(usize::MAX / 4).err(), Some(Error::Size), "no abort when the memory cannot be allocated");
    }

    #[test]
    fn overlap() {
        let b = [0u8; 100];
        let r = |a: usize, z: usize| (b[a..].as_ptr(), b[z..].as_ptr());
        assert!(no_overlap(&[r(0, 10)], &[r(10, 20)]).is_ok());
        assert_eq!(no_overlap(&[r(0, 11)], &[r(10, 20)]), Err(Error::Overlap));
        assert_eq!(no_overlap(&[r(0, 10), r(5, 6)], &[]), Err(Error::Overlap));
    }

    export! {
        fn test_export_panics(x: i32) {
            if x == 1 {
                panic!("planted");
            }
            require(x == 0)
        }
    }

    #[test]
    fn export_status() {
        unsafe {
            assert_eq!(test_export_panics(0), 0);
            assert_eq!(test_export_panics(2), Error::Size as i32);
            assert_eq!(test_export_panics(1), Error::Panic as i32);
        }
    }
}
