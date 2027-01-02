use std::marker::PhantomData;
use std::ops::Range;

#[derive(Clone, Copy)]
pub struct Plane<'a, T> {
    ptr: *const T,
    stride: isize,
    width: usize,
    height: usize,
    channels: usize,
    _life: PhantomData<&'a [T]>,
}

unsafe impl<T: Sync> Send for Plane<'_, T> {}
unsafe impl<T: Sync> Sync for Plane<'_, T> {}

impl<'a, T> Plane<'a, T> {
    pub unsafe fn from_raw(ptr: *const T, stride: isize, width: usize, height: usize, channels: usize) -> Self {
        Plane { ptr, stride, width, height, channels, _life: PhantomData }
    }
    pub fn width(&self) -> usize {
        self.width
    }
    pub fn height(&self) -> usize {
        self.height
    }
    pub fn channels(&self) -> usize {
        self.channels
    }
    pub fn stride(&self) -> isize {
        self.stride
    }
    pub fn as_ptr(&self) -> *const T {
        self.ptr
    }
    #[inline(always)]
    pub fn row(&self, y: usize) -> &'a [T] {
        assert!(y < self.height);
        unsafe { std::slice::from_raw_parts(self.ptr.offset(y as isize * self.stride), self.width * self.channels) }
    }
    pub fn rows(&self, r: Range<usize>) -> Plane<'a, T> {
        self.crop(0, r.start, self.width, r.len())
    }
    pub fn crop(&self, x: usize, y: usize, w: usize, h: usize) -> Plane<'a, T> {
        assert!(x + w <= self.width && y + h <= self.height);
        let ptr = unsafe { self.ptr.offset(y as isize * self.stride).add(x * self.channels) };
        Plane { ptr, width: w, height: h, ..*self }
    }
    pub fn byte_range(&self) -> (*const u8, *const u8) {
        byte_range(self.ptr, self.stride, self.width * self.channels, self.height)
    }
}

pub struct PlaneMut<'a, T> {
    ptr: *mut T,
    stride: isize,
    width: usize,
    height: usize,
    channels: usize,
    _life: PhantomData<&'a mut [T]>,
}

unsafe impl<T: Send> Send for PlaneMut<'_, T> {}
unsafe impl<T: Sync> Sync for PlaneMut<'_, T> {}

impl<'a, T> PlaneMut<'a, T> {
    pub unsafe fn from_raw(ptr: *mut T, stride: isize, width: usize, height: usize, channels: usize) -> Self {
        PlaneMut { ptr, stride, width, height, channels, _life: PhantomData }
    }
    pub fn width(&self) -> usize {
        self.width
    }
    pub fn height(&self) -> usize {
        self.height
    }
    pub fn channels(&self) -> usize {
        self.channels
    }
    pub fn stride(&self) -> isize {
        self.stride
    }
    pub fn as_mut_ptr(&mut self) -> *mut T {
        self.ptr
    }
    #[inline(always)]
    pub fn row(&self, y: usize) -> &[T] {
        self.as_plane().row(y)
    }
    #[inline(always)]
    pub fn row_mut(&mut self, y: usize) -> &mut [T] {
        assert!(y < self.height);
        unsafe { std::slice::from_raw_parts_mut(self.ptr.offset(y as isize * self.stride), self.width * self.channels) }
    }
    pub fn rows2_mut(&mut self, a: usize, b: usize) -> (&mut [T], &mut [T]) {
        assert!(a != b && a < self.height && b < self.height);
        let n = self.width * self.channels;
        unsafe {
            (
                std::slice::from_raw_parts_mut(self.ptr.offset(a as isize * self.stride), n),
                std::slice::from_raw_parts_mut(self.ptr.offset(b as isize * self.stride), n),
            )
        }
    }
    pub fn as_plane(&self) -> Plane<'_, T> {
        Plane { ptr: self.ptr, stride: self.stride, width: self.width, height: self.height, channels: self.channels, _life: PhantomData }
    }
    pub fn rows_mut(&mut self, r: Range<usize>) -> PlaneMut<'_, T> {
        unsafe { self.band(r) }
    }
    pub unsafe fn band(&self, r: Range<usize>) -> PlaneMut<'a, T> {
        assert!(r.start <= r.end && r.end <= self.height);
        PlaneMut { ptr: unsafe { self.ptr.offset(r.start as isize * self.stride) }, height: r.len(), ..*self }
    }
    pub fn byte_range(&self) -> (*const u8, *const u8) {
        byte_range(self.ptr, self.stride, self.width * self.channels, self.height)
    }
    pub fn is_view_of(&self, p: &Plane<T>) -> bool {
        std::ptr::eq(self.ptr, p.ptr) && self.stride == p.stride && (self.width, self.height, self.channels) == (p.width, p.height, p.channels)
    }
}

fn byte_range<T>(p: *const T, stride: isize, row: usize, h: usize) -> (*const u8, *const u8) {
    let es = std::mem::size_of::<T>() as isize;
    let last = (h as isize - 1) * stride * es;
    let p = p as *const u8;
    (p.wrapping_offset(last.min(0)), p.wrapping_offset(last.max(0) + row as isize * es))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_crop_negative_stride() {
        let mut v: Vec<u8> = (0..40).collect();
        let p = unsafe { Plane::from_raw(v.as_ptr().add(30), -10, 3, 4, 2) };
        assert_eq!(p.row(0), &[30, 31, 32, 33, 34, 35]);
        assert_eq!(p.row(3), &[0, 1, 2, 3, 4, 5]);
        assert_eq!(p.crop(1, 2, 2, 2).row(1), &[2, 3, 4, 5]);
        let (a, b) = p.byte_range();
        assert_eq!((a, b), (v.as_ptr(), unsafe { v.as_ptr().add(36) }));
        let mut m = unsafe { PlaneMut::from_raw(v.as_mut_ptr(), 10, 3, 4, 2) };
        let (r0, r3) = m.rows2_mut(0, 3);
        r0[0] = 99;
        r3[5] = 98;
        assert_eq!(m.rows_mut(3..4).row(0)[5], 98);
        assert_eq!(v[0], 99);
    }

    #[test]
    #[should_panic]
    fn row_out_of_range_panics() {
        let v = [0u8; 4];
        let p = unsafe { Plane::from_raw(v.as_ptr(), 2, 2, 2, 1) };
        p.row(2);
    }
}
