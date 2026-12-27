use std::collections::HashMap;
use std::ffi::c_void;

use super::cl::{self, Handle};
use super::runtime::{ok, Ctx, RUNTIMES};
use crate::abi::{DaiImage, Elem, Error, Result};

pub struct Buffer {
    mem: Handle,
    host: *mut u8,
    bytes: usize,
    copy: bool,
}

impl Buffer {
    fn offset(&self, p: *const u8, len: usize) -> Option<usize> {
        (p as usize).checked_sub(self.host as usize).filter(|o| o + len <= self.bytes)
    }
}

#[derive(Default)]
pub struct Slab {
    buffers: HashMap<u64, Buffer>,
    pub last: u64,
}

#[derive(Default)]
pub struct Staging {
    free: Vec<(Handle, usize)>,
}

const STAGING_KEEP: usize = 16;
const STAGING_GRAIN: usize = 1 << 16;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Dir {
    Read,
    Write,
}

#[derive(Clone, Copy)]
pub struct Bound {
    pub mem: Handle,
    pub off: i32,
    pub stride: i32,
}

struct Download {
    mem: Handle,
    host: *mut u8,
    row: usize,
    rows: usize,
    pitch: usize,
}

#[derive(Default)]
pub struct Chain {
    taken: Vec<(Handle, usize)>,
    downloads: Vec<Download>,
}

fn layout(img: &DaiImage) -> Result<(usize, usize, usize, *mut u8, i64)> {
    let es = Elem::from_u8(img.elem).ok_or(Error::Type)?.size();
    if img.data.is_null() {
        return Err(Error::Null);
    }
    if img.width <= 0 || img.height <= 0 || img.channels == 0 {
        return Err(Error::Size);
    }
    let row = img.width as usize * img.channels as usize * es;
    let h = img.height as usize;
    let stride = if h == 1 { row as i64 } else { img.stride };
    if (h > 1 && (stride.unsigned_abs() as usize) < row) || stride % es as i64 != 0 || img.data as usize % es != 0 {
        return Err(Error::Stride);
    }
    let span = stride.unsigned_abs() as usize * (h - 1) + row;
    let lowest = if stride < 0 { img.data.wrapping_offset((stride * (h as i64 - 1)) as isize) } else { img.data };
    Ok((es, row, span, lowest, stride))
}

const MAX_BYTES: usize = i32::MAX as usize;

impl Chain {
    pub fn bind(&mut self, c: &mut Ctx, img: &DaiImage, handle: u64, dir: Dir) -> Result<Bound> {
        let (es, row, span, lowest, stride) = layout(img)?;
        let row0 = img.data as usize - lowest as usize;
        let api = c.api();
        let queue = c.rt.queue;
        if let Some(b) = c.st.buffers.buffers.get(&handle) {
            let start = b.offset(lowest, span).ok_or(Error::Arg)?;
            if dir == Dir::Write && b.copy {
                return Err(Error::Arg);
            }
            if start + span > MAX_BYTES || (start + row0) % es != 0 {
                return Err(Error::Gpu);
            }
            return Ok(Bound { mem: b.mem, off: ((start + row0) / es) as i32, stride: (stride / es as i64) as i32 });
        }
        if span > MAX_BYTES {
            return Err(Error::Gpu);
        }
        let mem = self.take(c, span)?;
        if dir == Dir::Read {
            ok(unsafe { (api.enqueue_write_buffer)(queue, mem, cl::TRUE, 0, span, lowest as *const c_void, 0, std::ptr::null(), std::ptr::null_mut()) })?;
        } else {
            self.downloads.push(Download { mem, host: lowest, row, rows: img.height as usize, pitch: stride.unsigned_abs() as usize });
        }
        Ok(Bound { mem, off: (row0 / es) as i32, stride: (stride / es as i64) as i32 })
    }

    pub fn table(&mut self, c: &mut Ctx, data: &[u8], handle: u64) -> Result<Handle> {
        if let Some(b) = c.st.buffers.buffers.get(&handle) {
            if b.copy && b.offset(data.as_ptr(), data.len()) == Some(0) {
                return Ok(b.mem);
            }
        }
        let mem = self.take(c, data.len().max(4))?;
        ok(unsafe {
            (c.api().enqueue_write_buffer)(c.rt.queue, mem, cl::TRUE, 0, data.len(), data.as_ptr() as *const c_void, 0, std::ptr::null(), std::ptr::null_mut())
        })?;
        Ok(mem)
    }

    fn take(&mut self, c: &mut Ctx, bytes: usize) -> Result<Handle> {
        let pool = &mut c.st.staging.free;
        let best = pool.iter().enumerate().filter(|(_, b)| b.1 >= bytes).min_by_key(|(_, b)| b.1).map(|(i, _)| i);
        let b = match best {
            Some(i) => pool.swap_remove(i),
            None => {
                let size = bytes.div_ceil(STAGING_GRAIN) * STAGING_GRAIN;
                let mut e = 0;
                let m = unsafe { (c.api().create_buffer)(c.rt.context, cl::MEM_READ_WRITE | cl::MEM_ALLOC_HOST_PTR, size, std::ptr::null_mut(), &mut e) };
                ok(e)?;
                (m, size)
            }
        };
        self.taken.push(b);
        Ok(b.0)
    }

    pub fn finish(mut self, c: &mut Ctx, body_ok: bool) -> Result {
        let api = c.api();
        let queue = c.rt.queue;
        let mut first: Result = Ok(());
        let mut note = |r: Result| {
            if first.is_ok() {
                first = r;
            }
        };
        for d in self.downloads.iter().filter(|_| body_ok) {
            let len = d.pitch * (d.rows - 1) + d.row;
            let mut e = 0;
            let p = unsafe { (api.enqueue_map_buffer)(queue, d.mem, cl::TRUE, cl::MAP_READ, 0, len, 0, std::ptr::null(), std::ptr::null_mut(), &mut e) }
                as *const u8;
            if e != cl::SUCCESS || p.is_null() {
                note(Err(Error::Gpu));
                break;
            }
            for r in 0..d.rows {
                unsafe { std::ptr::copy_nonoverlapping(p.add(r * d.pitch), d.host.add(r * d.pitch), d.row) };
            }
            let e = unsafe { (api.enqueue_unmap_mem_object)(queue, d.mem, p as *mut c_void, 0, std::ptr::null(), std::ptr::null_mut()) };
            if e != cl::SUCCESS {
                note(Err(Error::Gpu));
            }
        }
        if unsafe { (api.finish)(queue) } != cl::SUCCESS {
            super::runtime::lose();
            std::mem::take(&mut self.taken);
            note(Err(Error::Gpu));
            return first;
        }
        let pool = &mut c.st.staging.free;
        pool.append(&mut self.taken);
        while pool.len() > STAGING_KEEP {
            let (i, _) = pool.iter().enumerate().min_by_key(|(_, b)| b.1).expect("not empty");
            let (m, _) = pool.swap_remove(i);
            unsafe { (api.release_mem_object)(m) };
        }
        first
    }
}

pub fn import(c: &mut Ctx, fd: i32, host: *mut u8, bytes: usize, copy: bool) -> Result<u64> {
    if host.is_null() {
        return Err(Error::Null);
    }
    if bytes == 0 || bytes > MAX_BYTES || bytes as u64 > c.rt.info.max_alloc.max(1) {
        return Err(Error::Size);
    }
    let api = c.api();
    let info = &c.rt.info;
    let mut e = 0;
    let (mem, size) = if copy {
        let m = unsafe { (api.create_buffer)(c.rt.context, cl::MEM_READ_ONLY | cl::MEM_COPY_HOST_PTR, bytes, host as *mut c_void, &mut e) };
        (m, bytes)
    } else {
        let size = bytes.saturating_sub(info.ext_padding);
        // IO-coherent dma-bufs need no per-frame map/unmap (mapping doubles latency for small submissions).
        if fd < 0 || size == 0 || host as usize % info.page_size.max(4096) != 0 || !info.has("cl_qcom_ext_host_ptr_iocoherent") {
            return Err(Error::Gpu);
        }
        let mut desc =
            cl::IonHostPtr { allocation_type: cl::MEM_ION_HOST_PTR_QCOM, host_cache_policy: cl::MEM_HOST_IOCOHERENT_QCOM, fd, host_ptr: host as *mut c_void };
        let m = unsafe {
            (api.create_buffer)(
                c.rt.context,
                cl::MEM_READ_WRITE | cl::MEM_USE_HOST_PTR | cl::MEM_EXT_HOST_PTR_QCOM,
                size,
                &mut desc as *mut cl::IonHostPtr as *mut c_void,
                &mut e,
            )
        };
        (m, size)
    };
    ok(e)?;
    let s = &mut c.st.buffers;
    s.last += RUNTIMES as u64;
    s.buffers.insert(s.last, Buffer { mem, host, bytes: size, copy });
    Ok(s.last)
}

pub fn release(c: &mut Ctx, h: u64) -> Result {
    let b = c.st.buffers.buffers.remove(&h).ok_or(Error::Arg)?;
    let api = c.api();
    if unsafe { (api.finish)(c.rt.queue) } != cl::SUCCESS {
        super::runtime::lose();
        return Err(Error::Gpu);
    }
    ok(unsafe { (api.release_mem_object)(b.mem) })
}
