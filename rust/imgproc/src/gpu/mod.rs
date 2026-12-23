mod cl;
mod depth;
mod median;
mod memory;
mod planes;
mod remap;
mod runtime;
mod vpp;

use crate::abi::{export, DaiImage, Error, Result};
use memory::Chain;
use runtime::{Ctx, Family};

pub(crate) fn handle_at(p: *const u64, i: usize) -> u64 {
    if p.is_null() {
        0
    } else {
        unsafe { p.add(i).read_unaligned() }
    }
}

pub(crate) fn gpu_call(body: impl FnOnce(&mut Ctx) -> Result) -> Result {
    body(&mut runtime::get()?.lock())
}

pub(crate) fn with_chain(c: &mut Ctx, f: &Family, body: impl FnOnce(&mut Ctx, &mut Chain) -> Result) -> Result {
    if !c.ensure(f) {
        return Err(Error::Gpu);
    }
    let mut ch = Chain::default();
    let r = body(c, &mut ch);
    let f = ch.finish(c, r.is_ok());
    r.and(f)
}

pub(crate) fn test_view<T>(data: &mut [T], w: usize, h: usize, elem: crate::abi::Elem, channels: u8) -> DaiImage {
    let es = std::mem::size_of::<T>();
    DaiImage {
        data: data.as_mut_ptr() as *mut u8,
        stride: (w * channels as usize * es) as i64,
        width: w as i32,
        height: h as i32,
        elem: elem as u8,
        channels,
        reserved: [0; 6],
    }
}

export! {
    fn dai_gpu_available(available: *mut i32) {
        if available.is_null() {
            return Err(Error::Null);
        }
        unsafe { *available = runtime::get().is_ok() as i32 };
        Ok(())
    }

    fn dai_gpu_import(fd: i32, host: *mut u8, bytes: u64, copy: i32, handle: *mut u64) {
        if handle.is_null() {
            return Err(Error::Null);
        }
        unsafe { *handle = 0 };
        gpu_call(|c| {
            let h = memory::import(c, fd, host, usize::try_from(bytes).map_err(|_| Error::Size)?, copy != 0)?;
            unsafe { *handle = h };
            Ok(())
        })
    }

    fn dai_gpu_release(handle: u64, keep_memory: *mut i32) {
        if keep_memory.is_null() {
            return Err(Error::Null);
        }
        unsafe { *keep_memory = runtime::lost() as i32 };
        let Ok(rt) = runtime::at(handle as usize) else { return Ok(()) };
        let r = memory::release(&mut rt.lock(), handle);
        unsafe { *keep_memory = runtime::lost() as i32 };
        match r {
            Ok(()) | Err(Error::Gpu) => Ok(()),
            Err(e) => Err(e),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probes_pass() {
        let Ok(rt) = runtime::get() else {
            return eprintln!("no OpenCL device: GPU probes skipped");
        };
        let mut c = rt.lock();
        let families = [&planes::FAMILY, &median::FAMILY, &depth::FAMILY, &vpp::FAMILY];
        let failed: Vec<_> = families.iter().filter(|f| !c.ensure(f)).map(|f| f.name).collect();
        assert!(failed.is_empty(), "probes failed: {failed:?}");
    }
}
