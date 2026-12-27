use std::collections::HashMap;
use std::ffi::{c_void, CString};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, MutexGuard, OnceLock};

use super::cl::{self, Api, Handle, Int};
use super::memory::{Slab, Staging};
use crate::abi::{Error, Result};

pub fn ok(e: Int) -> Result {
    if e == cl::SUCCESS {
        Ok(())
    } else {
        Err(Error::Gpu)
    }
}

pub struct DeviceInfo {
    pub name: String,
    pub driver_version: String,
    pub device_version: String,
    pub extensions: String,
    pub max_work_group: usize,
    pub max_alloc: u64,
    pub page_size: usize,
    pub ext_padding: usize,
}

impl DeviceInfo {
    pub fn has(&self, ext: &str) -> bool {
        self.extensions.split_whitespace().any(|e| e == ext)
    }
}

pub struct Family {
    pub name: &'static str,
    pub source: &'static str,
    pub probe: fn(&mut Ctx) -> Result<bool>,
    binary: OnceLock<Option<Vec<u8>>>,
}

impl Family {
    pub const fn new(name: &'static str, source: &'static str, probe: fn(&mut Ctx) -> Result<bool>) -> Family {
        Family { name, source, probe, binary: OnceLock::new() }
    }
}

pub struct Program {
    handle: Handle,
    kernels: HashMap<&'static str, (Handle, usize)>,
}

impl Program {
    fn new(handle: Handle) -> Program {
        Program { handle, kernels: HashMap::new() }
    }
}

const SCRATCH_SLOTS: usize = 4;

pub struct State {
    programs: HashMap<&'static str, Option<Program>>,
    pub buffers: Slab,
    pub staging: Staging,
    consts: HashMap<&'static str, Handle>,
    scratch: [(Handle, usize); SCRATCH_SLOTS],
}

pub struct Runtime {
    pub api: Api,
    pub device: Handle,
    pub context: Handle,
    pub queue: Handle,
    pub info: DeviceInfo,
    pub lost: AtomicBool,
    state: Mutex<State>,
}

unsafe impl Sync for Runtime {}
unsafe impl Send for Runtime {}

// One OpenCL context per thread slot: Adreno fair-shares the GPU across contexts, not queues or threads.
pub const RUNTIMES: usize = 16;

static RUNTIME: [OnceLock<Option<&'static Runtime>>; RUNTIMES] = [const { OnceLock::new() }; RUNTIMES];
static THREADS: Mutex<[usize; RUNTIMES]> = Mutex::new([0; RUNTIMES]);

struct Slot(usize);

impl Slot {
    fn take() -> Slot {
        let mut threads = THREADS.lock().unwrap_or_else(|e| e.into_inner());
        let i = (0..RUNTIMES).min_by_key(|&i| threads[i]).unwrap_or(0);
        threads[i] += 1;
        Slot(i)
    }
}

impl Drop for Slot {
    fn drop(&mut self) {
        THREADS.lock().unwrap_or_else(|e| e.into_inner())[self.0] -= 1;
    }
}

thread_local! {
    static SLOT: Slot = Slot::take();
}

pub fn get() -> Result<&'static Runtime> {
    let own = SLOT.try_with(|s| s.0).unwrap_or(0);
    at(if created(own).is_some() { own } else { 0 })
}

pub fn at(index: usize) -> Result<&'static Runtime> {
    created(index % RUNTIMES).filter(|r| !r.lost.load(Ordering::SeqCst)).ok_or(Error::Gpu)
}

fn created(index: usize) -> Option<&'static Runtime> {
    *RUNTIME[index].get_or_init(|| Runtime::create(index).map(|r| &*Box::leak(Box::new(r))))
}

impl Runtime {
    fn create(index: usize) -> Option<Runtime> {
        cl::LIBRARIES.iter().find_map(|name| {
            let api = Api::load(name)?;
            let (platform, device) = first_device(&api)?;
            Self::with_device(index, api, platform, device)
        })
    }

    fn with_device(index: usize, api: Api, platform: Handle, device: Handle) -> Option<Runtime> {
        let props = [cl::CONTEXT_PLATFORM, platform as isize, 0];
        let mut e = 0;
        let context = unsafe { (api.create_context)(props.as_ptr(), 1, &device, std::ptr::null(), std::ptr::null_mut(), &mut e) };
        if e != cl::SUCCESS || context.is_null() {
            return None;
        }
        let queue = unsafe { (api.create_command_queue)(context, device, 0, &mut e) };
        if e != cl::SUCCESS || queue.is_null() {
            return None;
        }
        let info = device_info(&api, device);
        let mut buffers = Slab::default();
        buffers.last = index as u64;
        let state = State {
            programs: HashMap::new(),
            buffers,
            staging: Staging::default(),
            consts: HashMap::new(),
            scratch: [(std::ptr::null_mut(), 0); SCRATCH_SLOTS],
        };
        Some(Runtime { api, device, context, queue, info, lost: AtomicBool::new(false), state: Mutex::new(state) })
    }

    pub fn lock(&'static self) -> Ctx {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        Ctx { rt: self, st }
    }
}

fn first_device(api: &Api) -> Option<(Handle, Handle)> {
    let mut n = 0u32;
    if unsafe { (api.get_platform_ids)(0, std::ptr::null_mut(), &mut n) } != cl::SUCCESS || n == 0 {
        return None;
    }
    let mut platforms = vec![std::ptr::null_mut(); n as usize];
    if unsafe { (api.get_platform_ids)(n, platforms.as_mut_ptr(), std::ptr::null_mut()) } != cl::SUCCESS {
        return None;
    }
    platforms.into_iter().find_map(|p| {
        let mut d: Handle = std::ptr::null_mut();
        let mut found = 0u32;
        let e = unsafe { (api.get_device_ids)(p, cl::DEVICE_TYPE_ALL, 1, &mut d, &mut found) };
        (e == cl::SUCCESS && found > 0 && !d.is_null()).then_some((p, d))
    })
}

fn device_info(api: &Api, d: Handle) -> DeviceInfo {
    let mut info = DeviceInfo {
        name: cl::info_string(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_NAME, n, v, r) }),
        driver_version: cl::info_string(|n, v, r| unsafe { (api.get_device_info)(d, cl::DRIVER_VERSION, n, v, r) }),
        device_version: cl::info_string(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_VERSION, n, v, r) }),
        extensions: cl::info_string(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_EXTENSIONS, n, v, r) }),
        max_work_group: cl::info_value(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_MAX_WORK_GROUP_SIZE, n, v, r) }),
        max_alloc: cl::info_value(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_MAX_MEM_ALLOC_SIZE, n, v, r) }),
        page_size: 0,
        ext_padding: 0,
    };
    if info.has("cl_qcom_ext_host_ptr") {
        info.page_size = cl::info_value(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_PAGE_SIZE_QCOM, n, v, r) });
        info.ext_padding = cl::info_value(|n, v, r| unsafe { (api.get_device_info)(d, cl::DEVICE_EXT_MEM_PADDING_IN_BYTES_QCOM, n, v, r) });
    }
    info
}

pub struct Ctx {
    pub rt: &'static Runtime,
    pub st: MutexGuard<'static, State>,
}

pub enum Arg<'a> {
    Mem(Handle),
    I32(i32),
    U32(u32),
    Bytes(&'a [u8]),
}

impl Ctx {
    pub fn api(&self) -> &'static Api {
        &self.rt.api
    }

    fn program(&mut self, f: &Family) -> Result<&mut Program> {
        if !self.st.programs.contains_key(f.name) {
            let binary = f.binary.get_or_init(|| self.compile(f));
            if !self.st.programs.contains_key(f.name) {
                let handle = binary.as_ref().and_then(|b| self.build(f, b).or_else(|_| self.build(f, &[])).ok());
                self.st.programs.insert(f.name, handle.map(Program::new));
            }
        }
        self.st.programs.get_mut(f.name).and_then(Option::as_mut).ok_or(Error::Gpu)
    }

    fn compile(&mut self, f: &Family) -> Option<Vec<u8>> {
        let key = self.cache_key(f);
        if let Some(cached) = load_cached_binary(&key).filter(|b| self.build_and_probe(f, b).is_some()) {
            return Some(cached);
        }
        let handle = self.build_and_probe(f, &[])?;
        let bin = self.binary(handle);
        if !bin.is_empty() {
            store_cached_binary(&key, &bin);
        }
        Some(bin)
    }

    fn build_and_probe(&mut self, f: &Family, binary: &[u8]) -> Option<Handle> {
        let handle = self.build(f, binary).ok()?;
        self.st.programs.insert(f.name, Some(Program::new(handle)));
        if matches!((f.probe)(self), Ok(true)) {
            return Some(handle);
        }
        if let Some(Some(p)) = self.st.programs.insert(f.name, None) {
            release_program(&self.rt.api, p);
        }
        None
    }

    fn cache_key(&self, f: &Family) -> String {
        let info = &self.rt.info;
        let parts: [&[u8]; 7] = [
            b"dai-imgproc-cl-v1",
            &(std::mem::size_of::<usize>() as u64).to_le_bytes(),
            f.name.as_bytes(),
            b"-cl-std=CL1.2",
            info.name.as_bytes(),
            info.driver_version.as_bytes(),
            info.device_version.as_bytes(),
        ];
        let (h0, h1) = hash128(&parts, f.source.as_bytes());
        format!("{}-{h0:016x}{h1:016x}.bin", f.name)
    }

    fn binary(&self, program: Handle) -> Vec<u8> {
        let api = &self.rt.api;
        let bytes = cl::info_value(|n, v, r| unsafe { (api.get_program_info)(program, cl::PROGRAM_BINARY_SIZES, n, v, r) });
        let mut data = vec![0u8; bytes];
        let mut p = data.as_mut_ptr();
        let (size, at) = (std::mem::size_of::<*mut u8>(), &mut p as *mut *mut u8 as *mut c_void);
        if bytes == 0 || unsafe { (api.get_program_info)(program, cl::PROGRAM_BINARIES, size, at, std::ptr::null_mut()) } != cl::SUCCESS {
            data.clear();
        }
        data
    }

    pub fn ensure(&mut self, f: &Family) -> bool {
        self.program(f).is_ok()
    }

    fn build(&self, f: &Family, binary: &[u8]) -> Result<Handle> {
        let api = &self.rt.api;
        let options = c"-cl-std=CL1.2";
        let mut e = 0;
        let prog = if binary.is_empty() {
            let src = CString::new(f.source).map_err(|_| Error::Gpu)?;
            unsafe { (api.create_program_with_source)(self.rt.context, 1, &src.as_ptr(), std::ptr::null(), &mut e) }
        } else {
            let (size, data) = (binary.len(), binary.as_ptr());
            unsafe { (api.create_program_with_binary)(self.rt.context, 1, &self.rt.device, &size, &data, std::ptr::null_mut(), &mut e) }
        };
        ok(e)?;
        let built = unsafe { (api.build_program)(prog, 1, &self.rt.device, options.as_ptr(), std::ptr::null(), std::ptr::null_mut()) };
        if built != cl::SUCCESS {
            unsafe { (api.release_program)(prog) };
            return Err(Error::Gpu);
        }
        Ok(prog)
    }

    pub fn kernel(&mut self, f: &Family, name: &'static str) -> Result<(Handle, usize)> {
        let api = &self.rt.api;
        let device = self.rt.device;
        let p = self.program(f)?;
        if let Some(k) = p.kernels.get(name) {
            return Ok(*k);
        }
        let c = CString::new(name).map_err(|_| Error::Gpu)?;
        let mut e = 0;
        let k = unsafe { (api.create_kernel)(p.handle, c.as_ptr(), &mut e) };
        ok(e)?;
        let wg = cl::info_value::<usize>(|n, v, r| unsafe { (api.get_kernel_work_group_info)(k, device, cl::KERNEL_WORK_GROUP_SIZE, n, v, r) }).max(1);
        p.kernels.insert(name, (k, wg));
        Ok((k, wg))
    }

    pub fn run(&mut self, f: &Family, name: &'static str, args: &[Arg], global: [usize; 2]) -> Result {
        self.run_local(f, name, args, global, None)
    }

    pub fn run_local(&mut self, f: &Family, name: &'static str, args: &[Arg], global: [usize; 2], local: Option<[usize; 2]>) -> Result {
        if global[0] == 0 || global[1] == 0 {
            return Ok(());
        }
        let (k, max_wg) = self.kernel(f, name)?;
        let api = self.api();
        for (i, a) in args.iter().enumerate() {
            let (size, ptr): (usize, *const c_void) = match a {
                Arg::Mem(m) => (std::mem::size_of::<Handle>(), m as *const Handle as *const c_void),
                Arg::I32(v) => (4, v as *const i32 as *const c_void),
                Arg::U32(v) => (4, v as *const u32 as *const c_void),
                Arg::Bytes(b) => (b.len(), b.as_ptr() as *const c_void),
            };
            ok(unsafe { (api.set_kernel_arg)(k, i as cl::Uint, size, ptr) })?;
        }
        let max_wg = max_wg.min(self.rt.info.max_work_group.max(1));
        let local = local.unwrap_or_else(|| {
            let mut l = [32, 4];
            while l[0] * l[1] > max_wg && l[1] > 1 {
                l[1] /= 2;
            }
            while l[0] * l[1] > max_wg && l[0] > 1 {
                l[0] /= 2;
            }
            [l[0].min(global[0].next_power_of_two()), l[1].min(global[1].next_power_of_two())]
        });
        let g = [global[0].div_ceil(local[0]) * local[0], global[1].div_ceil(local[1]) * local[1]];
        ok(unsafe {
            (api.enqueue_nd_range_kernel)(self.rt.queue, k, 2, std::ptr::null(), g.as_ptr(), local.as_ptr(), 0, std::ptr::null(), std::ptr::null_mut())
        })
    }

    pub fn constant(&mut self, key: &'static str, make: impl FnOnce() -> Vec<u8>) -> Result<Handle> {
        if let Some(h) = self.st.consts.get(key) {
            return Ok(*h);
        }
        let bytes = make();
        let mut e = 0;
        let m = unsafe {
            (self.api().create_buffer)(self.rt.context, cl::MEM_READ_ONLY | cl::MEM_COPY_HOST_PTR, bytes.len(), bytes.as_ptr() as *mut c_void, &mut e)
        };
        ok(e)?;
        self.st.consts.insert(key, m);
        Ok(m)
    }

    pub fn scratch(&mut self, slot: usize, bytes: usize) -> Result<Handle> {
        let (h, n) = self.st.scratch[slot];
        if !h.is_null() && n >= bytes {
            return Ok(h);
        }
        let size = bytes.div_ceil(1 << 20) << 20;
        let mut e = 0;
        let m = unsafe { (self.api().create_buffer)(self.rt.context, cl::MEM_READ_WRITE, size, std::ptr::null_mut(), &mut e) };
        ok(e)?;
        if !h.is_null() {
            unsafe { (self.api().release_mem_object)(h) };
        }
        self.st.scratch[slot] = (m, size);
        Ok(m)
    }
}

fn release_program(api: &Api, p: Program) {
    for (k, _) in p.kernels.values() {
        unsafe { (api.release_kernel)(*k) };
    }
    unsafe { (api.release_program)(p.handle) };
}

const CACHE_MAGIC: &[u8; 8] = b"DAICL001";
const MAX_CACHE_FILES: usize = 16;
const STALE_TMP_AGE: std::time::Duration = std::time::Duration::from_secs(60);

fn fnv1a_update(mut h: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

fn hash128(parts: &[&[u8]], tail: &[u8]) -> (u64, u64) {
    let mut h0 = 0xcbf2_9ce4_8422_2325u64;
    let mut h1 = 0x8422_2325_cbf2_9ce4u64;
    for &p in parts.iter().chain(std::iter::once(&tail)) {
        let len = (p.len() as u64).to_le_bytes();
        h0 = fnv1a_update(fnv1a_update(h0, &len), p);
        h1 = fnv1a_update(fnv1a_update(h1, p), &len);
        h1 = h1.rotate_left(17).wrapping_add(0x9e37_79b9_7f4a_7c15);
    }
    (h0, h1)
}

#[cfg(unix)]
fn private_dir(dir: std::path::PathBuf) -> Option<std::path::PathBuf> {
    use std::os::unix::fs::{DirBuilderExt, MetadataExt};
    extern "C" {
        fn geteuid() -> u32;
    }
    let _ = std::fs::DirBuilder::new().mode(0o700).create(&dir);
    let m = std::fs::symlink_metadata(&dir).ok()?;
    (m.is_dir() && m.uid() == unsafe { geteuid() } && m.mode() & 0o022 == 0).then_some(dir)
}

#[cfg(not(unix))]
fn private_dir(_: std::path::PathBuf) -> Option<std::path::PathBuf> {
    None
}

fn cache_dir_from(override_dir: Option<std::path::PathBuf>) -> Option<std::path::PathBuf> {
    if let Some(dir) = override_dir.filter(|d| !d.as_os_str().is_empty()) {
        if let Some(parent) = dir.parent().filter(|p| !p.as_os_str().is_empty()) {
            let _ = std::fs::create_dir_all(parent);
        }
        if let Some(ok) = private_dir(dir) {
            return Some(ok);
        }
    }
    private_dir(std::env::temp_dir().join("dai-imgproc-cl-cache"))
}

fn cache_dir() -> Option<std::path::PathBuf> {
    cache_dir_from(std::env::var_os("DAI_IMGPROC_CL_CACHE").map(std::path::PathBuf::from))
}

fn cache_path(key: &str) -> Option<std::path::PathBuf> {
    Some(cache_dir()?.join(key))
}

fn load_cached_binary_in(dir: &std::path::Path, key: &str) -> Option<Vec<u8>> {
    let bytes = std::fs::read(dir.join(key)).ok()?;
    if bytes.len() <= 24 || &bytes[..8] != CACHE_MAGIC {
        return None;
    }
    let stored0 = u64::from_le_bytes(bytes[8..16].try_into().ok()?);
    let stored1 = u64::from_le_bytes(bytes[16..24].try_into().ok()?);
    let payload = &bytes[24..];
    let (h0, h1) = hash128(&[CACHE_MAGIC], payload);
    if (h0, h1) != (stored0, stored1) {
        return None;
    }
    Some(payload.to_vec())
}

fn load_cached_binary(key: &str) -> Option<Vec<u8>> {
    load_cached_binary_in(&cache_dir()?, key)
}

fn prune_cache(dir: &std::path::Path, keep_name: &str, max_files: usize, stale_age: std::time::Duration) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    let now = std::time::SystemTime::now();
    let mut bins: Vec<(std::time::SystemTime, std::path::PathBuf)> = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        let Some(name) = path.file_name().and_then(|s| s.to_str()) else { continue };
        let Ok(meta) = std::fs::symlink_metadata(&path) else { continue };
        if !meta.is_file() {
            continue;
        }
        let modified = meta.modified().unwrap_or(std::time::UNIX_EPOCH);
        if name.ends_with(".tmp") {
            if now.duration_since(modified).unwrap_or_default() >= stale_age {
                let _ = std::fs::remove_file(&path);
            }
        } else if name.ends_with(".bin") && name != keep_name {
            bins.push((modified, path));
        }
    }
    let keep_others = max_files.saturating_sub(1);
    if bins.len() > keep_others {
        bins.sort_by(|a, b| b.0.cmp(&a.0));
        for (_, path) in bins.into_iter().skip(keep_others) {
            let _ = std::fs::remove_file(path);
        }
    }
}

fn store_cached_binary_in(dir: &std::path::Path, key: &str, binary: &[u8]) {
    let path = dir.join(key);
    let (h0, h1) = hash128(&[CACHE_MAGIC], binary);
    let mut out = Vec::with_capacity(24 + binary.len());
    out.extend_from_slice(CACHE_MAGIC);
    out.extend_from_slice(&h0.to_le_bytes());
    out.extend_from_slice(&h1.to_le_bytes());
    out.extend_from_slice(binary);
    static SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let seq = SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp = dir.join(format!("{key}.{}.{seq}.tmp", std::process::id()));
    if std::fs::write(&tmp, &out).is_ok() {
        if std::fs::rename(&tmp, &path).is_ok() {
            prune_cache(dir, key, MAX_CACHE_FILES, STALE_TMP_AGE);
        } else {
            let _ = std::fs::remove_file(&tmp);
        }
    } else {
        let _ = std::fs::remove_file(&tmp);
    }
}

fn store_cached_binary(key: &str, binary: &[u8]) {
    let Some(dir) = cache_dir() else { return };
    store_cached_binary_in(&dir, key, binary);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_copy_buffer_that_is_too_small_is_replaced() {
        use super::super::memory::{Chain, Dir};
        use std::sync::atomic::AtomicUsize;
        static MADE: AtomicUsize = AtomicUsize::new(0);
        static RELEASED: AtomicUsize = AtomicUsize::new(0);
        unsafe extern "system" fn context(_: *const isize, _: cl::Uint, _: *const Handle, _: *const c_void, _: *mut c_void, _: *mut cl::Int) -> Handle {
            1 as Handle
        }
        unsafe extern "system" fn queue(_: Handle, _: Handle, _: cl::Bitfield, _: *mut cl::Int) -> Handle {
            1 as Handle
        }
        unsafe extern "system" fn create(_: Handle, _: cl::Bitfield, _: usize, _: *mut c_void, _: *mut cl::Int) -> Handle {
            (MADE.fetch_add(1, Ordering::Relaxed) + 1) as Handle
        }
        unsafe extern "system" fn release(_: Handle) -> cl::Int {
            RELEASED.fetch_add(1, Ordering::Relaxed);
            cl::SUCCESS
        }
        let api = Api { create_context: context, create_command_queue: queue, create_buffer: create, release_mem_object: release, ..Api::zeros() };
        let rt: &'static Runtime = Box::leak(Box::new(Runtime::with_device(0, api, std::ptr::null_mut(), std::ptr::null_mut()).unwrap()));
        let mut memory = vec![0u8; 1 << 21];
        let mut copy = |rows: usize, count: usize| {
            let (mut c, mut chain) = (rt.lock(), Chain::default());
            for _ in 0..count {
                chain.bind(&mut c, &super::super::test_view(&mut memory, 1 << 16, rows, crate::abi::Elem::U8, 1), 0, Dir::Read).unwrap();
            }
            chain.finish(&mut c, true).unwrap();
        };
        for rows in (1..=32).chain((1..=32).rev()) {
            copy(rows, 2);
            copy(1, 1);
            copy(1, 0);
            assert_eq!(MADE.load(Ordering::Relaxed) - RELEASED.load(Ordering::Relaxed), 2);
        }
        assert_eq!(MADE.load(Ordering::Relaxed), 64);
    }

    #[test]
    fn binary_cache_roundtrip_and_corruption() {
        let key = format!("test-cache-{}.bin", std::process::id());
        let path = cache_path(&key).unwrap();
        let _ = std::fs::remove_file(&path);
        assert!(load_cached_binary(&key).is_none());
        let payload = b"sample-opencl-program-binary-bytes";
        store_cached_binary(&key, payload);
        assert_eq!(load_cached_binary(&key).as_deref(), Some(payload.as_slice()));
        let mut raw = std::fs::read(&path).unwrap();
        let last = raw.len() - 1;
        raw[last] ^= 0xff;
        std::fs::write(&path, &raw).unwrap();
        assert!(load_cached_binary(&key).is_none());
        let _ = std::fs::remove_file(&path);
    }

    #[cfg(unix)]
    #[test]
    fn binary_cache_needs_a_private_folder() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!("dai-private-dir-{}", std::process::id()));
        assert_eq!(private_dir(dir.clone()), Some(dir.clone()));
        std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o777)).unwrap();
        assert!(private_dir(dir.clone()).is_none());
        std::fs::remove_dir(&dir).unwrap();
        std::os::unix::fs::symlink(std::env::temp_dir(), &dir).unwrap();
        assert!(private_dir(dir.clone()).is_none());
        std::fs::remove_file(&dir).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn binary_cache_override_and_pruning() {
        use std::os::unix::fs::PermissionsExt;
        let root = std::env::temp_dir().join(format!("dai-cache-override-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let nested = root.join("sub").join("cl-cache");
        let dir = cache_dir_from(Some(nested.clone())).unwrap();
        assert_eq!(dir, nested);
        for i in 0..5 {
            store_cached_binary_in(&dir, &format!("k{i}.bin"), b"payload");
        }
        std::fs::write(dir.join("stale.1.0.tmp"), b"partial").unwrap();
        prune_cache(&dir, "k4.bin", 3, std::time::Duration::ZERO);
        assert!(!dir.join("stale.1.0.tmp").exists());
        assert!(dir.join("k4.bin").exists());
        let bin_count = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .filter(|e| e.file_name().to_str().is_some_and(|n| n.ends_with(".bin")))
            .count();
        assert_eq!(bin_count, 3);
        std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o777)).unwrap();
        let fallback = cache_dir_from(Some(nested)).unwrap();
        assert_eq!(fallback, std::env::temp_dir().join("dai-imgproc-cl-cache"));
        let _ = std::fs::remove_dir_all(&root);
    }
}
