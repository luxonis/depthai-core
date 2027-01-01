use std::ffi::{c_char, c_void, CStr};

pub type Int = i32;
pub type Uint = u32;
pub type Bitfield = u64;
pub type Handle = *mut c_void;

pub const SUCCESS: Int = 0;
pub const TRUE: Uint = 1;

pub const DEVICE_TYPE_ALL: Bitfield = 0xFFFF_FFFF;
pub const DEVICE_MAX_WORK_GROUP_SIZE: Uint = 0x1004;
pub const DEVICE_MAX_MEM_ALLOC_SIZE: Uint = 0x1010;
pub const DEVICE_NAME: Uint = 0x102B;
pub const DRIVER_VERSION: Uint = 0x102D;
pub const DEVICE_VERSION: Uint = 0x102F;
pub const DEVICE_EXTENSIONS: Uint = 0x1030;
pub const CONTEXT_PLATFORM: isize = 0x1084;
pub const PROGRAM_BINARY_SIZES: Uint = 0x1165;
pub const PROGRAM_BINARIES: Uint = 0x1166;
pub const KERNEL_WORK_GROUP_SIZE: Uint = 0x11B0;

pub const MEM_READ_WRITE: Bitfield = 1 << 0;
pub const MEM_READ_ONLY: Bitfield = 1 << 2;
pub const MEM_USE_HOST_PTR: Bitfield = 1 << 3;
pub const MEM_ALLOC_HOST_PTR: Bitfield = 1 << 4;
pub const MEM_COPY_HOST_PTR: Bitfield = 1 << 5;
pub const MAP_READ: Bitfield = 1 << 0;

pub const MEM_EXT_HOST_PTR_QCOM: Bitfield = 1 << 29;
pub const DEVICE_EXT_MEM_PADDING_IN_BYTES_QCOM: Uint = 0x40A0;
pub const DEVICE_PAGE_SIZE_QCOM: Uint = 0x40A1;
pub const MEM_HOST_IOCOHERENT_QCOM: Uint = 0x40A9;
pub const MEM_ION_HOST_PTR_QCOM: Uint = 0x40A8;

#[repr(C)]
pub struct IonHostPtr {
    pub allocation_type: Uint,
    pub host_cache_policy: Uint,
    pub fd: i32,
    pub host_ptr: *mut c_void,
}

macro_rules! api {
    ($($field:ident = $sym:literal: fn($($a:ty),*) $(-> $r:ty)?;)*) => {
        pub struct Api {
            $(pub $field: unsafe extern "system" fn($($a),*) $(-> $r)?,)*
        }

        impl Api {
            pub fn load(name: &str) -> Option<Api> {
                let lib = open_library(name)?;
                Some(Api {
                    $($field: {
                        let p = symbol(lib, concat!($sym, "\0"))?;
                        unsafe { std::mem::transmute::<*mut c_void, unsafe extern "system" fn($($a),*) $(-> $r)?>(p) }
                    },)*
                })
            }

            #[cfg(test)]
            pub fn zeros() -> Api {
                Api {
                    $($field: {
                        unsafe extern "system" fn call($(_: $a),*) $(-> $r)? {
                            unsafe { std::mem::zeroed() }
                        }
                        call
                    },)*
                }
            }
        }
    };
}

api! {
    get_platform_ids = "clGetPlatformIDs": fn(Uint, *mut Handle, *mut Uint) -> Int;
    get_device_ids = "clGetDeviceIDs": fn(Handle, Bitfield, Uint, *mut Handle, *mut Uint) -> Int;
    get_device_info = "clGetDeviceInfo": fn(Handle, Uint, usize, *mut c_void, *mut usize) -> Int;
    create_context = "clCreateContext": fn(*const isize, Uint, *const Handle, *const c_void, *mut c_void, *mut Int) -> Handle;
    create_command_queue = "clCreateCommandQueue": fn(Handle, Handle, Bitfield, *mut Int) -> Handle;
    create_program_with_source = "clCreateProgramWithSource": fn(Handle, Uint, *const *const c_char, *const usize, *mut Int) -> Handle;
    create_program_with_binary = "clCreateProgramWithBinary":
        fn(Handle, Uint, *const Handle, *const usize, *const *const u8, *mut Int, *mut Int) -> Handle;
    get_program_info = "clGetProgramInfo": fn(Handle, Uint, usize, *mut c_void, *mut usize) -> Int;
    build_program = "clBuildProgram": fn(Handle, Uint, *const Handle, *const c_char, *const c_void, *mut c_void) -> Int;
    create_kernel = "clCreateKernel": fn(Handle, *const c_char, *mut Int) -> Handle;
    get_kernel_work_group_info = "clGetKernelWorkGroupInfo": fn(Handle, Handle, Uint, usize, *mut c_void, *mut usize) -> Int;
    set_kernel_arg = "clSetKernelArg": fn(Handle, Uint, usize, *const c_void) -> Int;
    enqueue_nd_range_kernel = "clEnqueueNDRangeKernel":
        fn(Handle, Handle, Uint, *const usize, *const usize, *const usize, Uint, *const Handle, *mut Handle) -> Int;
    create_buffer = "clCreateBuffer": fn(Handle, Bitfield, usize, *mut c_void, *mut Int) -> Handle;
    enqueue_write_buffer = "clEnqueueWriteBuffer":
        fn(Handle, Handle, Uint, usize, usize, *const c_void, Uint, *const Handle, *mut Handle) -> Int;
    enqueue_map_buffer = "clEnqueueMapBuffer":
        fn(Handle, Handle, Uint, Bitfield, usize, usize, Uint, *const Handle, *mut Handle, *mut Int) -> *mut c_void;
    enqueue_unmap_mem_object = "clEnqueueUnmapMemObject": fn(Handle, Handle, *mut c_void, Uint, *const Handle, *mut Handle) -> Int;
    finish = "clFinish": fn(Handle) -> Int;
    release_mem_object = "clReleaseMemObject": fn(Handle) -> Int;
    release_kernel = "clReleaseKernel": fn(Handle) -> Int;
    release_program = "clReleaseProgram": fn(Handle) -> Int;
}

#[cfg(target_os = "linux")]
mod sys {
    use std::ffi::{c_char, c_int, c_void};
    extern "C" {
        pub fn dlopen(name: *const c_char, flags: c_int) -> *mut c_void;
        pub fn dlsym(lib: *mut c_void, name: *const c_char) -> *mut c_void;
    }
    pub const RTLD_NOW: c_int = 2;
}

#[cfg(target_os = "linux")]
pub const LIBRARIES: &[&str] = &["libOpenCL.so\0", "libOpenCL.so.1\0"];
#[cfg(not(target_os = "linux"))]
pub const LIBRARIES: &[&str] = &[];

#[cfg(target_os = "linux")]
fn open_library(name: &str) -> Option<Handle> {
    let c = CStr::from_bytes_with_nul(name.as_bytes()).ok()?;
    let lib = unsafe { sys::dlopen(c.as_ptr(), sys::RTLD_NOW) };
    (!lib.is_null()).then_some(lib)
}

#[cfg(target_os = "linux")]
fn symbol(lib: Handle, name: &str) -> Option<*mut c_void> {
    let c = CStr::from_bytes_with_nul(name.as_bytes()).ok()?;
    let p = unsafe { sys::dlsym(lib, c.as_ptr()) };
    (!p.is_null()).then_some(p)
}

#[cfg(not(target_os = "linux"))]
fn open_library(_: &str) -> Option<Handle> {
    None
}

#[cfg(not(target_os = "linux"))]
fn symbol(_: Handle, _: &str) -> Option<*mut c_void> {
    None
}

pub fn info_string(f: impl Fn(usize, *mut c_void, *mut usize) -> Int) -> String {
    let mut n = 0usize;
    if f(0, std::ptr::null_mut(), &mut n) != SUCCESS || n == 0 {
        return String::new();
    }
    let mut v = vec![0u8; n];
    if f(n, v.as_mut_ptr() as *mut c_void, std::ptr::null_mut()) != SUCCESS {
        return String::new();
    }
    let end = v.iter().position(|&b| b == 0).unwrap_or(v.len());
    String::from_utf8_lossy(&v[..end]).into_owned()
}

pub fn info_value<T: Copy + Default>(f: impl Fn(usize, *mut c_void, *mut usize) -> Int) -> T {
    let mut v = T::default();
    if f(std::mem::size_of::<T>(), &mut v as *mut T as *mut c_void, std::ptr::null_mut()) != SUCCESS {
        return T::default();
    }
    v
}
