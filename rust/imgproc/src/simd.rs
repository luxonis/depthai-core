use std::sync::atomic::{AtomicU8, Ordering};

pub const BASE: u8 = 0;
#[cfg_attr(not(target_arch = "x86_64"), allow(dead_code))]
pub const AVX2: u8 = 1;
pub const AVX512: u8 = 2;

static CAP: AtomicU8 = AtomicU8::new(AVX512);
static DETECTED: AtomicU8 = AtomicU8::new(UNKNOWN);
const UNKNOWN: u8 = u8::MAX;

#[inline(always)]
pub fn level() -> u8 {
    let mut d = DETECTED.load(Ordering::Relaxed);
    if d == UNKNOWN {
        d = detect();
    }
    d.min(CAP.load(Ordering::Relaxed))
}

pub fn set_cap(cap: u8) {
    CAP.store(cap, Ordering::Relaxed);
}

#[cold]
#[inline(never)]
fn detect() -> u8 {
    let d = detected();
    DETECTED.store(d, Ordering::Relaxed);
    d
}

#[cfg(target_arch = "x86_64")]
fn detected() -> u8 {
    use std::arch::is_x86_feature_detected as has;
    let avx2 = has!("avx2") && has!("bmi1") && has!("bmi2") && has!("f16c") && has!("popcnt") && has!("lzcnt");
    if avx2 && has!("avx512f") && has!("avx512bw") && has!("avx512vl") && has!("avx512dq") {
        AVX512
    } else if avx2 {
        AVX2
    } else {
        BASE
    }
}

#[cfg(not(target_arch = "x86_64"))]
fn detected() -> u8 {
    BASE
}

// Helpers called inside the closure must be #[inline(always)], otherwise they stay compiled at baseline SSE2.
#[inline(always)]
pub fn dispatch<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(target_arch = "x86_64")]
    {
        match level() {
            BASE => f(),
            _ => unsafe { x86::avx2(f) },
        }
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        f()
    }
}

#[cfg(target_arch = "x86_64")]
#[inline(always)]
pub unsafe fn avx2<R>(f: impl FnOnce() -> R) -> R {
    unsafe { x86::avx2(f) }
}

#[cfg(target_arch = "x86_64")]
#[inline(always)]
pub unsafe fn avx512<R>(f: impl FnOnce() -> R) -> R {
    unsafe { x86::avx512(f) }
}

#[inline(always)]
pub fn dispatch_avx512<R>(f: impl FnOnce() -> R) -> R {
    #[cfg(target_arch = "x86_64")]
    {
        match level() {
            AVX512 => unsafe { x86::avx512(f) },
            AVX2 => unsafe { x86::avx2(f) },
            _ => f(),
        }
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        f()
    }
}

#[inline(always)]
pub fn array<T, const N: usize>(mut f: impl FnMut(usize) -> T) -> [T; N] {
    let mut out = [const { std::mem::MaybeUninit::<T>::uninit() }; N];
    for (i, o) in out.iter_mut().enumerate() {
        o.write(f(i));
    }
    unsafe { (out.as_ptr() as *const [T; N]).read() }
}

#[cfg(target_arch = "x86_64")]
mod x86 {
    #[inline(never)]
    #[target_feature(enable = "avx2,bmi1,bmi2,f16c,popcnt,lzcnt")]
    pub unsafe fn avx2<R>(f: impl FnOnce() -> R) -> R {
        f()
    }

    #[inline(never)]
    #[target_feature(enable = "avx512f,avx512bw,avx512vl,avx512dq,avx2,bmi1,bmi2,f16c,popcnt,lzcnt")]
    pub unsafe fn avx512<R>(f: impl FnOnce() -> R) -> R {
        f()
    }
}

#[cfg(test)]
pub static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[cfg(test)]
mod tests {
    #[test]
    fn cap_limits_level() {
        let _g = super::TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let l = super::level();
        super::set_cap(super::BASE);
        assert_eq!(super::level(), super::BASE);
        assert_eq!(
            super::dispatch(
                #[inline(always)]
                || 7
            ),
            7
        );
        super::set_cap(super::AVX512);
        assert_eq!(super::level(), l);
    }
}
