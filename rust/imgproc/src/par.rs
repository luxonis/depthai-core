use std::collections::VecDeque;
use std::ffi::c_void;
use std::ops::Range;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicPtr, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};

use crate::abi::{export, Error};
use crate::plane::PlaneMut;

const ARM_LINUX: bool = cfg!(all(target_arch = "aarch64", target_os = "linux"));
pub const BANDS_PER_THREAD: usize = 8;
const MAX_WORKERS: usize = 15;
const MIDDLE_SLOWNESS: f64 = 2.2;
const MIDDLE_TARGET_NS: f64 = 1_000_000.0;
const HAND_OVER_MIN_NS: f64 = 200_000.0;
const MEM_MAX_THREADS: usize = 4;
const MEM_BYTES_PER_THREAD: usize = 3_000_000;

pub fn threads_for(work_ns: f64) -> usize {
    let p = settings();
    rule(work_ns, work_ns >= HAND_OVER_MIN_NS && p.on_middle_cpu(), p.max_threads, p.mixed)
}

pub fn mem_threads_for(work_ns: f64, bytes: usize) -> usize {
    let p = settings();
    let t = threads_for(work_ns);
    if p.mixed {
        t
    } else {
        t.min((bytes / MEM_BYTES_PER_THREAD).clamp(1, MEM_MAX_THREADS))
    }
}

fn target_ns(max: usize, mixed: bool) -> f64 {
    if mixed {
        2_000_000.0
    } else {
        1_000_000.0 / max.max(4) as f64
    }
}

fn rule(work_ns: f64, middle: bool, max: usize, mixed: bool) -> usize {
    let n = if middle { work_ns * MIDDLE_SLOWNESS / MIDDLE_TARGET_NS } else { work_ns / target_ns(max, mixed) };
    (n.round() as usize).clamp(1, max)
}

pub fn serial(work_ns: f64) -> f64 {
    if settings().mixed {
        work_ns
    } else {
        work_ns * 0.5
    }
}

pub fn rows(n_rows: usize, unit: usize, work_ns: f64, f: impl Fn(Range<usize>) + Sync) {
    rows_with(n_rows, unit, work_ns, threads_for(work_ns), f);
}

pub fn rows_mem(n_rows: usize, unit: usize, work_ns: f64, bytes: usize, f: impl Fn(Range<usize>) + Sync) {
    rows_with(n_rows, unit, work_ns, mem_threads_for(work_ns, bytes), f);
}

fn rows_with(n_rows: usize, unit: usize, work_ns: f64, threads: usize, f: impl Fn(Range<usize>) + Sync) {
    let unit = unit.max(1);
    let units = n_rows.div_ceil(unit);
    let threads = threads.min(units);
    let hand_over = hand_over(work_ns);
    let bands = if threads <= 1 && !hand_over { 1 } else { (threads * BANDS_PER_THREAD).min(units) };
    let band = |i: usize| (i * units / bands) * unit..(((i + 1) * units / bands) * unit).min(n_rows);
    run_call(bands, threads, hand_over, &|i| f(band(i)));
}

fn hand_over(work_ns: f64) -> bool {
    work_ns >= HAND_OVER_MIN_NS && settings().on_slow_cpu()
}

pub fn rows_mut<T: Send + Sync>(dst: &mut PlaneMut<T>, unit: usize, work_ns: f64, f: impl Fn(PlaneMut<T>, Range<usize>) + Sync) {
    let d = &*dst;
    rows(d.height(), unit, work_ns, |r| f(unsafe { d.band(r.clone()) }, r));
}

pub fn rows_mem_mut<T: Send + Sync>(dst: &mut PlaneMut<T>, unit: usize, work_ns: f64, bytes: usize, f: impl Fn(PlaneMut<T>, Range<usize>) + Sync) {
    let d = &*dst;
    rows_mem(d.height(), unit, work_ns, bytes, |r| f(unsafe { d.band(r.clone()) }, r));
}

pub type DaiTask = extern "C" fn(*mut c_void, i32);

export! {
    fn dai_imgproc_parallel_for(count: i32, work_ns: f64, max_threads: i32, task: Option<DaiTask>, context: *mut c_void) {
        let Some(task) = task else { return Err(Error::Null) };
        if count < 0 || max_threads < 0 {
            return Err(Error::Size);
        }
        let context = Context(context);
        let mut threads = threads_for(work_ns);
        if max_threads > 0 {
            threads = threads.min(max_threads as usize);
        }
        run_call(count as usize, threads, hand_over(work_ns), &|i| task(context.get(), i as i32));
        Ok(())
    }
}

struct Context(*mut c_void);
unsafe impl Sync for Context {}
impl Context {
    fn get(&self) -> *mut c_void {
        self.0
    }
}

pub fn run(n: usize, threads: usize, f: &(dyn Fn(usize) + Sync)) {
    run_call(n, threads, false, f);
}

fn run_call(n: usize, threads: usize, hand_over: bool, f: &(dyn Fn(usize) + Sync)) {
    if n == 0 {
        return;
    }
    if !hand_over && (threads <= 1 || n == 1) {
        (0..n).for_each(f);
        return;
    }
    let f: &'static (dyn Fn(usize) + Sync) = unsafe { std::mem::transmute(f) };
    let job = Arc::new(Job {
        f,
        n,
        next: AtomicUsize::new(0),
        done: Mutex::new(0),
        finished: Condvar::new(),
        panicked: AtomicBool::new(false),
        helped: AtomicBool::new(false),
    });
    let pool = pool();
    if hand_over {
        pool.invite(&job, threads.min(n));
        job.work_until_helped();
        drop(job.finished.wait_while(job.done.lock().unwrap(), |done| *done < n));
        pool.withdraw(&job);
    } else {
        pool.invite(&job, (threads - 1).min(n - 1));
        job.work();
        pool.withdraw(&job);
        drop(job.finished.wait_while(job.done.lock().unwrap(), |done| *done < n));
    }
    if job.panicked.load(Ordering::Relaxed) {
        panic!("dai_imgproc: a band panicked");
    }
}

struct Job {
    f: &'static (dyn Fn(usize) + Sync),
    n: usize,
    next: AtomicUsize,
    done: Mutex<usize>,
    finished: Condvar,
    panicked: AtomicBool,
    helped: AtomicBool,
}

impl Job {
    fn work_until_helped(&self) {
        while !self.helped.load(Ordering::Acquire) {
            if !self.band() {
                return;
            }
        }
    }

    fn work(&self) {
        while self.band() {}
    }

    fn band(&self) -> bool {
        let i = self.next.fetch_add(1, Ordering::Relaxed);
        if i >= self.n {
            return false;
        }
        if catch_unwind(AssertUnwindSafe(|| (self.f)(i))).is_err() {
            self.panicked.store(true, Ordering::Relaxed);
        }
        let mut done = self.done.lock().unwrap();
        *done += 1;
        if *done == self.n {
            self.finished.notify_one();
        }
        true
    }
}

struct State {
    queue: VecDeque<Arc<Job>>,
    idle: usize,
    started: usize,
}

struct Pool {
    pid: u32,
    state: Mutex<State>,
    wake: Condvar,
    max_workers: usize,
    max_threads: usize,
    mask: Option<affinity::Mask>,
    capacity: Vec<u32>,
    best: u32,
    mixed: bool,
}

static POOL: AtomicPtr<Pool> = AtomicPtr::new(std::ptr::null_mut());

fn settings() -> &'static Pool {
    unsafe { POOL.load(Ordering::Acquire).as_ref() }.unwrap_or_else(pool)
}

fn pool() -> &'static Pool {
    let pid = std::process::id();
    loop {
        let p = POOL.load(Ordering::Acquire);
        if let Some(pool) = unsafe { p.as_ref() } {
            if pool.pid == pid {
                return pool;
            }
        }
        let mask = affinity::of_process();
        let avail = std::thread::available_parallelism().ok().map(|n| n.get());
        let cpus = match (&mask, avail) {
            (Some(m), Some(a)) => m.count().min(a),
            (Some(m), None) => m.count(),
            (None, Some(a)) => a,
            (None, None) => 1,
        };
        let new = Box::into_raw(Box::new(Pool::new(pid, mask, affinity::capacities(), cpus.saturating_sub(1).min(MAX_WORKERS))));
        if POOL.compare_exchange(p, new, Ordering::AcqRel, Ordering::Acquire).is_err() {
            drop(unsafe { Box::from_raw(new) });
        }
    }
}

impl Pool {
    fn new(pid: u32, mask: Option<affinity::Mask>, capacity: Vec<u32>, max_workers: usize) -> Pool {
        let best = mask.as_ref().map_or(0, |m| (0..capacity.len()).filter(|&c| m.has(c)).map(|c| capacity[c]).max().unwrap_or(0));
        let mask = mask.map(|m| m.without(|c| slow(&capacity, best, c)));
        let max_threads = mask.as_ref().map_or(max_workers + 1, |m| m.count().min(max_workers + 1)).clamp(1, MAX_WORKERS + 1);
        let mixed = capacity.windows(2).any(|c| c[0] != c[1]);
        Pool {
            pid,
            state: Mutex::new(State { queue: VecDeque::new(), idle: 0, started: 0 }),
            wake: Condvar::new(),
            max_workers,
            max_threads,
            mask,
            capacity,
            best,
            mixed,
        }
    }

    fn on_middle_cpu(&self) -> bool {
        affinity::current_cpu().is_some_and(|c| middle(&self.capacity, self.best, c))
    }

    fn on_slow_cpu(&self) -> bool {
        affinity::current_cpu().is_some_and(|c| slow(&self.capacity, self.best, c))
    }

    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn invite(&'static self, job: &Arc<Job>, k: usize) {
        let mut st = self.lock();
        st.queue.extend(std::iter::repeat_n(job, k).cloned());
        let wake = k.min(st.idle);
        let mut spawned = 0;
        while wake + spawned < k && st.started < self.max_workers {
            if spawn_worker(self).is_err() {
                break;
            }
            st.started += 1;
            spawned += 1;
        }
        drop(st);
        for _ in 0..wake {
            self.wake.notify_one();
        }
    }

    fn withdraw(&self, job: &Arc<Job>) {
        self.lock().queue.retain(|j| !Arc::ptr_eq(j, job));
    }

    fn worker(&self) {
        if let Some(m) = &self.mask {
            m.apply_to_this_thread();
        }
        loop {
            let job = {
                let mut st = self.lock();
                loop {
                    if let Some(j) = st.queue.pop_front() {
                        break j;
                    }
                    st.idle += 1;
                    st = self.wake.wait(st).unwrap_or_else(|e| e.into_inner());
                    st.idle -= 1;
                }
            };
            job.helped.store(true, Ordering::Release);
            job.work();
        }
    }
}

fn slow(capacity: &[u32], best: u32, cpu: usize) -> bool {
    capacity.get(cpu).is_some_and(|&c| c > 0 && c * 2 < best)
}

fn middle(capacity: &[u32], best: u32, cpu: usize) -> bool {
    capacity.get(cpu).is_some_and(|&c| c > 0 && c < best && c * 2 >= best)
}

#[cfg(test)]
static FAIL_SPAWN: AtomicBool = AtomicBool::new(false);

fn spawn_worker(pool: &'static Pool) -> std::io::Result<()> {
    #[cfg(test)]
    if FAIL_SPAWN.load(Ordering::Relaxed) {
        return Err(std::io::Error::other("refused by the test"));
    }
    std::thread::Builder::new().name("dai-imgproc".into()).spawn(move || pool.worker()).map(|_| ())
}

#[cfg(target_os = "linux")]
mod affinity {
    const WORDS: usize = 16;

    pub struct Mask([u64; WORDS]);

    extern "C" {
        fn sched_getaffinity(pid: i32, size: usize, mask: *mut u64) -> i32;
        fn sched_setaffinity(pid: i32, size: usize, mask: *const u64) -> i32;
        fn sched_getcpu() -> i32;
    }

    pub fn capacities() -> Vec<u32> {
        let dir = |c: usize| format!("/sys/devices/system/cpu/cpu{c}");
        (0..WORDS * 64)
            .take_while(|&c| super::ARM_LINUX && std::path::Path::new(&dir(c)).is_dir())
            .map(|c| std::fs::read_to_string(dir(c) + "/cpu_capacity").ok().and_then(|s| s.trim().parse().ok()).unwrap_or(0))
            .collect()
    }

    pub fn current_cpu() -> Option<usize> {
        usize::try_from(unsafe { sched_getcpu() }).ok()
    }

    pub fn of_process() -> Option<Mask> {
        let mut m = Mask([0; WORDS]);
        let ok = unsafe { sched_getaffinity(std::process::id() as i32, WORDS * 8, m.0.as_mut_ptr()) } == 0;
        ok.then_some(m)
    }

    impl Mask {
        pub fn count(&self) -> usize {
            self.0.iter().map(|w| w.count_ones() as usize).sum()
        }
        #[cfg(test)]
        pub fn of_cpus(cpus: &[usize]) -> Mask {
            let mut m = Mask([0; WORDS]);
            cpus.iter().for_each(|&c| m.0[c / 64] |= 1 << (c % 64));
            m
        }
        pub fn has(&self, cpu: usize) -> bool {
            self.0[cpu / 64] >> (cpu % 64) & 1 == 1
        }
        pub fn without(mut self, drop: impl Fn(usize) -> bool) -> Mask {
            (0..WORDS * 64).filter(|&c| drop(c)).for_each(|c| self.0[c / 64] &= !(1 << (c % 64)));
            self
        }
        pub fn apply_to_this_thread(&self) {
            unsafe { sched_setaffinity(0, WORDS * 8, self.0.as_ptr()) };
        }
    }
}

#[cfg(not(target_os = "linux"))]
mod affinity {
    pub struct Mask;
    pub fn of_process() -> Option<Mask> {
        None
    }
    pub fn capacities() -> Vec<u32> {
        Vec::new()
    }
    pub fn current_cpu() -> Option<usize> {
        None
    }
    impl Mask {
        pub fn count(&self) -> usize {
            1
        }
        pub fn has(&self, _cpu: usize) -> bool {
            true
        }
        pub fn without(self, _drop: impl Fn(usize) -> bool) -> Mask {
            self
        }
        pub fn apply_to_this_thread(&self) {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU32;
    use std::time::{Duration, Instant};

    fn check_once(n: usize, threads: usize) {
        check(n, threads, false);
    }

    fn check(n: usize, threads: usize, hand_over: bool) -> usize {
        let hits: Vec<AtomicU32> = (0..n).map(|_| AtomicU32::new(0)).collect();
        let me = std::thread::current().id();
        let mine = AtomicUsize::new(0);
        run_call(n, threads, hand_over, &|i| {
            hits[i].fetch_add(1, Ordering::Relaxed);
            if std::thread::current().id() == me {
                mine.fetch_add(1, Ordering::Relaxed);
            }
        });
        assert!(hits.iter().all(|h| h.load(Ordering::Relaxed) == 1), "a band ran not exactly once");
        mine.into_inner()
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn fast_and_slow_cpus() {
        let caps = vec![280, 280, 280, 855, 855, 1024];
        let all = Pool::new(1, Some(affinity::Mask::of_cpus(&[0, 1, 2, 3, 4, 5])), caps.clone(), 5);
        assert_eq!((all.best, all.max_threads, all.mixed), (1024, 3, true));
        assert_eq!((0..6).map(|c| middle(&all.capacity, all.best, c)).collect::<Vec<_>>(), [false, false, false, true, true, false]);
        assert_eq!((0..6).map(|c| slow(&all.capacity, all.best, c)).collect::<Vec<_>>(), [true, true, true, false, false, false]);
        assert_eq!((0..8).filter(|&c| all.mask.as_ref().unwrap().has(c)).collect::<Vec<_>>(), [3, 4, 5]);
        let low = Pool::new(1, Some(affinity::Mask::of_cpus(&[0, 1, 2, 3, 4])), caps.clone(), 4);
        assert_eq!((low.best, low.max_threads), (855, 2));
        assert_eq!((0..8).filter(|&c| low.mask.as_ref().unwrap().has(c)).collect::<Vec<_>>(), [3, 4]);
        let small = Pool::new(1, Some(affinity::Mask::of_cpus(&[0, 2])), caps.clone(), 1);
        assert!(!slow(&small.capacity, small.best, 0) && !slow(&small.capacity, small.best, 5));
        assert_eq!((0..8).filter(|&c| small.mask.as_ref().unwrap().has(c)).collect::<Vec<_>>(), [0, 2]);
        for p in [Pool::new(1, Some(affinity::Mask::of_cpus(&[0, 1])), Vec::new(), 1), Pool::new(1, Some(affinity::Mask::of_cpus(&[0, 1])), vec![1024; 2], 1)] {
            assert!(!slow(&p.capacity, p.best, 0) && !p.on_slow_cpu() && !p.on_middle_cpu() && !p.mixed);
            assert_eq!(p.mask.as_ref().unwrap().count(), 2);
        }
        let quota = Pool::new(1, Some(affinity::Mask::of_cpus(&(0..16).collect::<Vec<_>>())), Vec::new(), 1);
        assert_eq!((quota.max_workers, quota.max_threads), (1, 2));
    }

    #[test]
    fn handed_over_calls() {
        let (t, mut k, mut helped) = (Instant::now(), 0, 0);
        while k < 100 || (helped == 0 && t.elapsed() < Duration::from_secs(20)) {
            let n = 8 + k % 24;
            let hits: Vec<AtomicU32> = (0..n).map(|_| AtomicU32::new(0)).collect();
            let (me, mine) = (std::thread::current().id(), AtomicUsize::new(0));
            run_call(n, 1 + k % 4, true, &|i| {
                hits[i].fetch_add(1, Ordering::Relaxed);
                mine.fetch_add((std::thread::current().id() == me) as usize, Ordering::Relaxed);
                let t = Instant::now();
                while t.elapsed() < Duration::from_micros(50) {}
            });
            assert!(hits.iter().all(|h| h.load(Ordering::Relaxed) == 1), "a band ran not exactly once");
            helped += (mine.into_inner() < n) as usize;
            k += 1;
        }
        assert!(helped > 0, "no worker took a band of a handed-over call");
        let total = AtomicU32::new(0);
        run_call(8, 2, true, &|_| {
            run_call(8, 2, true, &|_| {
                total.fetch_add(1, Ordering::Relaxed);
            });
        });
        assert_eq!(total.load(Ordering::Relaxed), 64);
        let ran = AtomicU32::new(0);
        let r = catch_unwind(AssertUnwindSafe(|| {
            run_call(16, 1, true, &|i| {
                ran.fetch_add(1, Ordering::Relaxed);
                assert!(i != 7, "planted panic in band 7");
            })
        }));
        assert!(r.is_err());
        assert_eq!(ran.load(Ordering::Relaxed), 16);
        if pool().max_threads >= 4 {
            let mut max_workers_seen = 0usize;
            for _ in 0..8 {
                let ids = Mutex::new(std::collections::HashSet::new());
                let me = std::thread::current().id();
                run_call(64, 4, true, &|_| {
                    let id = std::thread::current().id();
                    if id != me {
                        ids.lock().unwrap().insert(id);
                    }
                    let t = Instant::now();
                    while t.elapsed() < Duration::from_micros(150) {}
                });
                max_workers_seen = max_workers_seen.max(ids.lock().unwrap().len());
            }
            assert!(max_workers_seen >= 2, "hand-over call only used {max_workers_seen} worker(s)");
        }
    }

    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            self.0 >> 33
        }
    }

    #[test]
    fn bands_cover_rows_in_units() {
        for (h, unit) in [(1080, 2), (7, 2), (1, 1), (100, 8), (2, 2)] {
            let seen: Vec<AtomicU32> = (0..h).map(|_| AtomicU32::new(0)).collect();
            rows(h, unit, 1e9, |r| {
                assert!(r.start % unit == 0 && !r.is_empty());
                r.for_each(|y| {
                    seen[y].fetch_add(1, Ordering::Relaxed);
                });
            });
            assert!(seen.iter().all(|s| s.load(Ordering::Relaxed) == 1));
        }
    }

    #[test]
    fn rule() {
        assert_eq!(super::rule(25_000.0, false, 16, false), 1);
        assert_eq!([4, 16].map(|max| super::rule(1_000_000.0, false, max, false)), [4, 16]);
        assert_eq!([1.0, 4.0].map(|ms| super::rule(ms * 1_000_000.0, false, 5, true)), [1, 2]);
        assert_eq!(super::rule(1e12, false, 5, true), 5);
        assert_eq!(super::rule(MIDDLE_TARGET_NS * 0.4 / MIDDLE_SLOWNESS, true, 5, true), 1);
        assert_eq!(super::rule(MIDDLE_TARGET_NS * 3.0 / MIDDLE_SLOWNESS, true, 5, true), 3);
        assert_eq!(super::rule(1e12, true, 3, true), 3);
        assert!((1..=pool().max_threads).contains(&threads_for(1e12)));
        assert_eq!(mem_threads_for(1e12, 1_000_000), 1);
        assert!(mem_threads_for(1e12, 9_331_200) <= 3);
        assert!(mem_threads_for(1e12, 40_000_000) <= MEM_MAX_THREADS);
    }

    #[test]
    fn nested_calls() {
        let total = AtomicU32::new(0);
        run(8, 4, &|_| {
            run(8, 4, &|_| {
                total.fetch_add(1, Ordering::Relaxed);
            });
        });
        assert_eq!(total.load(Ordering::Relaxed), 64);
    }

    #[test]
    fn sixteen_callers_at_once() {
        std::thread::scope(|s| {
            for t in 0..16 {
                s.spawn(move || {
                    for k in 0..200 {
                        check_once(1 + (t * 7 + k) % 33, 4);
                    }
                });
            }
        });
    }

    #[test]
    fn panic_in_a_band() {
        let ran = AtomicU32::new(0);
        let r = catch_unwind(AssertUnwindSafe(|| {
            run(16, 4, &|i| {
                ran.fetch_add(1, Ordering::Relaxed);
                if i == 5 {
                    panic!("planted panic in band 5");
                }
            })
        }));
        assert!(r.is_err());
        assert_eq!(ran.load(Ordering::Relaxed), 16, "all other bands still ran before the call returned");
        check_once(16, 4);
    }

    #[test]
    fn random_calls() {
        let mut g = Rng(42);
        for _ in 0..10_000 {
            let n = (g.next() % 40) as usize;
            let t = 1 + (g.next() % 5) as usize;
            check_once(n, t);
        }
    }

    #[cfg(unix)]
    extern "C" {
        fn fork() -> i32;
        fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
        fn _exit(code: i32) -> !;
        fn alarm(seconds: u32) -> u32;
    }

    #[cfg(unix)]
    #[test]
    fn call_in_a_fork_child() {
        check_once(64, 4);
        let pid = unsafe { fork() };
        if pid == 0 {
            unsafe { alarm(10) };
            let ok = catch_unwind(|| {
                check_once(64, 4);
                check(64, 2, true);
                check_once(64, 4);
            })
            .is_ok();
            unsafe { _exit(if ok { 0 } else { 1 }) };
        }
        assert!(pid > 0);
        let mut status = 0;
        assert_eq!(unsafe { waitpid(pid, &mut status, 0) }, pid);
        assert_eq!(status, 0, "child failed or hung (status {status:#x})");
    }

    #[test]
    fn thread_start_refused() {
        let pool = Box::leak(Box::new(Pool::new(std::process::id(), None, Vec::new(), 8)));
        FAIL_SPAWN.store(true, Ordering::Relaxed);
        let saved = POOL.swap(pool, Ordering::AcqRel);
        check_once(64, 4);
        check_once(3, 4);
        assert_eq!(check(16, 2, true), 16, "with no worker the handing-over caller runs every band");
        assert_eq!(pool.lock().started, 0);
        POOL.store(saved, Ordering::Release);
        FAIL_SPAWN.store(false, Ordering::Relaxed);
    }
}
