//! Persistent worker pool for the per-step parallel work of the gas solver (architecture §14).
//!
//! A step lasts about 20 µs in real time, far too short for task-spawning pools: the workers are
//! started once and wait for work by spinning on an atomic epoch counter (with a CPU pause hint),
//! falling back to `park` after [`SPIN_BEFORE_PARK`] without work (rests of the real-time loop, pause,
//! slow motion) so that an idle engine does not keep cores busy. [`StepPool::run`] executes a closure
//! on every worker and on the calling thread
//! and returns when all have finished: the job may therefore borrow from the caller's stack.
//!
//! The work split is fixed (each participant has its own share), so results are bit-for-bit
//! identical to a serial run.

use crate::threads::Priority;
use std::cell::UnsafeCell;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread::{JoinHandle, Thread};

/// Time a worker spins without work before it parks. It covers the gaps inside a step and between
/// steps (microseconds) and a checkpoint clone of the four-cylinder engine (about 210 µs, Ryzen 5
/// 5600X), but not the rests of the real-time loop (several ms once the audio ring is full), so
/// that idle workers give their cores back to the interface. It used to be 200 000 iterations of the
/// pause hint, 2.8 ms on that CPU: longer than the 1 ms naps of the real-time loop of the time, so
/// the workers never parked.
const SPIN_BEFORE_PARK: std::time::Duration = std::time::Duration::from_micros(300);

/// Spin iterations between two clock reads (a clock read costs about 57 ns, 256 pause hints about
/// 3.6 µs).
const SPINS_PER_CLOCK_READ: u32 = 256;

type Job = *const (dyn Fn(usize) + Sync);

/// A value alone on its cache lines (two, for the adjacent-line prefetcher): a write to it does not slow down
/// the threads reading its neighbours.
#[repr(align(128))]
struct Alone<T>(T);

struct Shared {
    /// Read by the waiting workers: written once per run.
    epoch: Alone<AtomicU64>,
    /// Written by every worker at the end of a run.
    remaining: Alone<AtomicUsize>,
    quit: AtomicBool,
    panicked: AtomicBool,
    sleeping: Vec<AtomicBool>,
    job: UnsafeCell<Option<Job>>,
    /// Run in which each item was last claimed (see [`StepPool::run_homed`]).
    claims: Vec<Alone<AtomicU64>>,
}

/// Most items of [`StepPool::run_homed`]; longer lists are claimed in order from a counter.
const MAX_HOMED: usize = 256;

// SAFETY: `job` is written only by the owner thread while no worker reads it (between epochs: all
// workers have decremented `remaining` and are waiting for the next epoch), and read by workers only
// after observing the new epoch (Acquire), which happens-after the write (Release).
unsafe impl Sync for Shared {}
unsafe impl Send for Shared {}

/// A pool of `n` worker threads plus the calling thread (participant 0).
pub struct StepPool {
    shared: Arc<Shared>,
    threads: Vec<Thread>,
    handles: Vec<JoinHandle<()>>,
}

impl StepPool {
    /// Starts `workers` threads (the calling thread is an extra participant), at the priority of the calling
    /// thread.
    pub fn new(workers: usize) -> Self {
        let shared = Arc::new(Shared {
            epoch: Alone(AtomicU64::new(0)),
            remaining: Alone(AtomicUsize::new(0)),
            quit: AtomicBool::new(false),
            panicked: AtomicBool::new(false),
            sleeping: (0..workers).map(|_| AtomicBool::new(false)).collect(),
            job: UnsafeCell::new(None),
            claims: (0..MAX_HOMED).map(|_| Alone(AtomicU64::new(0))).collect(),
        });
        let priority = Priority::current();
        let mut handles = Vec::with_capacity(workers);
        for w in 0..workers {
            let sh = shared.clone();
            handles.push(
                std::thread::Builder::new()
                    .name(format!("gas-worker-{}", w + 1))
                    .spawn(move || {
                        priority.apply();
                        worker(sh, w)
                    })
                    .expect("spawn gas worker"),
            );
        }
        let threads = handles.iter().map(|h| h.thread().clone()).collect();
        StepPool { shared, threads, handles }
    }

    /// Number of participants (workers + calling thread).
    pub fn participants(&self) -> usize {
        self.threads.len() + 1
    }

    /// Runs `job(i)` for every participant `i` (0 on the calling thread, 1.. on the workers) and
    /// waits for all of them.
    ///
    /// # Panics
    /// Panics if the job panicked on a worker.
    pub fn run(&self, job: &(dyn Fn(usize) + Sync)) {
        let sh = &*self.shared;
        let n = self.threads.len();
        // SAFETY: lifetime erasure; `run` does not return before every worker has finished with the
        // job (`remaining` reaches 0), so the reference outlives all uses.
        let erased: Job = unsafe { std::mem::transmute::<&(dyn Fn(usize) + Sync), Job>(job) };
        // SAFETY: no worker reads `job` now (previous epoch complete, see `Shared`).
        unsafe { *sh.job.get() = Some(erased) };
        sh.remaining.0.store(n, Ordering::Relaxed);
        sh.epoch.0.fetch_add(1, Ordering::SeqCst);
        for (w, t) in self.threads.iter().enumerate() {
            if sh.sleeping[w].load(Ordering::SeqCst) {
                t.unpark();
            }
        }
        job(0);
        while sh.remaining.0.load(Ordering::Acquire) != 0 {
            std::hint::spin_loop();
        }
        if sh.panicked.load(Ordering::Relaxed) {
            panic!("a gas worker thread panicked");
        }
    }

    /// Runs `f(i)` for every `i` in `0..n`, item `i` preferably on participant `home(i)`: each participant
    /// goes through its own items, then takes those that nobody has started.
    ///
    /// The same item staying on the same core from step to step finds its data in that core's cache; the
    /// second round keeps a run short when a participant is held up by another program. Items must be
    /// independent.
    pub fn run_homed(&self, n: usize, home: &(dyn Fn(usize) -> usize + Sync), f: &(dyn Fn(usize) + Sync)) {
        if n > MAX_HOMED {
            let next = AtomicUsize::new(0);
            return self.run(&|_| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= n {
                    break;
                }
                f(i);
            });
        }
        // Number of this run (`run` increments the epoch before any participant starts).
        let tag = self.shared.epoch.0.load(Ordering::Relaxed) + 1;
        let claims = &self.shared.claims;
        self.run(&|me| {
            let free = |i: usize| claims[i].0.load(Ordering::Relaxed) != tag && claims[i].0.swap(tag, Ordering::AcqRel) != tag;
            for i in (0..n).filter(|&i| home(i) == me) {
                if free(i) {
                    f(i);
                }
            }
            for i in 0..n {
                if home(i) != me && free(i) {
                    f(i);
                }
            }
        });
    }
}

fn worker(sh: Arc<Shared>, w: usize) {
    let mut seen = 0u64;
    loop {
        // Wait for a new epoch.
        let mut spins = 0u32;
        let mut since = std::time::Instant::now();
        loop {
            if sh.quit.load(Ordering::Relaxed) {
                return;
            }
            let e = sh.epoch.0.load(Ordering::Acquire);
            if e != seen {
                seen = e;
                break;
            }
            spins += 1;
            if spins % SPINS_PER_CLOCK_READ != 0 || since.elapsed() < SPIN_BEFORE_PARK {
                std::hint::spin_loop();
            } else {
                sh.sleeping[w].store(true, Ordering::SeqCst);
                if sh.epoch.0.load(Ordering::SeqCst) == seen && !sh.quit.load(Ordering::SeqCst) {
                    std::thread::park();
                }
                sh.sleeping[w].store(false, Ordering::SeqCst);
                spins = 0;
                since = std::time::Instant::now();
            }
        }
        // SAFETY: published before the epoch increment we just observed with Acquire.
        let job = unsafe { (*sh.job.get()).expect("job set") };
        // SAFETY: the caller of `run` keeps the job alive until `remaining` reaches 0.
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe { (*job)(w + 1) }));
        if r.is_err() {
            sh.panicked.store(true, Ordering::Relaxed);
        }
        sh.remaining.0.fetch_sub(1, Ordering::Release);
    }
}

impl Drop for StepPool {
    fn drop(&mut self) {
        self.shared.quit.store(true, Ordering::SeqCst);
        for t in &self.threads {
            t.unpark();
        }
        for h in self.handles.drain(..) {
            let _ = h.join();
        }
    }
}

/// Raw pointer to the start of a buffer whose elements are written by different participants of
/// one [`StepPool::run`] (each element by one participant only). Copy it into the job closure and
/// call [`SharedMut::get`] (a method, so the closure captures the `Sync` wrapper, not the pointer).
pub struct SharedMut<T>(*mut T);

impl<T> Clone for SharedMut<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T> Copy for SharedMut<T> {}

impl<T> SharedMut<T> {
    /// Wraps the buffer `v`.
    pub fn new(v: &mut [T]) -> Self {
        SharedMut(v.as_mut_ptr())
    }

    /// Element `i`.
    ///
    /// # Safety
    /// `i` is in bounds, the buffer outlives the use, and no other participant accesses element `i`
    /// during the same run.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn get(&self, i: usize) -> &mut T {
        unsafe { &mut *self.0.add(i) }
    }
}

// SAFETY: see `get`: disjoint elements per participant.
unsafe impl<T: Send> Send for SharedMut<T> {}
unsafe impl<T: Send> Sync for SharedMut<T> {}

/// Splits items of the given costs over `parts` participants (longest-processing-time greedy),
/// returning the item indices of each participant.
pub fn balance(costs: &[usize], parts: usize) -> Vec<Vec<usize>> {
    let mut order: Vec<usize> = (0..costs.len()).collect();
    order.sort_by(|&a, &b| costs[b].cmp(&costs[a]).then(a.cmp(&b)));
    let mut load = vec![0usize; parts.max(1)];
    let mut out = vec![Vec::new(); parts.max(1)];
    for i in order {
        let k = (0..load.len()).min_by_key(|&k| (load[k], k)).expect("at least one part");
        load[k] += costs[i];
        out[k].push(i);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;

    #[test]
    fn every_participant_runs_once_per_call() {
        let pool = StepPool::new(3);
        let hits: Vec<AtomicU64> = (0..4).map(|_| AtomicU64::new(0)).collect();
        for _ in 0..1000 {
            pool.run(&|i| {
                hits[i].fetch_add(1, Ordering::Relaxed);
            });
        }
        for h in &hits {
            assert_eq!(h.load(Ordering::Relaxed), 1000);
        }
    }

    #[test]
    fn homed_items_run_exactly_once() {
        let pool = StepPool::new(3);
        for n in [1usize, 5, 40, MAX_HOMED + 10] {
            let hits: Vec<AtomicU64> = (0..n).map(|_| AtomicU64::new(0)).collect();
            for k in 0..500 {
                // Unbalanced on purpose: the others have to take items of participant 1.
                pool.run_homed(n, &|i| if i % 7 == 0 { 0 } else { 1 + (k % 2) }, &|i| {
                    hits[i].fetch_add(1, Ordering::Relaxed);
                });
            }
            assert!(hits.iter().all(|h| h.load(Ordering::Relaxed) == 500), "{n} items");
        }
    }

    #[test]
    fn workers_wake_up_after_parking() {
        let pool = StepPool::new(2);
        let n = AtomicU64::new(0);
        pool.run(&|_| {
            n.fetch_add(1, Ordering::Relaxed);
        });
        std::thread::sleep(std::time::Duration::from_millis(50));
        pool.run(&|_| {
            n.fetch_add(1, Ordering::Relaxed);
        });
        assert_eq!(n.load(Ordering::Relaxed), 6);
    }

    #[test]
    fn balance_is_greedy_and_complete() {
        let parts = balance(&[10, 1, 7, 3, 3], 2);
        let mut all: Vec<usize> = parts.concat();
        all.sort();
        assert_eq!(all, vec![0, 1, 2, 3, 4]);
        let load: Vec<usize> = parts.iter().map(|p| p.iter().map(|&i| [10, 1, 7, 3, 3][i]).sum()).collect();
        assert!(load.iter().max().unwrap() - load.iter().min().unwrap() <= 2, "{load:?}");
    }
}
