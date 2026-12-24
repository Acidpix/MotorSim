//! Persistent worker pool for the per-step parallel work of the gas solver (architecture §14).
//!
//! A step lasts about 20 µs in real time, far too short for task-spawning pools: the workers are
//! started once and wait for work by spinning on an atomic epoch counter (with a CPU pause hint),
//! falling back to `park` after [`SPIN_BEFORE_PARK`] without work (rests of the real-time loop, pause,
//! slow motion) so that an idle engine does not keep cores busy. [`StepPool::run`] executes a closure
//! on every worker and on the calling thread
//! and returns when all have finished: the job may therefore borrow from the caller's stack.
//!
//! [`StepPool::run_stages`] runs a whole step in one go: items grouped in stages that wait for each other,
//! shared out by a [`Schedule`]. Items of a stage are independent and what joins them runs once, in a fixed
//! order, so results are bit-for-bit identical to a serial run.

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
pub(crate) struct Alone<T>(pub(crate) T);

struct Shared {
    /// Read by the waiting workers: written once per run.
    epoch: Alone<AtomicU64>,
    /// Written by every worker at the end of a run.
    remaining: Alone<AtomicUsize>,
    quit: AtomicBool,
    panicked: AtomicBool,
    sleeping: Vec<AtomicBool>,
    job: UnsafeCell<Option<Job>>,
    stages: [StageState; MAX_STAGES],
}

/// Most stages of a [`Schedule`].
pub const MAX_STAGES: usize = 6;

/// Progress of one stage in the current run. The values carry the number of the run, so that nothing has to
/// be cleared between two runs.
struct StageState {
    /// Items left, counted down by batches.
    left: Alone<AtomicUsize>,
    /// Number of the last run in which the stage was finished.
    finished: Alone<AtomicU64>,
    /// Per participant: items of its queue already taken, below the run number (see [`StageState::take`]).
    taken: Vec<Alone<AtomicU64>>,
}

impl StageState {
    fn new(participants: usize) -> Self {
        StageState {
            left: Alone(AtomicUsize::new(0)),
            finished: Alone(AtomicU64::new(0)),
            taken: (0..participants).map(|_| Alone(AtomicU64::new(0))).collect(),
        }
    }

    /// Takes the next item of the queue of participant `of`, `len` items long, in run `run`.
    fn take(&self, of: usize, len: usize, run: u64) -> Option<usize> {
        const COUNT: u32 = 16;
        let cell = &self.taken[of].0;
        let mut seen = cell.load(Ordering::Relaxed);
        loop {
            let next = if seen >> COUNT == run { seen & ((1 << COUNT) - 1) } else { 0 };
            if next as usize >= len {
                return None;
            }
            // The items themselves are published by the end of the stages before (Acquire in `ready`).
            match cell.compare_exchange_weak(seen, (run << COUNT) | (next + 1), Ordering::Relaxed, Ordering::Relaxed) {
                Ok(_) => return Some(next as usize),
                Err(now) => seen = now,
            }
        }
    }
}

/// Shares the items of the stages of a step out between the participants.
///
/// A participant goes through its own queues, stage by stage as they become ready, and takes items of the
/// others when it has nothing left to do: the same item staying on the same core from step to step finds its
/// data in that core's cache, and a participant held up by another program does not hold up the step.
#[derive(Debug, Clone, Default)]
pub struct Schedule {
    /// `queues[stage][participant]`: items, in the order in which they are taken.
    queues: Vec<Vec<Vec<usize>>>,
}

impl Schedule {
    /// `home[stage][item]`: preferred participant (below `participants`) of each item.
    pub fn new(home: &[Vec<usize>], participants: usize) -> Self {
        assert!(home.len() <= MAX_STAGES, "too many stages");
        let queues = home
            .iter()
            .map(|h| {
                let mut q = vec![Vec::new(); participants];
                h.iter().enumerate().for_each(|(i, &p)| q[p].push(i));
                q
            })
            .collect();
        Schedule { queues }
    }

    fn items(&self, stage: usize) -> usize {
        self.queues[stage].iter().map(Vec::len).sum()
    }
}

/// One stage of a run (see [`StepPool::run_stages`]).
pub struct Stage<'a> {
    /// Earlier stages to finish before this one starts (bit `s` for stage `s`).
    pub after: u32,
    /// Work of one item; the items of a stage are independent.
    pub item: &'a (dyn Fn(usize) + Sync),
    /// Run once after the last item, before the stages that depend on this one.
    pub end: &'a (dyn Fn() + Sync),
}

/// Runs the stages on the calling thread, in order.
pub fn run_stages_serial(schedule: &Schedule, stages: &[Stage]) {
    for (s, stage) in stages.iter().enumerate() {
        (0..schedule.items(s)).for_each(stage.item);
        (stage.end)();
    }
}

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
            stages: std::array::from_fn(|_| StageState::new(workers + 1)),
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
        // The workers may be using the caller's stack: a panic here waits for them.
        let mine = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| job(0)));
        if mine.is_err() {
            sh.panicked.store(true, Ordering::Relaxed);
        }
        while sh.remaining.0.load(Ordering::Acquire) != 0 {
            std::hint::spin_loop();
        }
        if let Err(e) = mine {
            std::panic::resume_unwind(e);
        }
        if sh.panicked.load(Ordering::Relaxed) {
            panic!("a gas worker thread panicked");
        }
    }

    /// Runs `f(i)` for every `i` in `0..n`, taken in order by whoever is free. Items must be independent.
    pub fn run_items(&self, n: usize, f: &(dyn Fn(usize) + Sync)) {
        let next = AtomicUsize::new(0);
        self.run(&|_| loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            if i >= n {
                break;
            }
            f(i);
        });
    }

    /// Runs `stages` (each after the ones it depends on, which come before it), their items shared out by
    /// `schedule`, made for the participants of this pool.
    ///
    /// The participants are started once for all the stages, and a stage does not wait for the slowest
    /// participant of an unrelated one.
    pub fn run_stages(&self, schedule: &Schedule, stages: &[Stage]) {
        let n = stages.len();
        assert!(n == schedule.queues.len() && schedule.queues.iter().all(|q| q.len() == self.participants()));
        // Number of this run (`run` increments the epoch before any participant starts).
        let run = self.shared.epoch.0.load(Ordering::Relaxed) + 1;
        let state = &self.shared.stages;
        for (s, st) in state.iter().enumerate().take(n) {
            // A stage without items still has an end to run: counted as one item, see below.
            st.left.0.store(schedule.items(s).max(1), Ordering::Relaxed);
        }
        self.run(&|me| {
            let all = self.participants();
            // Stages seen finished, and stages whose queues are all empty.
            let (mut finished, mut empty) = (0u32, 0u32);
            let end = |s: usize, done: usize| {
                if state[s].left.0.fetch_sub(done, Ordering::AcqRel) == done {
                    (stages[s].end)();
                    state[s].finished.0.store(run, Ordering::Release);
                }
            };
            'next: while empty != (1 << n) - 1 {
                let mut ready = 0u32;
                for (s, stage) in stages.iter().enumerate() {
                    if finished & (1 << s) == 0 && state[s].finished.0.load(Ordering::Acquire) == run {
                        finished |= 1 << s;
                    }
                    if empty & (1 << s) == 0 && stage.after & !finished == 0 {
                        ready |= 1 << s;
                    }
                }
                // Its own items first, then one of another participant.
                for s in (0..n).filter(|s| ready & (1 << s) != 0) {
                    let queue = &schedule.queues[s][me];
                    let mut done = 0;
                    while let Some(i) = state[s].take(me, queue.len(), run) {
                        (stages[s].item)(queue[i]);
                        done += 1;
                    }
                    if done > 0 {
                        end(s, done);
                        continue 'next;
                    }
                }
                for s in (0..n).filter(|s| ready & (1 << s) != 0) {
                    for of in (1..all).map(|k| (me + k) % all) {
                        let queue = &schedule.queues[s][of];
                        if let Some(i) = state[s].take(of, queue.len(), run) {
                            (stages[s].item)(queue[i]);
                            end(s, 1);
                            continue 'next;
                        }
                    }
                    if me == 0 && schedule.items(s) == 0 {
                        end(s, 1);
                    }
                    empty |= 1 << s;
                }
                if ready == 0 {
                    if self.shared.panicked.load(Ordering::Relaxed) {
                        return;
                    }
                    std::hint::spin_loop();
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

impl<T> SharedMut<T> {
    /// Pointer to element `i`, in bounds (for parts of an element written by different participants).
    pub fn get_raw(&self, i: usize) -> *mut T {
        self.0.wrapping_add(i)
    }
}

// SAFETY: see `get`: disjoint elements per participant.
unsafe impl<T: Send> Send for SharedMut<T> {}
unsafe impl<T: Send> Sync for SharedMut<T> {}

/// Gives each item (by decreasing cost) to the participant with the least load, `load` being what they
/// already have; returns the participant of each item and adds the costs to `load`.
pub fn balance(costs: &[usize], load: &mut [usize]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..costs.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(costs[i]));
    let mut home = vec![0; costs.len()];
    for i in order {
        let k = (0..load.len()).min_by_key(|&k| load[k]).expect("at least one participant");
        load[k] += costs[i];
        home[i] = k;
    }
    home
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
    fn stages_run_every_item_once_and_in_order() {
        let pool = StepPool::new(3);
        // Unbalanced on purpose, with an empty stage: 0 → 1 → 3, 2 → 3, 3 → 4.
        let home = [vec![0, 0, 0, 1, 2], vec![], vec![3; 20], vec![2, 1, 0], vec![0; 7]];
        let after = [0b0, 0b1, 0b0, 0b110, 0b1000];
        let schedule = Schedule::new(&home, 4);
        let hits: Vec<Vec<AtomicU64>> = home.iter().map(|h| h.iter().map(|_| AtomicU64::new(0)).collect()).collect();
        let ends: Vec<AtomicU64> = home.iter().map(|_| AtomicU64::new(0)).collect();
        let runs = 2000;
        for run in 0..runs {
            let item = |s: usize| {
                let (hits, ends) = (&hits, &ends);
                move |i: usize| {
                    for before in (0..5).filter(|b| after[s] & (1 << b) != 0) {
                        assert_eq!(ends[before].load(Ordering::Relaxed), run + 1, "stage {s} started before the end of {before}");
                    }
                    assert_eq!(hits[s][i].fetch_add(1, Ordering::Relaxed), run);
                }
            };
            let end = |s: usize| {
                let (hits, ends) = (&hits, &ends);
                move || {
                    assert!(hits[s].iter().all(|h| h.load(Ordering::Relaxed) == run + 1), "stage {s} ended early");
                    ends[s].fetch_add(1, Ordering::Relaxed);
                }
            };
            let (items, ends): (Vec<_>, Vec<_>) = (0..5).map(|s| (item(s), end(s))).unzip();
            let stages: Vec<Stage> = (0..5).map(|s| Stage { after: after[s], item: &items[s], end: &ends[s] }).collect();
            if run % 10 == 9 { run_stages_serial(&schedule, &stages) } else { pool.run_stages(&schedule, &stages) }
        }
        assert!(ends.iter().all(|e| e.load(Ordering::Relaxed) == runs));
    }

    #[test]
    fn a_panic_in_an_item_reaches_the_caller() {
        let schedule = Schedule::new(&[vec![0, 1, 2], vec![0, 1, 2]], 3);
        for culprit in 0..3 {
            let pool = StepPool::new(2);
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                let item = |i: usize| assert!(i != culprit, "expected by the test");
                pool.run_stages(&schedule, &[Stage { after: 0, item: &item, end: &|| {} }, Stage { after: 1, item: &|_| {}, end: &|| {} }]);
            }));
            assert!(r.is_err());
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
    fn balance_completes_the_existing_load() {
        let costs = [10, 1, 7, 3, 3];
        let mut load = [4, 0];
        let home = balance(&costs, &mut load);
        assert_eq!(load.iter().sum::<usize>(), 28);
        for k in 0..2 {
            let own: usize = (0..5).filter(|&i| home[i] == k).map(|i| costs[i]).sum();
            assert_eq!(load[k], own + [4, 0][k]);
        }
        assert!(load[0].abs_diff(load[1]) <= 2, "{load:?}");
    }
}
