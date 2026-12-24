//! Scheduling priority of the solver threads, and sleeps that end on time.
//!
//! The threads of a step wait for each other several times in about ten microseconds, while Windows gives
//! the processor to a thread for ten milliseconds or more: one solver thread put aside for a normal
//! program stops all of them for hundreds of steps. On a Ryzen 5 5600X (6 cores, 12 threads) running ten
//! busy programs besides the four-cylinder engine on 4 threads, the median cost of a step is 160 µs at
//! normal priority and 16 µs at the priority set here; it is about 11 µs on an idle machine in both cases.
//!
//! Fixing the core of each thread (ideal processor, CPU sets, affinity mask) was measured too, and brings
//! nothing over the choices of Windows.

/// Raises the calling thread above the normal threads of other programs, below the audio callback. To be
/// used by the thread that steps an engine in real time; the workers of a [`crate::parallel::StepPool`]
/// take the priority of the thread that starts it. No effect outside Windows (it needs privileges there).
pub fn raise_priority() {
    #[cfg(windows)]
    {
        use windows_sys::Win32::System::Threading::{GetCurrentThread, SetThreadPriority, THREAD_PRIORITY_HIGHEST};
        // SAFETY: plain system calls on the calling thread. A refusal leaves the priority as it was, which
        // is harmless.
        unsafe { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST) };
    }
}

/// Sleeps for `d`, as `std::thread::sleep`, but on time on macOS too.
///
/// macOS groups the wake-ups of ordinary timers to save energy. On a GitHub runner (virtual Apple M2 Pro),
/// sleeps of 8 ms lasted 24 to 40 ms (median of a run), whatever the priority class of the thread: more
/// than the audio buffer holds. A timer marked critical is left out of the grouping: 9 to 10 ms there.
pub fn sleep(d: std::time::Duration) {
    #[cfg(target_os = "macos")]
    if critical_sleep(d) {
        return;
    }
    std::thread::sleep(d);
}

/// Waits on a critical kernel timer. False if it could not be set, or was interrupted.
#[cfg(target_os = "macos")]
fn critical_sleep(d: std::time::Duration) -> bool {
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
    thread_local! {
        static QUEUE: Option<OwnedFd> = {
            // SAFETY: no argument; the descriptor, when valid, is new and owned here only.
            let fd = unsafe { libc::kqueue() };
            (fd >= 0).then(|| unsafe { OwnedFd::from_raw_fd(fd) })
        };
    }
    QUEUE.with(|q| {
        let Some(q) = q else { return false };
        let set = libc::kevent {
            ident: 1,
            filter: libc::EVFILT_TIMER,
            flags: libc::EV_ADD | libc::EV_ONESHOT,
            fflags: libc::NOTE_NSECONDS | libc::NOTE_CRITICAL,
            data: d.as_nanos().min(isize::MAX as u128) as isize,
            udata: std::ptr::null_mut(),
        };
        let mut fired = set;
        // SAFETY: both pointers are to one live event each, as the counts say; no timeout.
        let n = unsafe { libc::kevent(q.as_raw_fd(), &set, 1, &mut fired, 1, std::ptr::null()) };
        n == 1 && fired.flags & libc::EV_ERROR == 0
    })
}

/// Priority of a thread, to give to another one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Priority(#[cfg(windows)] i32);

impl Priority {
    /// Priority of the calling thread.
    pub(crate) fn current() -> Self {
        #[cfg(windows)]
        {
            use windows_sys::Win32::System::Threading::{GetCurrentThread, GetThreadPriority};
            // SAFETY: plain system calls on the calling thread.
            Priority(unsafe { GetThreadPriority(GetCurrentThread()) })
        }
        #[cfg(not(windows))]
        Priority()
    }

    /// Gives this priority to the calling thread.
    pub(crate) fn apply(self) {
        #[cfg(windows)]
        {
            use windows_sys::Win32::System::Threading::{GetCurrentThread, SetThreadPriority};
            // SAFETY: as in `current`; a refusal (or an unreadable priority) changes nothing.
            unsafe { SetThreadPriority(GetCurrentThread(), self.0) };
        }
    }
}

#[cfg(all(test, windows))]
mod tests {
    use super::*;
    use crate::parallel::StepPool;
    use std::sync::Mutex;

    #[test]
    fn workers_take_the_priority_of_the_thread_that_starts_the_pool() {
        std::thread::spawn(|| {
            let normal = Priority::current();
            raise_priority();
            let raised = Priority::current();
            assert!(raised.0 > normal.0);
            let seen = Mutex::new(Vec::new());
            StepPool::new(2).run(&|_| seen.lock().unwrap().push(Priority::current()));
            assert_eq!(seen.into_inner().unwrap(), [raised; 3]);
        })
        .join()
        .unwrap();
    }
}

#[cfg(test)]
mod sleep_tests {
    use std::time::{Duration, Instant};

    #[test]
    fn sleeps_last_at_least_the_time_asked() {
        for ms in [0, 1, 8, 8, 8] {
            let d = Duration::from_millis(ms);
            let t = Instant::now();
            super::sleep(d);
            assert!(t.elapsed() >= d, "{:?} for {d:?}", t.elapsed());
        }
    }
}
