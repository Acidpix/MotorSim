//! Scheduling priority of the solver threads.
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
