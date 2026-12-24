//! Fine cost breakdown of [`crate::engine::Engine::step`], compiled in only with the cargo feature
//! `fine-profile` (otherwise [`time`] is the bare call). Cycle counts of the x86 time-stamp counter,
//! summed over all threads: meant for single-thread runs of the `realtime` example.

/// Measured pieces of the step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum Slot {
    CylThermo = 0,
    CylGasExchange,
    CylCombustion,
    CylWallHeat,
    Perforate,
    LinkVolume,
    LinkJunction,
    LinkOther,
    PipePrimitives,
    PipeClosures,
    PipeSlopes,
    PipePredict,
    PipeFluxes,
    PipeUpdate,
    PipeEnds,
    CylThermoEnd,
    HeunUpdate,
    DuctFlames,
    DuctBefore,
    DuctAfter,
}

/// Number of [`Slot`]s.
pub const N_SLOTS: usize = 20;

/// Display names, in the order of [`Slot`].
pub const NAMES: [&str; N_SLOTS] = [
    "cyl thermo (stages)",
    "cyl gas exchange",
    "cyl combustion",
    "cyl wall heat",
    "perforated cells",
    "links: volume",
    "links: junction",
    "links: other",
    "pipe primitives",
    "pipe closures",
    "pipe slopes",
    "pipe predictor",
    "pipe fluxes",
    "pipe update",
    "pipe end states",
    "cyl thermo (end)",
    "Heun update",
    "duct flames",
    "ducts, before pipes",
    "ducts, after pipes",
];

#[cfg(all(feature = "fine-profile", target_arch = "x86_64"))]
mod imp {
    use super::{Slot, N_SLOTS};
    use std::sync::atomic::{AtomicU64, Ordering};

    static CYCLES: [AtomicU64; N_SLOTS] = [const { AtomicU64::new(0) }; N_SLOTS];

    pub(super) fn now() -> u64 {
        // SAFETY: `rdtsc` exists on every x86-64 CPU and has no side effect.
        unsafe { std::arch::x86_64::_rdtsc() }
    }

    #[inline(always)]
    pub(crate) fn time<R>(slot: Slot, f: impl FnOnce() -> R) -> R {
        let t = now();
        let r = f();
        CYCLES[slot as usize].fetch_add(now() - t, Ordering::Relaxed);
        r
    }

    /// Start of a run of consecutive pieces (see [`Mark::lap`]).
    pub(crate) struct Mark(u64);

    impl Mark {
        pub(crate) fn start() -> Self {
            Mark(now())
        }

        /// Books the time since the start or the last lap to `slot`.
        pub(crate) fn lap(&mut self, slot: Slot) {
            let t = now();
            CYCLES[slot as usize].fetch_add(t - self.0, Ordering::Relaxed);
            self.0 = t;
        }
    }

    /// Cycles per slot since the last [`reset`].
    pub fn cycles() -> [u64; N_SLOTS] {
        std::array::from_fn(|i| CYCLES[i].load(Ordering::Relaxed))
    }

    /// Clears the counters.
    pub fn reset() {
        CYCLES.iter().for_each(|c| c.store(0, Ordering::Relaxed));
    }

    /// Time-stamp counter, for the calibration against a clock.
    pub fn counter() -> u64 {
        now()
    }
}

#[cfg(all(feature = "fine-profile", target_arch = "x86_64"))]
pub(crate) use imp::{time, Mark};
#[cfg(all(feature = "fine-profile", target_arch = "x86_64"))]
pub use imp::{counter, cycles, reset};

/// Runs `f`, booking its cost to `slot` when the feature `fine-profile` is on.
#[cfg(not(all(feature = "fine-profile", target_arch = "x86_64")))]
#[inline(always)]
pub(crate) fn time<R>(_slot: Slot, f: impl FnOnce() -> R) -> R {
    f()
}

/// Lap timer without effect (feature `fine-profile` off).
#[cfg(not(all(feature = "fine-profile", target_arch = "x86_64")))]
pub(crate) struct Mark;

#[cfg(not(all(feature = "fine-profile", target_arch = "x86_64")))]
impl Mark {
    #[inline(always)]
    pub(crate) fn start() -> Self {
        Mark
    }
    #[inline(always)]
    pub(crate) fn lap(&mut self, _slot: Slot) {}
}
