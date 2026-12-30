//! Physical acoustic renderer of acoustic frames (milestone 3, architecture sec. 7.5, 13.2, 13.3, 13.5).
//!
//! [`PhysicalRenderer`] turns [`AcousticFrame`]s into microphone pressure (Pa) using only the simulated
//! quantities of the frame; there is no recorded, looped or pitch-shifted audio. Models:
//!
//! 1. **Monopole mouths** (Kinsler et al. 2000, sec. 12.4): `p' = (1 / 4 pi r) d(mdot)/dt (t - r/a0)`,
//!    via [`MonopoleRadiator`].
//! 2. **Ground reflection** [S]: image source mirrored in the plane `z = ground_z`, own delay and 1/r,
//!    multiplied by a frequency-independent reflection coefficient `R` (rigid ground `R = 1`; `R < 1` is a
//!    simplification of the complex, angle-dependent coefficient of Attenborough 1985 / Salomons 2001,
//!    ch. 3). Gives the comb-filter colouring of real recordings.
//! 3. **Atmospheric absorption** (ISO 9613-1:1993, [`atmospheric_absorption_db_per_m`]) as a one-pole
//!    low-pass matched to the attenuation at 4 kHz over the direct path length [S] (the true law is
//!    roughly `f^2`; the first-order filter is an approximation). Switchable.
//! 4. **Jet mixing noise** **[SE]** at each mouth with outflow: Lighthill (1952) eighth-power law
//!    `W = K rho_j U^8 D^2 / a0^5` (note: the task text divided by rho0 too, which is dimensionally
//!    inconsistent; Lighthill's form is used), capped at `eta_max` times the jet kinetic power
//!    `1/2 rho U^3 pi D^2 / 4` (the law saturates to `U^3` at high Mach number; `eta_max = 1e-2` is a
//!    to-verify value). Spectrum: seeded Gaussian white noise through a band-pass (default Q = 1) centred on
//!    `f = St U / D`, `St = 0.25` (peak Strouhal number 0.2-0.3, SAE ARP876 / Tam et al. 1996 similarity
//!    spectra, simplified to a single band-pass **[SE]**). The level follows the free-field intensity
//!    `I = W / (4 pi r^2)`, `p_rms = sqrt(rho0 a0 W / (4 pi r^2))`. `K = 5e-5` is the geometric middle of
//!    the usual 3e-5..1e-4 range (to verify).
//! 5. **Structure-borne combustion noise** **[SE]**: gas force `F = p_cyl A_piston` of each cylinder drives a
//!    bank of block modes (2nd-order band-pass resonators, bilinear transform with pre-warping, unity
//!    peak gain times the structural transfer). Default modes 800, 1500, 2500, 3500, 5000 Hz,
//!    `zeta = 0.03`, attenuation 100..116 dB between cylinder pressure and radiated pressure at 1 m
//!    (the order of magnitude of the structural attenuation of Austen and Priede 1959, SAE 590070;
//!    to verify). The excitation is the pressure referred to a reference piston area; the band-pass
//!    rejects the quasi-static force. Radiated as `1/r` from the cylinder position, with delay.
//! 6. **Mechanical impacts** **[SE]**: each [`Impact`] is a force impulse of momentum `J = m v` (valve seat,
//!    piston slap), equivalent to a cylinder pressure impulse `J / A_ref`, placed at its fractional time as a
//!    windowed-sinc kernel and fed to the same mode transfer (own state, own track). The scale is
//!    `impact_gain` (default 1, to verify).
//!
//! 7. **Turbocharger** **[SE]**: whistle, rush of air and surge flutter, heard at the intake mouth
//!    ([`crate::turbo_voice`]). Switchable.
//! 8. **Blow-off valves** **[SE]**: the mouth of a blow-off valve does not use models 1 and 4 but
//!    [`crate::discharge_voice`], plus its monopole below 250 Hz (the thump of the release).
//!
//! Models 7 and 8 are procedural synthesis driven by the simulated state: their frequencies come from it, their
//! levels and timbre are **not physical** (chosen by ear and against the other tracks).
//!
//! 9. **Exhaust walls** of a two-stroke **[SE]**: the sheet metal of each duct rings at its shell modes
//!    ([`crate::shell_voice`]), driven by the simulated pressure in it. Level and damping are not physical.
//!
//! Tracks: one per distinct mouth name, then `"jet"`, `"structure"`, `"mechanical"`, `"turbo"` with
//! turbochargers and `"shell"` with ringing exhaust walls. The flutter goes to the track of the first blow-off valve, if there is one. Output rate 48 kHz
//! through [`Decimator`]. [`PhysicalRenderer::push`] does not allocate (all buffers are sized at
//! construction).

use crate::decimate::{Decimator, Interpolator};
use crate::discharge_voice::DischargeVoice;
use crate::dsp::{SplitMix64, Svf};
use crate::resample::Resampler;
use crate::shell_voice::{self, ShellDrive};
use crate::turbo_voice::TurboVoice;
use crate::model::{AcousticFrame, FrameRenderer, ImpactKind, MouthSample, SourceLayout};
use crate::radiation::{AIR_GAS_CONSTANT, MIN_DISTANCE_M, MonopoleRadiator, speed_of_sound};
use crate::{AudioError, OUTPUT_RATE_HZ};
use std::f64::consts::PI;

/// Name of the jet-noise track.
pub const JET_TRACK: &str = "jet";
/// Name of the structure-borne combustion noise track.
pub const STRUCTURE_TRACK: &str = "structure";
/// Name of the mechanical impact track.
pub const MECHANICAL_TRACK: &str = "mechanical";
/// Track of the turbocharger whistle.
pub const TURBO_TRACK: &str = "turbo";

/// Track of the ringing exhaust walls of a two-stroke.
pub const SHELL_TRACK: &str = "shell";

/// Reference frequency of the absorption filter match, Hz [S].
const ABSORPTION_MATCH_HZ: f64 = 4_000.0;
/// Reference piston area for the gas excitation, m^2 (bore 80 mm) [SE].
const REF_AREA_M2: f64 = PI / 4.0 * 0.08 * 0.08;
/// Number of taps of the impact kernel.
const KERNEL_TAPS: usize = 10;
/// Half-width of the impact kernel window, samples.
const KERNEL_HALF: f64 = 5.0;
/// Impact ring size (power of two, > KERNEL_TAPS).
const IMPACT_RING: usize = 16;

/// ISO 9613-1:1993 pure-tone atmospheric absorption coefficient, dB/m.
///
/// `f` in Hz, `t_k` in K, `p_pa` ambient pressure in Pa, `rh_pct` relative humidity in percent.
pub fn atmospheric_absorption_db_per_m(f: f64, t_k: f64, p_pa: f64, rh_pct: f64) -> f64 {
    let pr = 101_325.0;
    let t0 = 293.15;
    let t01 = 273.16;
    let pa_pr = p_pa / pr;
    let tr = t_k / t0;
    let c = -6.8346 * (t01 / t_k).powf(1.261) + 4.6151;
    let h = rh_pct * 10f64.powf(c) / pa_pr;
    let fro = pa_pr * (24.0 + 4.04e4 * h * (0.02 + h) / (0.391 + h));
    let frn = pa_pr
        * tr.powf(-0.5)
        * (9.0 + 280.0 * h * (-4.170 * (tr.powf(-1.0 / 3.0) - 1.0)).exp());
    8.686
        * f
        * f
        * (1.84e-11 / pa_pr * tr.sqrt()
            + tr.powf(-2.5)
                * (0.01275 * (-2239.1 / t_k).exp() / (fro + f * f / fro)
                    + 0.1068 * (-3352.0 / t_k).exp() / (frn + f * f / frn)))
}

/// Lighthill acoustic power of a jet, W (see module docs): `K rho U^8 D^2 / a0^5`, capped at
/// `eta_max` times `1/2 rho U^3 pi D^2/4`. Returns 0 for `u <= 0`.
pub fn lighthill_power(k: f64, eta_max: f64, rho: f64, u: f64, d: f64, a0: f64) -> f64 {
    if u <= 0.0 || rho <= 0.0 || d <= 0.0 {
        return 0.0;
    }
    let w = k * rho * u.powi(8) * d * d / a0.powi(5);
    let cap = eta_max * 0.5 * rho * u.powi(3) * PI * d * d / 4.0;
    w.min(cap)
}

/// One structural mode of the engine block.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeSpec {
    /// Resonance frequency, Hz.
    pub freq_hz: f64,
    /// Damping ratio.
    pub zeta: f64,
    /// Attenuation between the (reference-area) cylinder pressure and the pressure radiated at 1 m at
    /// resonance, dB.
    pub attenuation_db: f64,
}

/// Jet-noise model options [SE].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JetOptions {
    /// Enable flag.
    pub enabled: bool,
    /// Lighthill constant K (3e-5..1e-4; to verify).
    pub k: f64,
    /// Peak Strouhal number.
    pub strouhal: f64,
    /// Band-pass quality factor.
    pub q: f64,
    /// Acoustic efficiency cap (fraction of jet kinetic power).
    pub eta_max: f64,
    /// Seed of the deterministic noise generator.
    pub seed: u64,
}

impl Default for JetOptions {
    fn default() -> Self {
        Self {
            enabled: true,
            k: 5.0e-5,
            strouhal: 0.25,
            q: 1.0,
            eta_max: 1.0e-2,
            seed: 0x4D6F_746F_7253_696D,
        }
    }
}

/// Structure-borne combustion noise options [SE].
#[derive(Debug, Clone, PartialEq)]
pub struct StructureOptions {
    /// Enable flag of the gas-force excitation.
    pub enabled: bool,
    /// Block modes (shared by gas excitation and impacts). Modes above 0.45 of the internal rate are
    /// dropped.
    pub modes: Vec<ModeSpec>,
}

impl Default for StructureOptions {
    fn default() -> Self {
        let m = |f, a| ModeSpec {
            freq_hz: f,
            zeta: 0.03,
            attenuation_db: a,
        };
        // Calibrated so that the structure-borne combustion noise of a 500 cc single at 1.5 m is of
        // order 75–85 dB SPL at mid speed, the usual engine-noise level without intake and exhaust
        // (Heywood 1988 §13.x / Austen & Priede 1959 order of magnitude) [SE], to verify.
        Self {
            enabled: true,
            modes: vec![
                m(800.0, 88.0),
                m(1500.0, 92.0),
                m(2500.0, 96.0),
                m(3500.0, 100.0),
                m(5000.0, 104.0),
            ],
        }
    }
}

/// Options of the physical renderer.
#[derive(Debug, Clone, PartialEq)]
pub struct AcousticOptions {
    /// Microphone position, m (same frame as the layout).
    pub mic: [f64; 3],
    /// Ambient temperature, K.
    pub ambient_t: f64,
    /// Ambient pressure, Pa.
    pub ambient_p: f64,
    /// Relative humidity, percent (absorption).
    pub humidity_pct: f64,
    /// Enable the ground reflection.
    pub ground: bool,
    /// Height of the ground plane, m.
    pub ground_z: f64,
    /// Frequency-independent reflection coefficient [S] (1 = rigid).
    pub ground_reflection: f64,
    /// Enable the atmospheric absorption.
    pub absorption: bool,
    /// Enable the monopole mouths.
    pub monopole: bool,
    /// Jet noise.
    pub jet: JetOptions,
    /// Structure-borne gas noise.
    pub structure: StructureOptions,
    /// Enable mechanical impacts.
    pub impacts: bool,
    /// Scale of the impact excitation (to verify).
    pub impact_gain: f64,
    /// Turbocharger sound enabled (whistle, rush of air, surge flutter).
    pub turbo: bool,
}

impl Default for AcousticOptions {
    fn default() -> Self {
        Self {
            mic: [2.0, 0.0, 0.0],
            ambient_t: 293.15,
            ambient_p: 101_325.0,
            humidity_pct: 50.0,
            ground: true,
            ground_z: -0.5,
            ground_reflection: 1.0,
            absorption: true,
            monopole: true,
            jet: JetOptions::default(),
            structure: StructureOptions::default(),
            impacts: true,
            // Calibrated for valve-train and piston-slap noise of order 70–80 dB SPL at 1.5 m [SE],
            // to verify.
            impact_gain: 5.0,
            turbo: true,
        }
    }
}

// ---------------------------------------------------------------------------------------------------
// Building blocks
// ---------------------------------------------------------------------------------------------------

/// Third-order Lagrange weights for nodes at offsets -1, 0, 1, 2 at fractional position `mu`.
fn lagrange3(mu: f64) -> [f64; 4] {
    [
        -mu * (mu - 1.0) * (mu - 2.0) / 6.0,
        (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0,
        -(mu + 1.0) * mu * (mu - 2.0) / 2.0,
        (mu + 1.0) * mu * (mu - 1.0) / 6.0,
    ]
}

/// Source-to-mic distances (direct, image), m.
fn distances(src: [f64; 3], mic: [f64; 3], ground_z: f64) -> (f64, f64) {
    let d = |a: [f64; 3], b: [f64; 3]| {
        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2))
            .sqrt()
            .max(MIN_DISTANCE_M)
    };
    let img = [src[0], src[1], 2.0 * ground_z - src[2]];
    (d(src, mic), d(img, mic))
}

fn image_position(src: [f64; 3], ground_z: f64) -> [f64; 3] {
    [src[0], src[1], 2.0 * ground_z - src[2]]
}

/// One retarded, `1/r` weighted tap on a delay line.
#[derive(Debug, Clone, Copy)]
struct Tap {
    j: usize,
    w: [f64; 4],
    inv_r: f64,
}

impl Tap {
    fn new(r: f64, a0: f64, fs: f64) -> Self {
        let d = (r / a0 * fs).max(2.0);
        let j = d.floor();
        Self {
            j: j as usize,
            w: lagrange3(d - j),
            inv_r: 1.0 / r,
        }
    }
}

/// Delay line of a source signal in Pa*m, read by a direct and an image tap.
#[derive(Debug, Clone)]
struct DelayTaps {
    ring: Vec<f64>,
    mask: usize,
    head: usize,
    direct: Tap,
    image: Tap,
}

impl DelayTaps {
    fn new(fs: f64, a0: f64, r1: f64, r2: f64) -> Self {
        let dmax = r1.max(r2) / a0 * fs;
        let cap = (dmax.ceil() as usize + 8).next_power_of_two();
        Self {
            ring: vec![0.0; cap],
            mask: cap - 1,
            head: 0,
            direct: Tap::new(r1, a0, fs),
            image: Tap::new(r2, a0, fs),
        }
    }
    fn push(&mut self, s: f64) {
        self.head = (self.head + 1) & self.mask;
        self.ring[self.head] = s;
    }
    fn read_tap(&self, t: &Tap) -> f64 {
        let mut acc = 0.0;
        for (k, w) in t.w.iter().enumerate() {
            let lag = t.j + k - 1;
            acc += w * self.ring[self.head.wrapping_sub(lag) & self.mask];
        }
        acc * t.inv_r
    }
    /// Pressure at the mic, `image_gain` = ground reflection coefficient (0 when no ground).
    fn read(&self, image_gain: f64) -> f64 {
        let mut p = self.read_tap(&self.direct);
        if image_gain != 0.0 {
            p += image_gain * self.read_tap(&self.image);
        }
        p
    }
}

/// One-pole low-pass (bilinear) standing for atmospheric absorption over a path.
#[derive(Debug, Clone, Copy)]
struct Absorber {
    active: bool,
    a: f64,
    b: f64,
    x1: f64,
    y1: f64,
}

impl Absorber {
    fn new(fs: f64, r: f64, o: &AcousticOptions) -> Self {
        let att_db =
            atmospheric_absorption_db_per_m(ABSORPTION_MATCH_HZ, o.ambient_t, o.ambient_p, o.humidity_pct)
                * r;
        let mut s = Self {
            active: false,
            a: 0.0,
            b: 1.0,
            x1: 0.0,
            y1: 0.0,
        };
        if att_db > 0.005 {
            // |H|^2 = 1 / (1 + (f/fc)^2) = 10^(-att/10) at the match frequency.
            let ratio2 = 10f64.powf(att_db / 10.0) - 1.0;
            let fc = ABSORPTION_MATCH_HZ / ratio2.sqrt();
            // Above ~0.45 fs the pre-warped bilinear pole would wrap (tan changes sign) and the
            // filter would become unstable; the attenuation is then negligible in band: bypass.
            if fc >= 0.45 * fs {
                return s;
            }
            let wc = (PI * fc / fs).tan();
            s.active = true;
            s.a = (1.0 - wc) / (1.0 + wc);
            s.b = wc / (1.0 + wc);
        }
        s
    }
    fn process(&mut self, x: f64, enabled: bool) -> f64 {
        if !(enabled && self.active) {
            return x;
        }
        let y = self.b * (x + self.x1) + self.a * self.y1;
        self.x1 = x;
        self.y1 = y;
        y
    }
}

/// Shared coefficients of the block modes.
#[derive(Debug, Clone)]
struct ModeBank {
    b0: Vec<f64>,
    a1: Vec<f64>,
    a2: Vec<f64>,
    gain: Vec<f64>,
}

impl ModeBank {
    fn new(modes: &[ModeSpec], fs: f64) -> Self {
        let mut s = Self {
            b0: Vec::new(),
            a1: Vec::new(),
            a2: Vec::new(),
            gain: Vec::new(),
        };
        for m in modes {
            if !(m.freq_hz > 0.0 && m.freq_hz < 0.45 * fs && m.zeta > 0.0) {
                continue;
            }
            // RBJ band-pass, constant 0 dB peak gain, i.e. bilinear transform pre-warped at f0.
            let w0 = 2.0 * PI * m.freq_hz / fs;
            let alpha = w0.sin() * m.zeta; // sin(w0) / (2 Q), Q = 1 / (2 zeta)
            let a0 = 1.0 + alpha;
            s.b0.push(alpha / a0);
            s.a1.push(-2.0 * w0.cos() / a0);
            s.a2.push((1.0 - alpha) / a0);
            s.gain.push(10f64.powf(-m.attenuation_db / 20.0));
        }
        s
    }
}

/// States of the mode bank for one excitation point.
#[derive(Debug, Clone)]
struct ModalState {
    z1: Vec<f64>,
    z2: Vec<f64>,
}

impl ModalState {
    fn new(n: usize) -> Self {
        Self {
            z1: vec![0.0; n],
            z2: vec![0.0; n],
        }
    }
    /// Sum of the mode responses to the excitation `x` (pressure referred to the reference area), Pa at 1 m.
    fn process(&mut self, bank: &ModeBank, x: f64) -> f64 {
        let mut y_sum = 0.0;
        for k in 0..bank.b0.len() {
            let b0 = bank.b0[k];
            let y = b0 * x + self.z1[k];
            self.z1[k] = self.z2[k] - bank.a1[k] * y;
            self.z2[k] = -b0 * x - bank.a2[k] * y;
            y_sum += bank.gain[k] * y;
        }
        y_sum
    }
}

/// Jet noise generator of one mouth.
#[derive(Debug, Clone)]
struct JetNoise {
    rng: SplitMix64,
    z1: f64,
    z2: f64,
}

impl JetNoise {
    /// Source signal in Pa*m (pressure at 1 m) for the current mouth state.
    fn step(&mut self, o: &JetOptions, m: &MouthSample, a0: f64, rho0: f64, fs: f64) -> f64 {
        let w = lighthill_power(o.k, o.eta_max, m.density, m.velocity, m.diameter, a0);
        if w.is_nan() || w <= 0.0 {
            self.z1 = 0.0;
            self.z2 = 0.0;
            return 0.0;
        }
        let amp = (rho0 * a0 * w / (4.0 * PI)).sqrt();
        let f_max = (0.4 * fs).min(16_000.0);
        let f0 = (o.strouhal * m.velocity / m.diameter).clamp(30.0, f_max);
        let w0 = 2.0 * PI * f0 / fs;
        let alpha = w0.sin() / (2.0 * o.q);
        let a0c = 1.0 + alpha;
        let b0 = alpha / a0c;
        let a1 = -2.0 * w0.cos() / a0c;
        let a2 = (1.0 - alpha) / a0c;
        // Exact output variance for unit-variance white input: y = b0 (v - v[-2]) with v an AR(2) process.
        let g0 = (1.0 + a2) / ((1.0 - a2) * ((1.0 + a2).powi(2) - a1 * a1));
        let g1 = -a1 * g0 / (1.0 + a2);
        let g2 = -a1 * g1 - a2 * g0;
        let var = b0 * b0 * 2.0 * (g0 - g2);
        let x = self.rng.gauss();
        let y = b0 * x + self.z1;
        self.z1 = self.z2 - a1 * y;
        self.z2 = -b0 * x - a2 * y;
        amp * y / var.sqrt()
    }
}

struct MouthChain {
    track: usize,
    direct: MonopoleRadiator,
    image: MonopoleRadiator,
    mono_abs: Absorber,
    jet: JetNoise,
    jet_taps: DelayTaps,
    jet_abs: Absorber,
    /// Mouth of a blow-off valve: index in `vents`.
    vent: Option<usize>,
}

/// Source heard from one point through the air and the ground reflection.
struct PointChain {
    track: usize,
    taps: DelayTaps,
    absorber: Absorber,
    /// Steps of silence since the last sound.
    silent: usize,
}

impl PointChain {
    fn new(track: usize, source: [f64; 3], fs: f64, a0: f64, o: &AcousticOptions) -> Self {
        let (r1, r2) = distances(source, o.mic, o.ground_z);
        Self { track, taps: DelayTaps::new(fs, a0, r1, r2), absorber: Absorber::new(fs, r1, o), silent: usize::MAX }
    }
    /// Pressure at the microphone for the source signal `s` (Pa·m).
    fn process(&mut self, s: f64, image: f64, absorption: bool) -> f64 {
        // Once the delay line and the filter have run empty, nothing is left to compute.
        self.silent = if s == 0.0 { self.silent.saturating_add(1) } else { 0 };
        if self.silent > self.taps.ring.len() + 1000 {
            return 0.0;
        }
        self.taps.push(s);
        let p = self.taps.read(image);
        self.absorber.process(p, absorption)
    }
}

struct TurboChain {
    voice: TurboVoice,
    whistle: PointChain,
    flutter: PointChain,
}

struct VentChain {
    voice: DischargeVoice,
    /// Low-pass of the monopole of the mouth (fourth order).
    thump: [Svf; 2],
    own: PointChain,
    recirculated: PointChain,
}

/// Highest frequency kept from the simulated flow of a blow-off valve, Hz: above, it is the oscillation of
/// the massless valve with its ducts.
const THUMP_HZ: f64 = 250.0;

struct ShellChain {
    drive: ShellDrive,
    bank: ModeBank,
    state: ModalState,
    out: PointChain,
}

struct CylChain {
    area_ratio: f64,
    gas: ModalState,
    gas_taps: DelayTaps,
    gas_abs: Absorber,
    mech: ModalState,
    mech_taps: DelayTaps,
    mech_abs: Absorber,
    ring: [f64; IMPACT_RING],
    pos: usize,
}

/// Physical renderer: acoustic frames to microphone pressure per track (see module docs).
pub struct PhysicalRenderer {
    opts: AcousticOptions,
    fs: f64,
    a0: f64,
    rho0: f64,
    names: Vec<String>,
    gains: Vec<f64>,
    jet_track: usize,
    struct_track: usize,
    mech_track: usize,
    turbos: Vec<TurboChain>,
    vents: Vec<VentChain>,
    mouths: Vec<MouthChain>,
    shells: Vec<ShellChain>,
    cyls: Vec<CylChain>,
    bank: ModeBank,
    conv: Conversion,
    /// 48 kHz frames produced by the last step beyond the first, handed out by `pull` (flat,
    /// `names.len()` values per frame).
    queue: Vec<f32>,
    queue_head: usize,
    acc: Vec<f64>,
}

/// Conversion of the internal rate to the 48 kHz output.
#[derive(Debug, Clone)]
enum Conversion {
    /// 48, 96 or 192 kHz: exact half-band decimation.
    Decimate(Vec<Decimator>),
    /// 24 kHz: half-band interpolation (two output frames per step).
    Interpolate(Vec<Interpolator>),
    /// Any other rate: band-limited resampling (zero or more frames per step).
    Resample(Resampler),
}

impl PhysicalRenderer {
    /// Creates the renderer for `layout` at `internal_rate_hz` (any rate from 8 to 384 kHz). 48, 96
    /// and 192 kHz are decimated by exact half-band stages, 24 kHz is interpolated by a half-band
    /// stage, any other rate goes through the band-limited resampler of [`crate::resample`]; below
    /// 48 kHz the sound has no content above about 0.45 times the internal rate.
    ///
    /// # Errors
    /// [`AudioError::UnsupportedRate`] for a rate outside that range, [`AudioError::InvalidTemperature`] for a bad
    /// ambient temperature, [`AudioError::NoSources`] when the layout has neither mouth nor cylinder.
    pub fn new(
        layout: &SourceLayout,
        internal_rate_hz: f64,
        options: AcousticOptions,
    ) -> Result<Self, AudioError> {
        let ff = internal_rate_hz / OUTPUT_RATE_HZ;
        if !(ff.is_finite() && (1.0 / 6.0..=8.0).contains(&ff)) {
            return Err(AudioError::UnsupportedRate(internal_rate_hz));
        }
        let exact = |x: f64| (ff - x).abs() < 1e-9;
        if !(options.ambient_t.is_finite() && options.ambient_t > 0.0) {
            return Err(AudioError::InvalidTemperature(options.ambient_t));
        }
        if layout.mouths.is_empty() && layout.cylinders.is_empty() {
            return Err(AudioError::NoSources);
        }
        let fs = internal_rate_hz;
        let a0 = speed_of_sound(options.ambient_t);
        let rho0 = options.ambient_p / (AIR_GAS_CONSTANT * options.ambient_t);
        let mic = options.mic;
        let gz = options.ground_z;

        let mut names: Vec<String> = Vec::new();
        for (n, _) in &layout.mouths {
            if !names.contains(n) {
                names.push(n.clone());
            }
        }
        let jet_track = names.len();
        names.push(JET_TRACK.into());
        let struct_track = names.len();
        names.push(STRUCTURE_TRACK.into());
        let mech_track = names.len();
        names.push(MECHANICAL_TRACK.into());
        let turbo_track = names.len();
        if !layout.turbos.is_empty() {
            names.push(TURBO_TRACK.into());
        }
        let shell_track = names.len();
        if !layout.shells.is_empty() {
            names.push(SHELL_TRACK.into());
        }
        let shells: Vec<ShellChain> = layout
            .shells
            .iter()
            .map(|s| {
                let modes: Vec<ModeSpec> = shell_voice::modes(s).into_iter().map(|freq_hz| ModeSpec { freq_hz, zeta: shell_voice::DAMPING, attenuation_db: 0.0 }).collect();
                let bank = ModeBank::new(&modes, fs);
                ShellChain { drive: ShellDrive::new(s, fs), state: ModalState::new(bank.b0.len()), bank, out: PointChain::new(shell_track, s.position, fs, a0, &options) }
            })
            .collect();
        let mouth_track = |mouth: usize| layout.mouths.get(mouth).and_then(|(m, _)| names.iter().position(|n| n == m));
        let flutter_track = layout.discharges.first().and_then(|d| mouth_track(d.mouth)).unwrap_or(turbo_track);
        let turbos: Vec<TurboChain> = layout
            .turbos
            .iter()
            .enumerate()
            .map(|(i, t)| TurboChain {
                voice: TurboVoice::new(*t, fs, a0, rho0, options.jet.seed.wrapping_add(0x7E57_0001 * (i as u64 + 1))),
                whistle: PointChain::new(turbo_track, t.position, fs, a0, &options),
                flutter: PointChain::new(flutter_track, t.position, fs, a0, &options),
            })
            .collect();
        let vents: Vec<VentChain> = layout
            .discharges
            .iter()
            .enumerate()
            .map(|(i, d)| {
                let track = mouth_track(d.mouth).unwrap_or(0);
                let mut low = Svf::default();
                low.low(THUMP_HZ, 0.7, fs);
                VentChain {
                    voice: DischargeVoice::new(*d, fs, a0, options.ambient_p, options.jet.seed.wrapping_add(0xB10F_0FF1 * (i as u64 + 1))),
                    thump: [low; 2],
                    own: PointChain::new(track, layout.mouths.get(d.mouth).map_or(d.intake, |m| m.1), fs, a0, &options),
                    recirculated: PointChain::new(track, d.intake, fs, a0, &options),
                }
            })
            .collect();

        let mut mouths = Vec::new();
        for (i, (name, pos)) in layout.mouths.iter().enumerate() {
            let (r1, r2) = distances(*pos, mic, gz);
            let track = names.iter().position(|n| n == name).unwrap_or(0);
            mouths.push(MouthChain {
                track,
                direct: MonopoleRadiator::new(fs, *pos, mic, options.ambient_t)?,
                image: MonopoleRadiator::new(fs, image_position(*pos, gz), mic, options.ambient_t)?,
                mono_abs: Absorber::new(fs, r1, &options),
                jet: JetNoise {
                    rng: SplitMix64::new(options.jet.seed.wrapping_add(0x1234_5678 * (i as u64 + 1))),
                    z1: 0.0,
                    z2: 0.0,
                },
                jet_taps: DelayTaps::new(fs, a0, r1, r2),
                jet_abs: Absorber::new(fs, r1, &options),
                vent: layout.discharges.iter().position(|d| d.mouth == i),
            });
        }

        let bank = ModeBank::new(&options.structure.modes, fs);
        let nm = bank.b0.len();
        let mut cyls = Vec::new();
        for (c, pos) in layout.cylinders.iter().enumerate() {
            let bore = layout.bores.get(c).copied().unwrap_or(0.08);
            let (r1, r2) = distances(*pos, mic, gz);
            cyls.push(CylChain {
                area_ratio: PI / 4.0 * bore * bore / REF_AREA_M2,
                gas: ModalState::new(nm),
                gas_taps: DelayTaps::new(fs, a0, r1, r2),
                gas_abs: Absorber::new(fs, r1, &options),
                mech: ModalState::new(nm),
                mech_taps: DelayTaps::new(fs, a0, r1, r2),
                mech_abs: Absorber::new(fs, r1, &options),
                ring: [0.0; IMPACT_RING],
                pos: 0,
            });
        }

        let n_tracks = names.len();
        let conv = if exact(0.5) {
            Conversion::Interpolate(names.iter().map(|_| Interpolator::new()).collect())
        } else if exact(1.0) || exact(2.0) || exact(4.0) {
            Conversion::Decimate(
                names.iter().map(|_| Decimator::new(ff.round() as u32)).collect::<Result<Vec<_>, _>>()?,
            )
        } else {
            Conversion::Resample(Resampler::new(n_tracks, fs, OUTPUT_RATE_HZ))
        };
        Ok(Self {
            opts: options,
            fs,
            a0,
            rho0,
            gains: vec![1.0; names.len()],
            acc: vec![0.0; names.len()],
            names,
            jet_track,
            struct_track,
            mech_track,
            turbos,
            vents,
            mouths,
            shells,
            cyls,
            bank,
            conv,
            queue: Vec::with_capacity(16 * n_tracks),
            queue_head: 0,
        })
    }

    /// Current options (the geometry-dependent ones cannot change after construction).
    pub fn options(&self) -> &AcousticOptions {
        &self.opts
    }

    /// Enables or disables the monopole mouths.
    pub fn set_monopole_enabled(&mut self, on: bool) {
        self.opts.monopole = on;
    }
    /// Enables or disables jet noise.
    pub fn set_jet_enabled(&mut self, on: bool) {
        self.opts.jet.enabled = on;
    }
    /// Sets the Lighthill constant K.
    pub fn set_jet_coefficient(&mut self, k: f64) {
        self.opts.jet.k = k;
    }
    /// Sets the jet peak Strouhal number.
    pub fn set_jet_strouhal(&mut self, st: f64) {
        self.opts.jet.strouhal = st;
    }
    /// Enables or disables the structure-borne gas noise.
    pub fn set_structure_enabled(&mut self, on: bool) {
        self.opts.structure.enabled = on;
    }
    /// Enables or disables mechanical impacts.
    pub fn set_impacts_enabled(&mut self, on: bool) {
        self.opts.impacts = on;
    }
    /// Sets the impact excitation scale.
    pub fn set_impact_gain(&mut self, g: f64) {
        self.opts.impact_gain = g;
    }
    /// Enables or disables the ground reflection.
    pub fn set_ground_enabled(&mut self, on: bool) {
        self.opts.ground = on;
    }
    /// Sets the ground reflection coefficient.
    pub fn set_ground_reflection(&mut self, r: f64) {
        self.opts.ground_reflection = r;
    }
    /// Enables or disables atmospheric absorption.
    pub fn set_absorption_enabled(&mut self, on: bool) {
        self.opts.absorption = on;
    }
    /// Sets the linear gain of a track.
    ///
    /// # Errors
    /// [`AudioError::UnknownTrack`] for an unknown name.
    pub fn set_track_gain(&mut self, name: &str, gain: f64) -> Result<(), AudioError> {
        let i = self
            .names
            .iter()
            .position(|n| n == name)
            .ok_or_else(|| AudioError::UnknownTrack(name.into()))?;
        self.gains[i] = gain;
        Ok(())
    }
}

/// Windowed-sinc kernel value at tap `k` for an impulse centred at `centre` samples.
fn kernel(k: usize, centre: f64) -> f64 {
    let t = k as f64 - centre;
    if t.abs() >= KERNEL_HALF {
        return 0.0;
    }
    let s = if t.abs() < 1e-12 {
        1.0
    } else {
        (PI * t).sin() / (PI * t)
    };
    s * 0.5 * (1.0 + (PI * t / KERNEL_HALF).cos())
}

impl FrameRenderer for PhysicalRenderer {
    fn track_names(&self) -> Vec<String> {
        self.names.clone()
    }

    fn internal_rate_hz(&self) -> Option<f64> {
        Some(self.fs)
    }

    fn pull(&mut self, out: &mut [f32]) -> bool {
        let n = self.names.len();
        if self.queue_head >= self.queue.len() {
            return false;
        }
        for (o, v) in out.iter_mut().zip(&self.queue[self.queue_head..self.queue_head + n]) {
            *o = *v;
        }
        self.queue_head += n;
        true
    }

    fn push(&mut self, frame: &AcousticFrame, out: &mut [f32]) -> bool {
        let o = &self.opts;
        let img = if o.ground { o.ground_reflection } else { 0.0 };
        self.acc.iter_mut().for_each(|a| *a = 0.0);

        for (i, m) in self.mouths.iter_mut().enumerate() {
            let s = frame.mouths.get(i).copied().unwrap_or_default();
            m.direct.push(s.mdot_out);
            m.image.push(s.mdot_out * img);
            if o.monopole {
                let mut p = m.direct.pressure() + if img != 0.0 { m.image.pressure() } else { 0.0 };
                if let Some(v) = m.vent.map(|v| &mut self.vents[v]) {
                    // Muffled as well when recirculated.
                    p *= 1.0 - 0.8 * v.voice.recirculated();
                    for low in &mut v.thump {
                        p = low.process_low(p);
                    }
                }
                self.acc[m.track] += m.mono_abs.process(p, o.absorption);
            }
            if m.vent.is_some() {
                continue;
            }
            let sj = if o.jet.enabled {
                m.jet.step(&o.jet, &s, self.a0, self.rho0, self.fs)
            } else {
                0.0
            };
            m.jet_taps.push(sj);
            let p = m.jet_taps.read(img);
            self.acc[self.jet_track] += m.jet_abs.process(p, o.absorption);
        }

        let n_impacts = frame.impacts.len();
        for (c, cy) in self.cyls.iter_mut().enumerate() {
            let p_cyl = frame.cylinder_pressure.get(c).copied().unwrap_or(0.0);
            let xg = if o.structure.enabled {
                p_cyl * cy.area_ratio
            } else {
                0.0
            };
            let sg = cy.gas.process(&self.bank, xg);
            cy.gas_taps.push(sg);
            let p = cy.gas_taps.read(img);
            self.acc[self.struct_track] += cy.gas_abs.process(p, o.absorption);

            // Impacts: force impulse J as an equivalent pressure impulse J / A_ref (discrete amplitude
            // times the sample rate).
            if o.impacts && n_impacts > 0 {
                for im in frame.impacts.iter().filter(|im| im.cylinder == c) {
                    let kind_scale = match im.kind {
                        ImpactKind::ValveSeat | ImpactKind::PistonSlap => 1.0,
                    };
                    let amp = o.impact_gain * kind_scale * im.mass * im.velocity.abs() / REF_AREA_M2
                        * self.fs;
                    let centre = KERNEL_HALF + im.fraction.clamp(0.0, 1.0);
                    for k in 0..KERNEL_TAPS {
                        cy.ring[(cy.pos + k) & (IMPACT_RING - 1)] += amp * kernel(k, centre);
                    }
                }
            }
            let xi = cy.ring[cy.pos];
            cy.ring[cy.pos] = 0.0;
            cy.pos = (cy.pos + 1) & (IMPACT_RING - 1);
            let sm = cy.mech.process(&self.bank, xi);
            cy.mech_taps.push(sm);
            let p = cy.mech_taps.read(img);
            self.acc[self.mech_track] += cy.mech_abs.process(p, o.absorption);
        }

        for (i, s) in self.shells.iter_mut().enumerate() {
            let drive = s.drive.step(frame.shell_pressure.get(i).copied());
            let ring = s.state.process(&s.bank, drive);
            self.acc[s.out.track] += s.out.process(ring, img, o.absorption);
        }
        for (i, v) in self.vents.iter_mut().enumerate() {
            let sample = frame.discharges.get(i).copied().unwrap_or_default();
            let (own, back) = v.voice.step(&sample);
            self.acc[v.own.track] += v.own.process(own, img, o.absorption) + v.recirculated.process(back, img, o.absorption);
        }
        if o.turbo {
            for (i, t) in self.turbos.iter_mut().enumerate() {
                let sample = frame.turbos.get(i).copied().unwrap_or_default();
                let (whistle, flutter) = t.voice.step(&sample);
                self.acc[t.whistle.track] += t.whistle.process(whistle, img, o.absorption);
                self.acc[t.flutter.track] += t.flutter.process(flutter, img, o.absorption);
            }
        }
        self.queue.clear();
        self.queue_head = 0;
        match &mut self.conv {
            Conversion::Decimate(ds) => {
                let mut ready = false;
                for (t, d) in ds.iter_mut().enumerate() {
                    if let Some(v) = d.push(self.acc[t]) {
                        ready = true;
                        if let Some(slot) = out.get_mut(t) {
                            *slot = (v * self.gains[t]) as f32;
                        }
                    }
                }
                ready
            }
            Conversion::Interpolate(is) => {
                for (t, it) in is.iter_mut().enumerate() {
                    let [v0, v1] = it.push(self.acc[t]);
                    if let Some(slot) = out.get_mut(t) {
                        *slot = (v0 * self.gains[t]) as f32;
                    }
                    self.queue.push((v1 * self.gains[t]) as f32);
                }
                true
            }
            Conversion::Resample(r) => {
                let (gains, queue) = (&self.gains, &mut self.queue);
                r.push(&self.acc, |frame| queue.extend(frame.iter().zip(gains).map(|(v, g)| (v * g) as f32)));
                self.pull(out)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{DischargeSample, DischargeSource, Impact, TurboSource};

    const FS: f64 = 96_000.0;

    fn quiet() -> AcousticOptions {
        AcousticOptions {
            ground: false,
            absorption: false,
            jet: JetOptions {
                enabled: false,
                ..JetOptions::default()
            },
            structure: StructureOptions {
                enabled: false,
                ..StructureOptions::default()
            },
            impacts: false,
            ..AcousticOptions::default()
        }
    }

    fn layout(mouth: [f64; 3], cyl: bool) -> SourceLayout {
        SourceLayout {
            mouths: vec![("exhaust".into(), mouth)],
            cylinders: if cyl { vec![[0.0; 3]] } else { vec![] },
            bores: if cyl { vec![0.08] } else { vec![] },
            turbos: vec![],
            discharges: vec![],
            shells: vec![],
        }
    }

    fn track_index(r: &PhysicalRenderer, n: &str) -> usize {
        r.track_names().iter().position(|x| x == n).unwrap()
    }

    /// Runs `steps` frames, returns the 48 kHz samples of `track`.
    fn run(
        r: &mut PhysicalRenderer,
        track: &str,
        steps: usize,
        mut f: impl FnMut(usize, &mut AcousticFrame),
    ) -> Vec<f64> {
        let ti = track_index(r, track);
        let mut out = vec![0.0f32; r.track_names().len()];
        let mut v = Vec::new();
        let mut fr = AcousticFrame::default();
        for n in 0..steps {
            fr.impacts.clear();
            f(n, &mut fr);
            if r.push(&fr, &mut out) {
                v.push(f64::from(out[ti]));
            }
        }
        v
    }

    fn amp_at(x: &[f64], f: f64, fs: f64) -> f64 {
        let (mut c, mut s) = (0.0, 0.0);
        for (q, v) in x.iter().enumerate() {
            let ph = 2.0 * PI * f * q as f64 / fs;
            c += v * ph.cos();
            s += v * ph.sin();
        }
        2.0 * (c * c + s * s).sqrt() / x.len() as f64
    }

    #[test]
    fn ground_interference_minimum() {
        let (d, hs, hm) = (3.0, 0.3, 1.2);
        let mut o = quiet();
        o.ground = true;
        o.ground_z = 0.0;
        o.mic = [d, 0.0, hm];
        let r1 = (d * d + (hm - hs).powi(2)).sqrt();
        let r2 = (d * d + (hm + hs).powi(2)).sqrt();
        let a0 = speed_of_sound(o.ambient_t);
        let f_expected = a0 / (2.0 * (r2 - r1));
        let mut best = (f64::MAX, 0.0);
        let mut f = f_expected - 100.0;
        while f <= f_expected + 100.0 {
            let mut r = PhysicalRenderer::new(&layout([0.0, 0.0, hs], false), FS, o.clone()).unwrap();
            let w = 2.0 * PI * f;
            let v = run(&mut r, "exhaust", (0.3 * FS) as usize, |n, fr| {
                fr.mouths = vec![MouthSample {
                    mdot_out: 1e-3 * (w * n as f64 / FS).sin(),
                    ..Default::default()
                }];
            });
            let a = amp_at(&v[v.len() - 9600..], f, 48_000.0) / f;
            if a < best.0 {
                best = (a, f);
            }
            f += 5.0;
        }
        assert!(
            (best.1 - f_expected).abs() / f_expected < 0.02,
            "minimum at {} Hz, expected {f_expected}",
            best.1
        );
    }

    #[test]
    fn absorption_iso9613_reference_values() {
        // ISO 9613-1 table, 20 C, 70 % RH: about 5 dB/km at 1 kHz and about 28 dB/km at 4 kHz.
        let a1 = atmospheric_absorption_db_per_m(1000.0, 293.15, 101_325.0, 70.0) * 1000.0;
        let a4 = atmospheric_absorption_db_per_m(4000.0, 293.15, 101_325.0, 70.0) * 1000.0;
        assert!((3.0..7.0).contains(&a1), "{a1}");
        assert!((20.0..36.0).contains(&a4), "{a4}");
    }

    #[test]
    fn absorption_reduces_far_high_frequencies() {
        let mut o = quiet();
        o.mic = [50.0, 0.0, 0.0];
        let measure = |abs: bool| {
            let mut oo = o.clone();
            oo.absorption = abs;
            let mut r = PhysicalRenderer::new(&layout([0.0; 3], false), FS, oo).unwrap();
            let w = 2.0 * PI * 8000.0;
            let v = run(&mut r, "exhaust", (0.5 * FS) as usize, |n, fr| {
                fr.mouths = vec![MouthSample {
                    mdot_out: 1e-3 * (w * n as f64 / FS).sin(),
                    ..Default::default()
                }];
            });
            amp_at(&v[v.len() - 9600..], 8000.0, 48_000.0)
        };
        let ratio_db = 20.0 * (measure(true) / measure(false)).log10();
        assert!(ratio_db < -3.0 && ratio_db > -40.0, "{ratio_db}");
    }

    fn jet_frame(u: f64, rho: f64, d: f64) -> MouthSample {
        MouthSample {
            mdot_out: 0.0,
            velocity: u,
            density: rho,
            temperature: 300.0,
            diameter: d,
        }
    }

    fn jet_run(seed: u64, u: f64, secs: f64) -> Vec<f64> {
        let mut o = quiet();
        o.jet.enabled = true;
        o.jet.seed = seed;
        o.monopole = false;
        o.mic = [2.0, 0.0, 0.0];
        let mut r = PhysicalRenderer::new(&layout([0.0; 3], false), FS, o).unwrap();
        run(&mut r, "jet", (secs * FS) as usize, |_, fr| {
            fr.mouths = vec![jet_frame(u, 1.2, 0.05)];
        })
    }

    #[test]
    fn jet_level_matches_lighthill() {
        let (u, rho, d) = (60.0, 1.2, 0.05);
        let o = quiet();
        let a0 = speed_of_sound(o.ambient_t);
        let rho0 = o.ambient_p / (AIR_GAS_CONSTANT * o.ambient_t);
        let w = lighthill_power(5e-5, 1e-2, rho, u, d, a0);
        let target = (rho0 * a0 * w / (4.0 * PI * 4.0)).sqrt();
        let v = jet_run(7, u, 2.0);
        let v = &v[4800..];
        let rms = (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        assert!((rms / target - 1.0).abs() < 0.1, "rms {rms}, target {target}");
    }

    #[test]
    fn jet_spectrum_peaks_at_strouhal_frequency() {
        let (u, d) = (60.0, 0.05);
        let v = jet_run(11, u, 12.0);
        let f_expected = 0.25 * u / d;
        let seg = 4096;
        let freqs: Vec<f64> = (0..100).map(|i| 40.0 + 20.0 * i as f64).collect();
        let mut psd = vec![0.0; freqs.len()];
        let mut nseg = 0;
        for chunk in v.chunks_exact(seg) {
            for (k, f) in freqs.iter().enumerate() {
                let (mut c, mut s) = (0.0, 0.0);
                for (n, x) in chunk.iter().enumerate() {
                    let w = 0.5 - 0.5 * (2.0 * PI * n as f64 / seg as f64).cos();
                    let ph = 2.0 * PI * f * n as f64 / 48_000.0;
                    c += w * x * ph.cos();
                    s += w * x * ph.sin();
                }
                psd[k] += c * c + s * s;
            }
            nseg += 1;
        }
        assert!(nseg > 100);
        let sm: Vec<f64> = (1..psd.len() - 1)
            .map(|k| psd[k - 1] + psd[k] + psd[k + 1])
            .collect();
        let kmax = sm
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.partial_cmp(b.1).unwrap())
            .unwrap()
            .0;
        let f_peak = freqs[kmax + 1];
        assert!(
            (f_peak / f_expected - 1.0).abs() < 0.2,
            "peak {f_peak}, expected {f_expected}"
        );
    }

    #[test]
    fn jet_zero_for_inflow_and_deterministic() {
        for u in [0.0, -30.0] {
            let v = jet_run(3, u, 0.2);
            assert!(v.iter().all(|x| *x == 0.0));
        }
        assert_eq!(jet_run(5, 40.0, 0.3), jet_run(5, 40.0, 0.3));
        assert_ne!(jet_run(5, 40.0, 0.3), jet_run(6, 40.0, 0.3));
    }

    fn structure_opts() -> AcousticOptions {
        let mut o = quiet();
        o.structure.enabled = true;
        o.impacts = true;
        o.monopole = false;
        o.mic = [1.0, 0.0, 0.0];
        o.structure.modes = vec![
            ModeSpec {
                freq_hz: 800.0,
                zeta: 0.03,
                attenuation_db: 100.0,
            },
            ModeSpec {
                freq_hz: 1500.0,
                zeta: 0.03,
                attenuation_db: 100.0,
            },
        ];
        o
    }

    #[test]
    fn structure_resonates_and_rejects_static_pressure() {
        let amp_for = |f: f64| {
            let mut r = PhysicalRenderer::new(&layout([5.0; 3], true), FS, structure_opts()).unwrap();
            let w = 2.0 * PI * f;
            let v = run(&mut r, "structure", (0.3 * FS) as usize, |n, fr| {
                fr.cylinder_pressure = vec![1.0e5 * (w * n as f64 / FS).sin()];
                fr.mouths = vec![MouthSample::default()];
            });
            amp_at(&v[v.len() - 9600..], f, 48_000.0)
        };
        let on = amp_for(1500.0);
        let off = amp_for(1100.0);
        let expected = 1.0e5 * 1e-5; // 100 dB attenuation, area ratio 1 for 80 mm bore, 1 m
        assert!((on / expected - 1.0).abs() < 0.05, "{on} vs {expected}");
        assert!(on > 8.0 * off, "on {on}, off {off}");

        let mut r = PhysicalRenderer::new(&layout([5.0; 3], true), FS, structure_opts()).unwrap();
        let v = run(&mut r, "structure", (0.5 * FS) as usize, |_, fr| {
            fr.cylinder_pressure = vec![5.0e6];
            fr.mouths = vec![MouthSample::default()];
        });
        let tail = v[v.len() - 4800..]
            .iter()
            .fold(0.0f64, |m, x| m.max(x.abs()));
        assert!(tail < 1e-9, "static response {tail}");
    }

    #[test]
    fn impact_rings_at_modes_with_quadratic_energy() {
        let energy = |mv_scale: f64| {
            let mut r = PhysicalRenderer::new(&layout([5.0; 3], true), FS, structure_opts()).unwrap();
            run(&mut r, "mechanical", (0.1 * FS) as usize, |n, fr| {
                fr.cylinder_pressure = vec![0.0];
                fr.mouths = vec![MouthSample::default()];
                if n == 1000 {
                    fr.impacts.push(Impact {
                        kind: ImpactKind::ValveSeat,
                        cylinder: 0,
                        mass: 0.005 * mv_scale,
                        velocity: 0.5,
                        fraction: 0.37,
                    });
                }
            })
        };
        let v1 = energy(1.0);
        let v2 = energy(2.0);
        let e = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>();
        assert!((e(&v2) / e(&v1) - 4.0).abs() < 0.01);
        assert!(e(&v1) > 0.0);
        // Decaying response: first 10 ms after the hit carry more than a later 10 ms.
        let a = &v1[500..980];
        let b = &v1[1500..1980];
        assert!(e(a) > 5.0 * e(b), "{} {}", e(a), e(b));
        // Spectral content at the mode frequency far above the off-mode one.
        let seg = &v1[500..2500];
        assert!(amp_at(seg, 1500.0, 48_000.0) > 5.0 * amp_at(seg, 1150.0, 48_000.0));
    }

    #[test]
    fn absorber_is_stable_at_every_rate() {
        // Short paths give a cut-off above Nyquist: the filter must bypass, not blow up.
        let o = AcousticOptions::default();
        for fs in [48_000.0, 96_000.0, 192_000.0] {
            for r in [0.5, 2.0, 10.0, 100.0] {
                let mut a = Absorber::new(fs, r, &o);
                let mut y = 0.0;
                for n in 0..10_000 {
                    y = a.process(if n % 2 == 0 { 1.0 } else { -1.0 }, true);
                }
                assert!(y.is_finite() && y.abs() <= 1.0 + 1e-9, "fs {fs} r {r}: {y}");
            }
        }
    }

    #[test]
    fn rejects_bad_rate() {
        assert!(PhysicalRenderer::new(&layout([0.0; 3], false), 4_000.0, quiet()).is_err());
        assert!(PhysicalRenderer::new(&layout([0.0; 3], false), 1e6, quiet()).is_err());
        assert!(PhysicalRenderer::new(&layout([0.0; 3], false), f64::NAN, quiet()).is_err());
    }

    #[test]
    fn any_rate_delivers_48_khz() {
        for fs in [16_000.0, 24_000.0, 30_000.0, 48_000.0, 72_000.0, 96_000.0, 150_000.0] {
            let mut r = PhysicalRenderer::new(&layout([0.0; 3], false), fs, quiet()).unwrap();
            let mut out = vec![0.0f32; r.track_names().len()];
            let frame = AcousticFrame::default();
            let mut n = 0usize;
            for _ in 0..fs as usize {
                if r.push(&frame, &mut out) {
                    n += 1;
                }
                while r.pull(&mut out) {
                    n += 1;
                }
            }
            // One second of input gives one second of output, less the converter latency (< 10 ms).
            assert!((47_500..=48_000).contains(&n), "{fs}: {n} frames");
        }
    }

    #[test]
    fn blow_off_mouth_uses_its_own_voice() {
        // A mouth flow oscillating at 2 kHz (massless valve against its ducts) is not heard; the discharge is.
        let mut lay = layout([1.0, 0.0, 0.0], false);
        lay.mouths.push(("blowoff".into(), [0.3, 0.2, 0.3]));
        lay.discharges = vec![DischargeSource { mouth: 1, diameter: 0.028, outlet_length: 0.06, intake: [0.3, 0.4, 0.4] }];
        let rms = |opening: f64| {
            let mut o = quiet();
            o.jet.enabled = true;
            let mut r = PhysicalRenderer::new(&lay, FS, o).unwrap();
            let v = run(&mut r, "blowoff", 40_000, |n, fr| {
                let m = 0.2 * (2.0 * PI * 2000.0 * n as f64 / FS).sin();
                fr.mouths = vec![MouthSample::default(), MouthSample { mdot_out: m, velocity: 0.0, density: 1.2, temperature: 330.0, diameter: 0.032 }];
                fr.discharges = vec![DischargeSample { kind: Default::default(), opening, pressure: 1.8e5, temperature: 330.0 }];
            });
            (v[10_000..].iter().map(|x| x * x).sum::<f64>() / (v.len() - 10_000) as f64).sqrt()
        };
        let (closed, open) = (rms(0.0), rms(1.0));
        assert!(closed < 0.05, "{closed}");
        assert!((1.0..5.0).contains(&open), "{open}");
    }

    #[test]
    fn flutter_goes_to_the_blow_off_track_or_to_the_turbo_track() {
        let turbo = TurboSource { blades: 12.0, tip_diameter: 0.06, inducer_diameter: 0.044, position: [0.3, 0.4, 0.4] };
        let mut lay = layout([1.0, 0.0, 0.0], false);
        lay.turbos = vec![turbo];
        let r = PhysicalRenderer::new(&lay, FS, quiet()).unwrap();
        assert_eq!(r.turbos[0].flutter.track, track_index(&r, TURBO_TRACK));
        lay.mouths.push(("blowoff".into(), [0.3, 0.2, 0.3]));
        lay.discharges = vec![DischargeSource { mouth: 1, diameter: 0.028, outlet_length: 0.06, intake: [0.3, 0.4, 0.4] }];
        let r = PhysicalRenderer::new(&lay, FS, quiet()).unwrap();
        assert_eq!(r.turbos[0].flutter.track, track_index(&r, "blowoff"));
    }

    #[test]
    fn exhaust_walls_have_their_track_and_ring_at_every_rate() {
        for fs in [20_000.0, 48_000.0, 96_000.0, 192_000.0] {
            let mut l = layout([1.0, 0.0, 0.0], false);
            assert!(!PhysicalRenderer::new(&l, fs, quiet()).unwrap().track_names().contains(&SHELL_TRACK.to_string()));
            l.shells = vec![crate::model::ShellSource { length: 0.1, diameter_left: 0.11, diameter_right: 0.11, thickness: 1.0e-3, young: 200.0e9, density: 7832.0, position: [1.0, 0.0, 0.0] }];
            let mut r = PhysicalRenderer::new(&l, fs, quiet()).unwrap();
            let i = track_index(&r, SHELL_TRACK);
            let mut out = vec![0.0f32; r.track_names().len()];
            let (mut still, mut struck) = (0.0f32, 0.0f32);
            let steps = (0.4 * fs) as usize;
            for n in 0..steps {
                // Steady, then one pressure pulse of 1 ms.
                let t = n as f64 / fs;
                let p = if (0.2..0.201).contains(&t) { 2.0e5 } else { 1.0e5 };
                let frame = AcousticFrame { shell_pressure: vec![p], ..AcousticFrame::default() };
                let mut ready = r.push(&frame, &mut out);
                while ready {
                    assert!(out[i].is_finite());
                    let peak = if t < 0.19 { &mut still } else { &mut struck };
                    *peak = peak.max(out[i].abs());
                    ready = r.pull(&mut out);
                }
            }
            assert!(still == 0.0 && struck > 0.0, "{fs}: {still} {struck}");
        }
    }

    #[test]
    fn track_names_and_runtime_setters() {
        let mut r = PhysicalRenderer::new(&layout([0.0; 3], true), FS, quiet()).unwrap();
        assert_eq!(
            r.track_names(),
            vec!["exhaust", "jet", "structure", "mechanical"]
        );
        r.set_track_gain("jet", 0.5).unwrap();
        assert!(r.set_track_gain("nope", 1.0).is_err());
        r.set_ground_enabled(true);
        r.set_jet_enabled(true);
    }
}
