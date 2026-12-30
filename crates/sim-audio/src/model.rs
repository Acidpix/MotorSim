//! Interface between a simulation model and the audio side (architecture §8, §13.2).
//!
//! The simulation produces, at every internal step (rate N·48 kHz), one [`AcousticFrame`]: physical
//! quantities only (mass flows and jet state at each open pipe end, cylinder pressures, mechanical
//! impacts). A [`FrameRenderer`] turns the frames into sound pressure at the microphone; the real-time
//! runtime drives any [`SimModel`] on its own thread.
//!
//! No audio is ever produced by the model itself: every sample is computed from these quantities.

use sim_core::engine::ducts::Discharge;

/// State of the gas leaving one open pipe end during one internal step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MouthSample {
    /// Mass flow out of the duct into the atmosphere, kg/s (negative when air is drawn in).
    pub mdot_out: f64,
    /// Mean axial velocity at the mouth, m/s (positive outward).
    pub velocity: f64,
    /// Gas density at the mouth, kg/m³.
    pub density: f64,
    /// Gas temperature at the mouth, K.
    pub temperature: f64,
    /// Mouth diameter, m.
    pub diameter: f64,
}

/// Kind of mechanical impact (structure-borne noise sources, architecture §13.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImpactKind {
    /// A valve landing on its seat.
    ValveSeat,
    /// Piston slap (side force reversal).
    PistonSlap,
}

/// One mechanical impact that happened during the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Impact {
    /// Impact kind.
    pub kind: ImpactKind,
    /// Cylinder index.
    pub cylinder: usize,
    /// Moving mass, kg.
    pub mass: f64,
    /// Normal impact velocity, m/s.
    pub velocity: f64,
    /// Instant within the step as a fraction of the step, in [0, 1).
    pub fraction: f64,
}

/// Static description of the acoustic sources of a model (positions in m, crankshaft-centred frame).
#[derive(Debug, Clone, PartialEq)]
pub struct SourceLayout {
    /// Track name and position of each mouth, in the order of [`AcousticFrame::mouths`].
    pub mouths: Vec<(String, [f64; 3])>,
    /// Position of each cylinder (structure-borne radiation centre), m.
    pub cylinders: Vec<[f64; 3]>,
    /// Bore of each cylinder, m (piston area for the gas force).
    pub bores: Vec<f64>,
    /// Turbochargers, in the order of [`AcousticFrame::turbos`].
    pub turbos: Vec<TurboSource>,
    /// Blow-off valves with a mouth of their own, in the order of [`AcousticFrame::discharges`].
    pub discharges: Vec<DischargeSource>,
    /// Exhaust ducts whose sheet metal rings (two-strokes), in the order of [`AcousticFrame::shell_pressure`].
    pub shells: Vec<ShellSource>,
}

/// Thin wall of an exhaust duct as a sound source.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellSource {
    /// Length, m.
    pub length: f64,
    /// Diameter at each end, m.
    pub diameter_left: f64,
    /// See `diameter_left`.
    pub diameter_right: f64,
    /// Wall thickness, m.
    pub thickness: f64,
    /// Young's modulus of the wall, Pa.
    pub young: f64,
    /// Density of the wall, kg/m³.
    pub density: f64,
    /// Where it is heard, m.
    pub position: [f64; 3],
}

/// Compressor of a turbocharger as a sound source.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurboSource {
    /// Blades at the exit, main and splitter.
    pub blades: f64,
    /// Exit diameter of the wheel, m.
    pub tip_diameter: f64,
    /// Inlet diameter of the wheel, m.
    pub inducer_diameter: f64,
    /// Where it is heard (intake mouth), m.
    pub position: [f64; 3],
}

/// State of a turbocharger during one step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TurboSample {
    /// Shaft speed, rad/s.
    pub omega: f64,
    /// Compressor mass flow, kg/s (negative in surge).
    pub mdot: f64,
    /// Compressor pressure ratio.
    pub pressure_ratio: f64,
}

/// Blow-off valve as a sound source.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DischargeSource {
    /// Its mouth, index in [`SourceLayout::mouths`].
    pub mouth: usize,
    /// Valve diameter, m.
    pub diameter: f64,
    /// Length of the pipe from the valve to the mouth, m.
    pub outlet_length: f64,
    /// Where a recirculated discharge is heard (intake mouth), m.
    pub intake: [f64; 3],
}

/// State of a blow-off valve during one step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DischargeSample {
    /// Where the gas goes.
    pub kind: Discharge,
    /// Opening, 0 to 1.
    pub opening: f64,
    /// Pressure in front of the valve, Pa.
    pub pressure: f64,
    /// Temperature in front of the valve, K.
    pub temperature: f64,
}

/// Physical quantities of one internal step.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct AcousticFrame {
    /// One sample per mouth, in the order of [`SourceLayout::mouths`].
    pub mouths: Vec<MouthSample>,
    /// Gas pressure in each cylinder, Pa.
    pub cylinder_pressure: Vec<f64>,
    /// Impacts during this step (usually empty).
    pub impacts: Vec<Impact>,
    /// Crank speed, rad/s (for speed-dependent models such as order tracking in the UI).
    pub omega: f64,
    /// Turbochargers, in the order of [`SourceLayout::turbos`].
    pub turbos: Vec<TurboSample>,
    /// Blow-off valves, in the order of [`SourceLayout::discharges`].
    pub discharges: Vec<DischargeSample>,
    /// Gas pressure at mid length of each duct of [`SourceLayout::shells`], Pa (empty on a still engine).
    pub shell_pressure: Vec<f64>,
}

/// Turns acoustic frames into microphone pressure.
pub trait FrameRenderer: Send {
    /// Number of output tracks.
    fn track_names(&self) -> Vec<String>;
    /// Consumes one frame at the internal rate. When an output sample (48 kHz) becomes available,
    /// writes the pressure of each track (Pa, after per-track gain) into `out` and returns `true`.
    fn push(&mut self, frame: &AcousticFrame, out: &mut [f32]) -> bool;
    /// Further output sample produced by the last `push`, if any (renderers running below 48 kHz
    /// produce more than one output sample per frame); call until it returns `false`.
    fn pull(&mut self, _out: &mut [f32]) -> bool {
        false
    }
    /// Internal rate the renderer was built for, Hz (`None` if it does not depend on it). The
    /// runtime refuses to pair it with a model of another rate: frames would be read at the wrong
    /// rate and the sound played too slow (low) or too fast (high).
    fn internal_rate_hz(&self) -> Option<f64> {
        None
    }
}

/// Whether a renderer built for `renderer_rate` Hz can render a model stepping every `dt` s.
pub fn rates_match(renderer_rate: Option<f64>, dt: f64) -> bool {
    renderer_rate.is_none_or(|fs| (fs * dt - 1.0).abs() < 1e-9)
}

/// Commands sent from the UI to the simulation thread. Values are SI.
#[derive(Debug, Clone, PartialEq)]
pub enum ModelCommand {
    /// Throttle opening, 0..1.
    Throttle(f64),
    /// Spark advance, rad before TDC.
    Advance(f64),
    /// Engage (true) or release (false) the starter.
    Starter(bool),
    /// Ignition on/off.
    Ignition(bool),
    /// Hold the crank at a speed (dynamometer), rad/s; `None` frees the crank.
    HoldSpeed(Option<f64>),
    /// Interrupts the automatic power-dyno sequence, if one is running.
    StopDyno,
    /// Load on the crankshaft; a vehicle already rolling keeps its speed.
    Load(sim_core::load::Load),
    /// Settings and maps of the control unit; what the engine has learned stays.
    Ecu(Box<sim_core::ecu::EcuConfig>),
    /// Replaces the learned correction map (and clears the current corrections).
    EcuLearned(sim_core::ecu::Map2),
    /// Generic named parameter (applied by the model if it knows it).
    Param(String, f64),
}

/// A simulation that the real-time runtime can drive.
pub trait SimModel: Send + Clone + 'static {
    /// State published to the UI (sent at about 60 Hz).
    type Telemetry: Send + Clone + 'static;
    /// Current telemetry.
    fn telemetry(&self) -> Self::Telemetry;
    /// Internal step, s (1/(N·48 kHz)).
    fn dt(&self) -> f64;
    /// Description of the sources.
    fn layout(&self) -> SourceLayout;
    /// Advances one internal step and fills `frame`.
    fn step(&mut self, frame: &mut AcousticFrame);
    /// Applies a command (at the start of the next step).
    fn command(&mut self, cmd: &ModelCommand);
    /// Unwrapped crank angle, rad (cycle bookkeeping, checkpoints at cycle starts).
    fn crank_angle(&self) -> f64;
    /// Cycle angle, rad (4π for four-stroke, 2π for two-stroke).
    fn cycle_angle(&self) -> f64;
}
