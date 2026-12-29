//! What can be done to the duct network from its drawing (architecture §40): one command, applied to a
//! configuration all or nothing.

use sim_core::engine::config::EngineConfig;
use sim_core::engine::conversion;
use sim_core::engine::ducts::edit::{Ending, Joint};
use sim_core::engine::ducts::{DuctSystem, PortRef};
use sim_core::flow::face::End;
use sim_core::preset::PresetError;
use sim_core::t;

/// A pipe end by the name of its pipe: names stay when elements are added or removed.
pub(crate) type At = (String, End);

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum DuctCommand {
    /// Changes what stands at a joint.
    Joint(At, Joint),
    /// Adds a straight tube beside a pipe end.
    AddTube(At),
    RemoveTube(String),
    /// Adds a side branch.
    Branch(At, Ending),
    /// Changes a mouth into a plug and back.
    Ending(At, Ending),
    /// Moves the first end to the joint or volume of the second.
    Reconnect(At, At),
    /// Makes a pipe a silencer.
    Silence(String),
    /// Adds a silencer after a pipe.
    SilencerAfter(String),
    /// Removes silencer `.0`, with its tube (`.1`).
    RemoveSilencer(usize, bool),
    ThrottlePerCylinder,
    SingleThrottle,
    AddTurbos(usize),
    RemoveTurbos,
    /// Ducts for an engine that has none.
    Create,
}

impl DuctCommand {
    /// Whether the command only rearranges the network: cheap enough to be tried beforehand.
    pub(crate) fn is_cheap(&self) -> bool {
        !matches!(self, Self::ThrottlePerCylinder | Self::SingleThrottle | Self::AddTurbos(_) | Self::RemoveTurbos | Self::Create)
    }
}

fn port(d: &DuctSystem, at: &At) -> Result<PortRef, String> {
    let pipe = d.pipes.iter().position(|p| p.name == at.0).ok_or_else(|| t!("unknown pipe").to_string())?;
    Ok(PortRef { pipe, end: at.1 })
}

/// Runs `f` on the network, at `at` or, with `all`, at its counterpart of every cylinder.
fn each(d: &mut DuctSystem, at: &At, all: bool, n: usize, f: impl Fn(&mut DuctSystem, PortRef) -> Result<(), PresetError>) -> Result<(), String> {
    let p = port(d, at)?;
    d.for_each_cylinder(p, all, n, f).map_err(|e| e.to_string())
}

/// Applies `cmd` (for every cylinder with `all`, where it makes sense). Returns what the user should know about it.
/// On an error the configuration is unchanged.
pub(crate) fn apply(cfg: &mut EngineConfig, cmd: &DuctCommand, all: bool) -> Result<Option<&'static str>, String> {
    let n = cfg.cylinders.len();
    let tune = t!("The maps of the control unit were estimated again: run an automatic calibration.");
    match cmd {
        DuctCommand::Create => return conversion::create_ducts(cfg).map(|()| None),
        DuctCommand::ThrottlePerCylinder => return conversion::set_throttle_layout(cfg, true).map(|redone| redone.then_some(tune)),
        DuctCommand::SingleThrottle => return conversion::set_throttle_layout(cfg, false).map(|redone| redone.then_some(tune)),
        DuctCommand::AddTurbos(count) => {
            conversion::add_turbos(cfg, *count)?;
            return Ok(Some(t!("Turbocharger fitted with the same compression ratio: watch for knock, and run an automatic calibration.")));
        }
        DuctCommand::RemoveTurbos => return conversion::remove_turbos(cfg).map(|()| Some(tune)),
        _ => {}
    }
    let mut d = cfg.ducts.clone().ok_or_else(|| t!("the engine has no ducts").to_string())?;
    let text = |e: PresetError| e.to_string();
    match cmd {
        DuctCommand::Joint(at, to) => each(&mut d, at, all, n, |d, p| d.set_joint(p, *to, n))?,
        DuctCommand::AddTube(at) => each(&mut d, at, all, n, |d, p| d.insert_tube(p, n).map(|_| ()))?,
        DuctCommand::RemoveTube(name) => each(&mut d, &(name.clone(), End::Left), all, n, |d, p| d.remove_tube(p.pipe, n))?,
        DuctCommand::Branch(at, ending) => each(&mut d, at, all, n, |d, p| d.add_branch(p, *ending, n).map(|_| ()))?,
        DuctCommand::Ending(at, ending) => each(&mut d, at, all, n, |d, p| d.set_ending(p, *ending, n))?,
        DuctCommand::Reconnect(at, to) => {
            let (from, to) = (port(&d, at)?, port(&d, to)?);
            d.reconnect(from, to, n).map_err(text)?;
        }
        DuctCommand::Silence(name) => {
            let p = port(&d, &(name.clone(), End::Left))?;
            d.silence_pipe(p.pipe, n).map_err(text)?;
        }
        DuctCommand::SilencerAfter(name) => {
            let p = port(&d, &(name.clone(), End::Left))?;
            d.insert_silencer(p.pipe, n).map_err(text)?;
        }
        DuctCommand::RemoveSilencer(k, core) => d.remove_silencer(*k, *core, n).map_err(text)?,
        DuctCommand::Create | DuctCommand::ThrottlePerCylinder | DuctCommand::SingleThrottle | DuctCommand::AddTurbos(_) | DuctCommand::RemoveTurbos => unreachable!("handled above"),
    }
    cfg.set_ducts(d).map_err(text)?;
    Ok(None)
}
