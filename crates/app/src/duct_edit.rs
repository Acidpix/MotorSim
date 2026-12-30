//! Ready-made changes of the whole duct network (architecture §40): one command, applied all or nothing.

use egui_phosphor::regular as ic;
use sim_core::engine::config::EngineConfig;
use sim_core::engine::conversion;
use sim_core::engine::ducts::DuctLink;
use sim_core::t;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum DuctCommand {
    ThrottlePerCylinder,
    SingleThrottle,
    AddTurbos(usize),
    RemoveTurbos,
    /// Ducts for an engine that has none.
    Create,
}

/// Applies `cmd`. Returns what the user should know about it. On an error the configuration is unchanged.
pub(crate) fn apply(cfg: &mut EngineConfig, cmd: DuctCommand) -> Result<Option<&'static str>, String> {
    let tune = t!("The maps of the control unit were estimated again: run an automatic calibration.");
    let note = match cmd {
        DuctCommand::Create => conversion::create_ducts(cfg).map(|()| None),
        DuctCommand::ThrottlePerCylinder => conversion::set_throttle_layout(cfg, true).map(|redone| redone.then_some(tune)),
        DuctCommand::SingleThrottle => conversion::set_throttle_layout(cfg, false).map(|redone| redone.then_some(tune)),
        DuctCommand::AddTurbos(count) => {
            conversion::add_turbos(cfg, count).map(|()| Some(t!("Turbocharger fitted with the same compression ratio: watch for knock, and run an automatic calibration.")))
        }
        DuctCommand::RemoveTurbos => conversion::remove_turbos(cfg).map(|()| Some(tune)),
    }?;
    // So many parts come and go that the whole is laid out again.
    cfg.duct_places.clear();
    Ok(note)
}

/// The commands that make sense for an engine, with their icon and name.
pub(crate) fn ready_made(cfg: &EngineConfig) -> Vec<(&'static str, &'static str, DuctCommand)> {
    let Some(d) = &cfg.ducts else { return Vec::new() };
    let mut out = Vec::new();
    if d.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. })) {
        out.push((ic::GAUGE, t!("One throttle per cylinder"), DuctCommand::ThrottlePerCylinder));
        out.push((ic::GAUGE, t!("One throttle before the plenum"), DuctCommand::SingleThrottle));
    }
    if d.turbos.is_empty() {
        out.push((ic::FAN, t!("One turbocharger"), DuctCommand::AddTurbos(1)));
        out.push((ic::FAN, t!("Two turbochargers, one per bank"), DuctCommand::AddTurbos(2)));
    } else {
        out.push((ic::TRASH, t!("Remove the turbocharger"), DuctCommand::RemoveTurbos));
    }
    out
}
