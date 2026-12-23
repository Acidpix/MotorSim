//! MotorSim desktop application (milestone 4). Owner of this file: app agent.
#![allow(dead_code)] // skeleton: modules are wired by the app agent

use eframe::egui;

mod bench;
mod plots;
mod spectrum;
mod view2d;

fn main() -> eframe::Result<()> {
    eframe::run_simple_native("MotorSim", eframe::NativeOptions::default(), |ctx, _frame| {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("MotorSim");
        });
    })
}
