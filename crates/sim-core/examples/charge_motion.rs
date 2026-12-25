//! Swirl, tumble and turbulence of presets, with the cascade model and with the algebraic correlation
//! (architecture §38): `cargo run --release -p sim-core --example charge_motion [preset…]`.

use sim_core::engine::{Engine, EngineConfig};

fn main() {
    let mut names: Vec<String> = std::env::args().skip(1).collect();
    if names.is_empty() {
        names = ["single_cylinder_4t_si_ducts", "single_cylinder_4t_diesel", "single_cylinder_2t_125_gp"].map(String::from).to_vec();
    }
    println!("{:<30} {:>5} {:>9} | IMEP bar  10-90 % °  p_max bar | swirl IVC  tumble IVC  peak  u'(TDC)/Sp | knock °", "preset", "rpm", "model");
    std::thread::scope(|s| {
        let jobs: Vec<_> = names.iter().map(|n| s.spawn(move || report(n))).collect();
        jobs.into_iter().for_each(|j| print!("{}", j.join().unwrap()));
    });
}

fn report(name: &str) -> String {
    let text = std::fs::read_to_string(format!("presets/{name}.toml")).expect("run from the repository root");
    let two = name.contains("2t");
    let mut out = String::new();
    for rpm in if two { [8000.0, 12000.0] } else { [1500.0, 3000.0] } {
        for enabled in [false, true] {
            let mut cfg = EngineConfig::from_toml(&text).unwrap();
            (cfg.charge_motion.enabled, cfg.cyclic_variability, cfg.throttle) = (enabled, 0.0, 1.0);
            let omega = rpm * std::f64::consts::TAU / 60.0;
            let sp = cfg.kin.mean_piston_speed(omega);
            let mut e = Engine::new(cfg, omega).unwrap();
            e.set_speed(omega);
            e.record_trace = true;
            let r = e.run_cycles(8).unwrap().unwrap();
            let at = |a: f64| *e.last_trace.iter().min_by(|x, y| (x.angle_deg - a).abs().total_cmp(&(y.angle_deg - a).abs())).unwrap();
            let ivc = at(-130.0);
            let peak = e.last_trace.iter().filter(|t| (-130.0..0.0).contains(&t.angle_deg)).map(|t| t.tumble_ratio).fold(0.0, f64::max);
            let knock = r.knock_angle.map_or("-".into(), |a| format!("{a:.0}"));
            let burn = r.burn_angles[2].zip(r.burn_angles[0]).map_or(f64::NAN, |(b, a)| b - a);
            out += &format!(
                "{name:<30} {rpm:>5} {:>9} | {:>8.2} {burn:>9.1} {:>10.1}  | {:>9.2} {:>10.2} {peak:>7.2} {:>8.2} | {knock}\n",
                if enabled { "cascade" } else { "algebraic" }, r.imep / 1e5, r.p_max / 1e5, ivc.swirl_ratio, ivc.tumble_ratio, at(0.0).u_prime / sp
            );
        }
    }
    out
}
