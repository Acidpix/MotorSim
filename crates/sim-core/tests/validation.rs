//! Comparison with a real engine: a few of the points measured by the EPA (architecture §39, `validation/README.md`). The
//! program `examples/validation.rs` compares all of them.

#[allow(dead_code)]
#[path = "../examples/validation.rs"]
mod validation;

/// Points from 1650 to 4500 rpm, away from the 1750 rpm points used to identify the cams and the flame speed: air flow,
/// torque and consumption stay as close to the measurements as when the model was compared with the whole map.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn measured_points_of_a_real_engine() {
    let points = validation::read_points();
    let toml = validation::engine();
    let near = |rpm: f64, bmep: f64| points.iter().min_by(|a, b| {
        let d = |p: &validation::Point| ((p.rpm - rpm) / 100.0).abs() + (p.bmep - bmep).abs();
        d(a).total_cmp(&d(b))
    });
    let picked = [(1650.0, 7.5), (2000.0, 8.2), (2500.0, 5.0), (3500.0, 6.3), (4000.0, 7.5), (4500.0, 8.8)].map(|(n, b)| near(n, b).unwrap());
    std::thread::scope(|s| {
        for p in picked {
            let toml = &toml;
            s.spawn(move || {
                let o = validation::run(p, toml, &[]).unwrap();
                let dev = [o.air / p.air, o.bmep / p.bmep, o.bsfc / p.bsfc].map(|r| 100.0 * (r - 1.0));
                println!("{:.0} rpm, {:.2} bar: air {:+.1} %, BMEP {:+.1} %, BSFC {:+.1} %", p.rpm, p.bmep, dev[0], dev[1], dev[2]);
                assert!(dev[0].abs() < 9.0 && dev[1].abs() < 13.0 && dev[2].abs() < 8.0, "{:.0} rpm, {:.2} bar: {dev:.1?} %", p.rpm, p.bmep);
            });
        }
    });
}
