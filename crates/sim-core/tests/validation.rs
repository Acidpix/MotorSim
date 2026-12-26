//! Comparison with real engines measured on a dynamometer: a few points of each (architecture §39, `validation/README.md`).
//! The program `examples/validation.rs` compares all of them.

#[allow(dead_code)]
#[path = "../examples/validation.rs"]
mod validation;

/// Simulates the measured points nearest to `picked` (speed in rpm, BMEP in bar) and checks the deviations of the air flow,
/// the BMEP and the consumption against `limits` (%): the ones found with the whole map, with a margin.
fn compare(engine: &str, picked: &[(f64, f64)], limits: [f64; 3]) {
    let case = validation::Case::load(engine);
    let points = validation::read_points(&case);
    std::thread::scope(|s| {
        for &(rpm, bmep) in picked {
            let distance = |p: &validation::Point| ((p.rpm - rpm) / 100.0).abs() + (p.bmep - bmep).abs();
            let p = points.iter().min_by(|a, b| distance(a).total_cmp(&distance(b))).unwrap();
            let case = &case;
            s.spawn(move || {
                let o = validation::run(case, p, &[], None).unwrap();
                let dev = [o.air / p.air, o.bmep / p.bmep, o.bsfc / p.bsfc].map(|r| 100.0 * (r - 1.0));
                println!("{engine}, {:.0} rpm, {:.2} bar: air {:+.1} %, BMEP {:+.1} %, BSFC {:+.1} %", p.rpm, p.bmep, dev[0], dev[1], dev[2]);
                assert!(dev.iter().zip(&limits).all(|(d, l)| d.abs() < *l), "{engine}, {:.0} rpm, {:.2} bar: {dev:.1?} %", p.rpm, p.bmep);
            });
        }
    });
}

/// Naturally aspirated inline-4, away from the 1750 rpm points used to identify the cams.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn mazda_inline4() {
    compare(validation::MAZDA, &[(1650.0, 7.5), (2000.0, 8.2), (2500.0, 5.0), (3500.0, 6.3), (4000.0, 7.5), (4500.0, 8.8)], [9.0, 13.0, 8.0]);
}

/// V6 whose fired points were not used to set anything.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn gm_v6() {
    compare("epa_v6_4.3l_di", &[(1250.0, 4.0), (2000.0, 9.6), (2500.0, 5.0), (3000.0, 6.2)], [13.0, 26.0, 12.0]);
}

/// Turbocharged inline-4, with the pressures measured around the engine imposed.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn honda_turbo() {
    compare("epa_inline4_1.5l_di_turbo", &[(1750.0, 5.7), (2500.0, 16.0), (4000.0, 13.1), (5000.0, 9.2)], [14.0, 18.0, 9.0]);
}

/// Turbocharged diesel inline-6, without recirculated gas. The angle of half the heat release is measured on this engine.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn bmw_diesel() {
    compare("epa_inline6_3.0l_diesel", &[(1750.0, 21.0), (2250.0, 21.0), (3000.0, 19.9), (4000.0, 15.5)], [8.0, 9.0, 9.0]);
}
