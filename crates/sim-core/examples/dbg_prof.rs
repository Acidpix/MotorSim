use sim_core::engine::{Engine, EngineConfig};
fn main() {
    let mut cfg = EngineConfig::load(std::env::args().nth(1).unwrap()).unwrap();
    cfg.threads = std::env::args().nth(2).map(|s| s.parse().unwrap()).unwrap_or(0);
    let t = std::time::Instant::now();
    let mut e = Engine::new(cfg, 4000.0 * std::f64::consts::TAU / 60.0).unwrap();
    let build = t.elapsed().as_secs_f64();
    let cells: usize = e.ducts.as_ref().unwrap().pipes.iter().map(|p| p.n_cells()).sum();
    for _ in 0..2000 { e.step().unwrap(); }
    let n = 10000; let t = std::time::Instant::now();
    for _ in 0..n { e.step().unwrap(); }
    let tot = t.elapsed().as_secs_f64()/n as f64*1e6;
    println!("{} cyl, {cells} cells, {} threads, build {build:.2} s: {tot:.1} µs/step (x{:.2} real time)", e.n_cylinders(), e.ducts.as_ref().unwrap().threads(), 1e6/48000.0/tot);
}
