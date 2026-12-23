//! Lumped thermal network: capacitive nodes, fixed-temperature boundaries, conductances and
//! linearised radiation links (architecture §6.1).
//!
//! # Scheme
//!
//! For every free node *i* with effective capacity C_i = C_i⁰ / k (k = [`ThermalNetwork::set_capacity_scale`]):
//!
//! C_i (T_i^{n+1} − T_i^n) = E_i + Δt Σ_j G_ij (T_j^{n+1} − T_i^{n+1})
//!
//! where E_i is the energy deposited on node *i* since the last step ([`ThermalNetwork::deposit`]),
//! and boundary nodes have a prescribed T_j. This is linearised implicit Euler: unconditionally
//! stable for any Δt. Radiation conductances G_rad = ε σ A (T_s² + T_b²)(T_s + T_b) are evaluated at
//! the start-of-step temperatures (a [S] linearisation; it does not affect the energy balance).
//!
//! The heat flow of every link is computed from the *same* conductance and the *new* temperatures as
//! the one used in the linear system, so the discrete energy balance is exact to round-off:
//! Σ ΔE_stored = Σ deposits − energy_to_boundaries (with k = 1).
//!
//! # Solver
//!
//! The matrix (capacities plus a weighted graph Laplacian) is symmetric positive definite and very
//! sparse: [`ThermalNetwork::step`] solves it matrix-free by conjugate gradients with a Jacobi
//! preconditioner (Saad, *Iterative Methods for Sparse Linear Systems*, 2003, alg. 9.1), warm-started
//! from the current temperatures, to a residual of 1e-14 of the right-hand side: the energy balance
//! stays exact to round-off level. Cost O(links × iterations), a few iterations at the 1 ms engine
//! step, instead of the O(n³) of dense elimination (which [`ThermalNetwork::solve_steady_state`] still
//! uses). No allocation per step (work buffers kept in the network).

use crate::thermal::convection::STEFAN_BOLTZMANN;

/// Index of a node in a [`ThermalNetwork`].
pub type NodeId = usize;
/// Index of a link (conductance or radiation) in a [`ThermalNetwork`].
pub type LinkId = usize;

#[derive(Debug, Clone)]
struct Node {
    name: &'static str,
    /// Unscaled heat capacity, J/K (boundaries: unused).
    capacity: f64,
    /// Temperature, K.
    temperature: f64,
    boundary: bool,
    /// Energy deposited since the last step, J.
    deposit: f64,
}

#[derive(Debug, Clone, Copy)]
enum LinkKind {
    /// Constant (or externally updated) thermal conductance, W/K.
    Conductance(f64),
    /// Radiation between two grey surfaces: area m², emissivity (-).
    Radiation { area: f64, emissivity: f64 },
}

#[derive(Debug, Clone, Copy)]
struct Link {
    a: NodeId,
    b: NodeId,
    kind: LinkKind,
}

/// Lumped thermal network. See the module documentation for the scheme and its guarantees.
#[derive(Debug, Clone)]
pub struct ThermalNetwork {
    nodes: Vec<Node>,
    links: Vec<Link>,
    capacity_scale: f64,
    energy_to_boundaries: f64,
    work: Work,
}

/// Work buffers of the conjugate-gradient step.
#[derive(Debug, Clone, Default)]
struct Work {
    g: Vec<f64>,
    diag: Vec<f64>,
    rhs: Vec<f64>,
    x: Vec<f64>,
    r: Vec<f64>,
    z: Vec<f64>,
    p: Vec<f64>,
    q: Vec<f64>,
}

impl Default for ThermalNetwork {
    fn default() -> Self {
        Self::new()
    }
}

impl ThermalNetwork {
    /// Empty network with capacity scale k = 1.
    pub fn new() -> Self {
        Self { nodes: Vec::new(), links: Vec::new(), capacity_scale: 1.0, energy_to_boundaries: 0.0, work: Work::default() }
    }

    /// Adds a free node of heat capacity `capacity` (J/K, > 0) at initial temperature `t0` (K).
    ///
    /// # Panics
    /// Panics if `capacity` is not strictly positive.
    pub fn add_node(&mut self, name: &'static str, capacity: f64, t0: f64) -> NodeId {
        assert!(capacity > 0.0, "node '{name}': heat capacity must be > 0 (got {capacity})");
        self.nodes.push(Node { name, capacity, temperature: t0, boundary: false, deposit: 0.0 });
        self.nodes.len() - 1
    }

    /// Adds a boundary node held at a fixed temperature `temperature` (K). It absorbs energy without
    /// changing temperature; the cumulative energy received is reported by
    /// [`energy_to_boundaries`](Self::energy_to_boundaries).
    pub fn add_boundary(&mut self, name: &'static str, temperature: f64) -> NodeId {
        self.nodes.push(Node { name, capacity: f64::INFINITY, temperature, boundary: true, deposit: 0.0 });
        self.nodes.len() - 1
    }

    /// Adds a conductance `g` (W/K ≥ 0) between nodes `a` and `b`.
    pub fn add_conductance(&mut self, a: NodeId, b: NodeId, g: f64) -> LinkId {
        assert!(g >= 0.0, "conductance must be >= 0");
        self.links.push(Link { a, b, kind: LinkKind::Conductance(g) });
        self.links.len() - 1
    }

    /// Replaces the value of a conductance link created by [`add_conductance`](Self::add_conductance).
    ///
    /// # Panics
    /// Panics if `link` is a radiation link or `g` is negative.
    pub fn set_conductance(&mut self, link: LinkId, g: f64) {
        assert!(g >= 0.0, "conductance must be >= 0");
        match &mut self.links[link].kind {
            LinkKind::Conductance(value) => *value = g,
            LinkKind::Radiation { .. } => panic!("link {link} is a radiation link"),
        }
    }

    /// Adds grey-body radiation between `node` and `boundary` (area m², emissivity -). The
    /// conductance is σ ε A (T_s² + T_b²)(T_s + T_b), evaluated at the start of each step
    /// with σ = 5.670374419·10⁻⁸ W/(m²·K⁴) (CODATA 2018).
    pub fn add_radiation(&mut self, node: NodeId, boundary: NodeId, area: f64, emissivity: f64) -> LinkId {
        self.links.push(Link { a: node, b: boundary, kind: LinkKind::Radiation { area, emissivity } });
        self.links.len() - 1
    }

    /// Records `energy` (J, may be negative) received by `node` from the gas or any external source
    /// since the last step. The energy is applied in the next [`step`](Self::step).
    /// Deposits on a boundary node are counted directly in [`energy_to_boundaries`](Self::energy_to_boundaries).
    pub fn deposit(&mut self, node: NodeId, energy: f64) {
        if self.nodes[node].boundary {
            self.energy_to_boundaries += energy;
        } else {
            self.nodes[node].deposit += energy;
        }
    }

    /// Advances all free nodes by `dt` seconds (linearised implicit Euler) and consumes the deposits.
    ///
    /// # Panics
    /// Panics if `dt` is not strictly positive.
    pub fn step(&mut self, dt: f64) {
        assert!(dt > 0.0, "dt must be > 0");
        let n = self.nodes.len();
        let mut w = std::mem::take(&mut self.work);
        for v in [&mut w.diag, &mut w.rhs, &mut w.x, &mut w.r, &mut w.z, &mut w.p, &mut w.q] {
            v.clear();
            v.resize(n, 0.0);
        }
        w.g.clear();
        for l in &self.links {
            w.g.push(self.link_conductance_now(l));
        }
        let inv_k = 1.0 / self.capacity_scale;
        for (i, nd) in self.nodes.iter().enumerate() {
            w.x[i] = nd.temperature;
            if !nd.boundary {
                let c = nd.capacity * inv_k;
                w.diag[i] = c;
                w.rhs[i] = c * nd.temperature + nd.deposit;
            }
        }
        for (l, &gl) in self.links.iter().zip(&w.g) {
            let gdt = gl * dt;
            let (ba, bb) = (self.nodes[l.a].boundary, self.nodes[l.b].boundary);
            if !ba {
                w.diag[l.a] += gdt;
                if bb {
                    w.rhs[l.a] += gdt * self.nodes[l.b].temperature;
                }
            }
            if !bb {
                w.diag[l.b] += gdt;
                if ba {
                    w.rhs[l.b] += gdt * self.nodes[l.a].temperature;
                }
            }
        }
        // y = A·v over the free nodes (boundary entries of y are zero).
        let matvec = |nodes: &[Node], links: &[Link], g: &[f64], diag: &[f64], v: &[f64], y: &mut [f64]| {
            for i in 0..v.len() {
                y[i] = if nodes[i].boundary { 0.0 } else { diag[i] * v[i] };
            }
            for (l, &gl) in links.iter().zip(g) {
                if !nodes[l.a].boundary && !nodes[l.b].boundary {
                    let gdt = gl * dt;
                    y[l.a] -= gdt * v[l.b];
                    y[l.b] -= gdt * v[l.a];
                }
            }
        };
        matvec(&self.nodes, &self.links, &w.g, &w.diag, &w.x, &mut w.q);
        let mut rr0 = 0.0;
        for i in 0..n {
            if !self.nodes[i].boundary {
                w.r[i] = w.rhs[i] - w.q[i];
                rr0 += w.rhs[i] * w.rhs[i];
            }
        }
        let tol2 = 1e-28 * rr0;
        let mut rz = 0.0;
        for i in 0..n {
            if !self.nodes[i].boundary {
                w.z[i] = w.r[i] / w.diag[i];
                w.p[i] = w.z[i];
                rz += w.r[i] * w.z[i];
            }
        }
        for _ in 0..10 * n.max(10) {
            let rr: f64 = w.r.iter().map(|v| v * v).sum();
            if rr <= tol2 {
                break;
            }
            matvec(&self.nodes, &self.links, &w.g, &w.diag, &w.p, &mut w.q);
            let pq: f64 = w.p.iter().zip(&w.q).map(|(a, b)| a * b).sum();
            if pq <= 0.0 {
                break;
            }
            let alpha = rz / pq;
            for i in 0..n {
                w.x[i] += alpha * w.p[i];
                w.r[i] -= alpha * w.q[i];
            }
            let mut rz_new = 0.0;
            for i in 0..n {
                if !self.nodes[i].boundary {
                    w.z[i] = w.r[i] / w.diag[i];
                    rz_new += w.r[i] * w.z[i];
                }
            }
            let beta = rz_new / rz;
            rz = rz_new;
            for i in 0..n {
                w.p[i] = w.z[i] + beta * w.p[i];
            }
        }
        for (i, nd) in self.nodes.iter_mut().enumerate() {
            if !nd.boundary {
                nd.temperature = w.x[i];
                nd.deposit = 0.0;
            }
        }
        let g = std::mem::take(&mut w.g);
        // Energy flowing from free nodes into boundaries, with the same conductances and new temperatures.
        for (link, &gl) in self.links.iter().zip(&g) {
            match (self.nodes[link.a].boundary, self.nodes[link.b].boundary) {
                (false, true) => {
                    self.energy_to_boundaries +=
                        dt * gl * (self.nodes[link.a].temperature - self.nodes[link.b].temperature);
                }
                (true, false) => {
                    self.energy_to_boundaries +=
                        dt * gl * (self.nodes[link.b].temperature - self.nodes[link.a].temperature);
                }
                _ => {}
            }
        }
        w.g = g;
        self.work = w;
    }

    /// Heat capacity of `node` divided by the capacity scale, J/K (infinite for a boundary).
    pub fn effective_capacity(&self, node: NodeId) -> f64 {
        self.nodes[node].capacity / self.capacity_scale
    }

    /// Temperature of `node`, K.
    pub fn temperature(&self, node: NodeId) -> f64 {
        self.nodes[node].temperature
    }

    /// Sets the temperature of a free node (K), e.g. for a hot start.
    ///
    /// # Panics
    /// Panics if `node` is a boundary (use [`set_boundary_temperature`](Self::set_boundary_temperature)).
    pub fn set_temperature(&mut self, node: NodeId, t: f64) {
        assert!(!self.nodes[node].boundary, "use set_boundary_temperature for boundary nodes");
        self.nodes[node].temperature = t;
    }

    /// Sets the fixed temperature of a boundary node (K).
    ///
    /// # Panics
    /// Panics if `node` is not a boundary.
    pub fn set_boundary_temperature(&mut self, node: NodeId, t: f64) {
        assert!(self.nodes[node].boundary, "node is not a boundary");
        self.nodes[node].temperature = t;
    }

    /// Thermal acceleration factor k > 0: all capacities are divided by `k` (architecture §6.5).
    /// `k = 1` is the physical case. The steady state does not depend on `k`; for k ≠ 1 the transient
    /// is not physical [S]. The energy balance holds for the scaled capacities, so with k ≠ 1 it is
    /// exact only in the scaled sense (Σ C_i/k ΔT_i = deposits − energy to boundaries).
    ///
    /// # Panics
    /// Panics if `k` is not strictly positive.
    pub fn set_capacity_scale(&mut self, k: f64) {
        assert!(k > 0.0, "capacity scale must be > 0");
        self.capacity_scale = k;
    }

    /// Stored thermal energy Σ C_i T_i over the free nodes, J, with the **unscaled** capacities.
    pub fn stored_energy(&self) -> f64 {
        self.nodes.iter().filter(|n| !n.boundary).map(|n| n.capacity * n.temperature).sum()
    }

    /// Energy (J) deposited on free nodes and not yet consumed by a [`ThermalNetwork::step`].
    pub fn pending_deposits(&self) -> f64 {
        self.nodes.iter().filter(|n| !n.boundary).map(|n| n.deposit).sum()
    }

    /// Cumulative energy (J) that flowed from the free nodes into the boundaries, including deposits
    /// made directly on boundary nodes.
    pub fn energy_to_boundaries(&self) -> f64 {
        self.energy_to_boundaries
    }

    /// Solves the steady temperatures for constant heat inputs `mean_power` (W, per node) and writes
    /// them into the free nodes. Radiation is linearised at the current temperatures and the solve is
    /// iterated until the temperatures change by less than 10⁻⁷ K (fixed point, at most 200 iterations).
    ///
    /// Every free node must be connected to a boundary through conductances, otherwise the steady
    /// state is undefined (the matrix is singular and the result is meaningless).
    pub fn solve_steady_state(&mut self, mean_power: &[(NodeId, f64)]) {
        let n = self.nodes.len();
        let mut power = vec![0.0; n];
        for &(node, p) in mean_power {
            power[node] += p;
        }
        for _ in 0..200 {
            let t_old: Vec<f64> = self.nodes.iter().map(|nd| nd.temperature).collect();
            let g: Vec<f64> = self.links.iter().map(|l| self.link_conductance(l, &t_old)).collect();
            let mut index = vec![usize::MAX; n];
            let mut m = 0;
            for (i, nd) in self.nodes.iter().enumerate() {
                if !nd.boundary {
                    index[i] = m;
                    m += 1;
                }
            }
            let mut a = vec![0.0; m * m];
            let mut rhs = vec![0.0; m];
            for (i, nd) in self.nodes.iter().enumerate() {
                if !nd.boundary {
                    rhs[index[i]] += power[i];
                }
            }
            for (link, &gl) in self.links.iter().zip(&g) {
                match (self.nodes[link.a].boundary, self.nodes[link.b].boundary) {
                    (false, false) => {
                        let (ra, rb) = (index[link.a], index[link.b]);
                        a[ra * m + ra] += gl;
                        a[rb * m + rb] += gl;
                        a[ra * m + rb] -= gl;
                        a[rb * m + ra] -= gl;
                    }
                    (false, true) => {
                        let r = index[link.a];
                        a[r * m + r] += gl;
                        rhs[r] += gl * t_old[link.b];
                    }
                    (true, false) => {
                        let r = index[link.b];
                        a[r * m + r] += gl;
                        rhs[r] += gl * t_old[link.a];
                    }
                    (true, true) => {}
                }
            }
            let x = solve_dense(a, rhs, m);
            let mut max_change = 0.0_f64;
            for (i, nd) in self.nodes.iter_mut().enumerate() {
                if !nd.boundary {
                    max_change = max_change.max((x[index[i]] - nd.temperature).abs());
                    nd.temperature = x[index[i]];
                }
            }
            if max_change < 1e-7 {
                break;
            }
        }
    }

    /// Name of a node, as given at creation.
    pub fn name(&self, node: NodeId) -> &'static str {
        self.nodes[node].name
    }

    /// Number of nodes (free and boundary).
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Conductance of a link for the given node temperatures (K).
    /// Conductance of a link at the current node temperatures, W/K.
    /// Heat flow of every link at the current temperatures, W, as `(a, b, flow from a to b)`
    /// (diagnostics: heat paths of a steady state).
    pub fn link_flows(&self) -> Vec<(NodeId, NodeId, f64)> {
        self.links
            .iter()
            .map(|l| (l.a, l.b, self.link_conductance_now(l) * (self.nodes[l.a].temperature - self.nodes[l.b].temperature)))
            .collect()
    }

    fn link_conductance_now(&self, link: &Link) -> f64 {
        match link.kind {
            LinkKind::Conductance(g) => g,
            LinkKind::Radiation { area, emissivity } => {
                let (ts, tb) = (self.nodes[link.a].temperature, self.nodes[link.b].temperature);
                emissivity * STEFAN_BOLTZMANN * area * (ts * ts + tb * tb) * (ts + tb)
            }
        }
    }

    fn link_conductance(&self, link: &Link, t: &[f64]) -> f64 {
        match link.kind {
            LinkKind::Conductance(g) => g,
            LinkKind::Radiation { area, emissivity } => {
                let (ts, tb) = (t[link.a], t[link.b]);
                emissivity * STEFAN_BOLTZMANN * area * (ts * ts + tb * tb) * (ts + tb)
            }
        }
    }
}

/// Dense Gaussian elimination with partial pivoting. `a` is row-major `n × n`, `b` has length `n`.
/// A (numerically) zero pivot is replaced by a tiny value so that the result is finite; callers
/// guarantee non-singularity (see the documentation of the public methods).
fn solve_dense(mut a: Vec<f64>, mut b: Vec<f64>, n: usize) -> Vec<f64> {
    for col in 0..n {
        // Pivot: largest magnitude in this column at or below the diagonal.
        let mut piv = col;
        let mut best = a[col * n + col].abs();
        for row in col + 1..n {
            let v = a[row * n + col].abs();
            if v > best {
                best = v;
                piv = row;
            }
        }
        if piv != col {
            for k in 0..n {
                a.swap(col * n + k, piv * n + k);
            }
            b.swap(col, piv);
        }
        let mut diag = a[col * n + col];
        if diag.abs() < 1e-300 {
            diag = 1e-300;
            a[col * n + col] = diag;
        }
        for row in col + 1..n {
            let factor = a[row * n + col] / diag;
            if factor != 0.0 {
                for k in col..n {
                    a[row * n + k] -= factor * a[col * n + k];
                }
                b[row] -= factor * b[col];
            }
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let mut s = b[row];
        for k in row + 1..n {
            s -= a[row * n + k] * x[k];
        }
        let mut diag = a[row * n + row];
        if diag.abs() < 1e-300 {
            diag = 1e-300;
        }
        x[row] = s / diag;
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Single capacitor C to a boundary through G: T(t) = T_b + (T0 − T_b) exp(−t G/C).
    #[test]
    fn single_capacitor_converges_to_exponential() {
        let (c, g, t0, tb) = (1000.0, 10.0, 300.0, 200.0);
        let tau = c / g;
        let mut net = ThermalNetwork::new();
        let node = net.add_node("cap", c, t0);
        let bnd = net.add_boundary("amb", tb);
        net.add_conductance(node, bnd, g);
        let dt = 0.01;
        let steps = 10_000; // t = 100 s = τ
        for _ in 0..steps {
            net.step(dt);
        }
        let analytic = tb + (t0 - tb) * (-(steps as f64) * dt / tau).exp();
        assert!((net.temperature(node) - analytic).abs() < 0.01, "{} vs {}", net.temperature(node), analytic);
    }

    /// Series conduction boundary(400 K) –2– n1 –3– n2 –5– boundary(300 K): analytic steady state.
    #[test]
    fn series_conduction_steady_state_is_analytic() {
        let mut net = ThermalNetwork::new();
        let hot = net.add_boundary("hot", 400.0);
        let cold = net.add_boundary("cold", 300.0);
        let n1 = net.add_node("n1", 100.0, 300.0);
        let n2 = net.add_node("n2", 100.0, 300.0);
        net.add_conductance(hot, n1, 2.0);
        net.add_conductance(n1, n2, 3.0);
        net.add_conductance(n2, cold, 5.0);
        let q = 100.0 / (0.5 + 1.0 / 3.0 + 0.2);
        net.solve_steady_state(&[]);
        assert!((net.temperature(n1) - (400.0 - q / 2.0)).abs() < 1e-6);
        assert!((net.temperature(n2) - (300.0 + q / 5.0)).abs() < 1e-6);

        // The transient reaches the same state.
        let mut tr = ThermalNetwork::new();
        let hot = tr.add_boundary("hot", 400.0);
        let cold = tr.add_boundary("cold", 300.0);
        let n1t = tr.add_node("n1", 100.0, 300.0);
        let n2t = tr.add_node("n2", 100.0, 300.0);
        tr.add_conductance(hot, n1t, 2.0);
        tr.add_conductance(n1t, n2t, 3.0);
        tr.add_conductance(n2t, cold, 5.0);
        for _ in 0..4000 {
            tr.step(10.0);
        }
        assert!((tr.temperature(n1t) - (400.0 - q / 2.0)).abs() < 1e-3);
        assert!((tr.temperature(n2t) - (300.0 + q / 5.0)).abs() < 1e-3);
    }

    /// Deposits, radiation and conduction over many steps: the energy balance is exact.
    #[test]
    fn energy_balance_is_exact() {
        let mut net = ThermalNetwork::new();
        let amb = net.add_boundary("amb", 298.15);
        let a = net.add_node("a", 500.0, 320.0);
        let b = net.add_node("b", 2000.0, 300.0);
        let c = net.add_node("c", 80.0, 350.0);
        net.add_conductance(a, b, 40.0);
        net.add_conductance(b, c, 15.0);
        net.add_conductance(c, amb, 3.0);
        net.add_radiation(a, amb, 0.1, 0.8);
        net.add_radiation(b, amb, 0.2, 0.3);

        let stored0 = net.stored_energy();
        let mut deposited = 0.0;
        for step in 0..5000 {
            let e_a = 50.0 * (step as f64 * 0.01).sin() + 40.0;
            let e_c = -8.0;
            net.deposit(a, e_a * 0.5);
            net.deposit(c, e_c * 0.5);
            deposited += e_a * 0.5 + e_c * 0.5;
            net.step(0.5);
        }
        let lhs = net.stored_energy() - stored0;
        let rhs = deposited - net.energy_to_boundaries();
        assert!((lhs - rhs).abs() < 1e-6, "balance error {}", lhs - rhs);
        assert!(lhs.abs() > 1.0, "test should exchange energy");
    }

    /// The steady-state solve equals a long transient with the same constant inputs.
    #[test]
    fn steady_state_equals_long_transient() {
        let build = || {
            let mut net = ThermalNetwork::new();
            let amb = net.add_boundary("amb", 300.0);
            let n1 = net.add_node("n1", 500.0, 300.0);
            let n2 = net.add_node("n2", 300.0, 300.0);
            net.add_conductance(n1, amb, 2.0);
            net.add_conductance(n1, n2, 3.0);
            net.add_conductance(n2, amb, 1.5);
            net.add_radiation(n2, amb, 0.05, 0.6);
            (net, n1, n2)
        };
        let (mut steady, s1, s2) = build();
        steady.solve_steady_state(&[(s1, 10.0), (s2, 50.0)]);

        let (mut tr, t1, t2) = build();
        for _ in 0..20_000 {
            tr.deposit(t1, 10.0 * 10.0);
            tr.deposit(t2, 50.0 * 10.0);
            tr.step(10.0);
        }
        assert!((tr.temperature(t1) - steady.temperature(s1)).abs() < 1e-3);
        assert!((tr.temperature(t2) - steady.temperature(s2)).abs() < 1e-3);
    }

    #[test]
    fn capacity_scale_does_not_change_steady_state() {
        let mut net = ThermalNetwork::new();
        let amb = net.add_boundary("amb", 300.0);
        let n = net.add_node("n", 1000.0, 300.0);
        net.add_conductance(n, amb, 4.0);
        net.set_capacity_scale(20.0);
        for _ in 0..2000 {
            net.deposit(n, 40.0);
            net.step(1.0);
        }
        // Steady temperature: 300 + P/G = 300 + 10 (P = 40 J per 1 s step).
        assert!((net.temperature(n) - 310.0).abs() < 1e-6);
    }
}
