//! Pipes stepped together, their interior faces computed end to end (see [`super::faces`]).

use super::faces::Faces;
use super::Pipe;
use crate::flow::face::FaceFlux;
use crate::prof::{time, Slot};
use crate::thermo::mixture::GasModel;
use wide::{f32x8, f64x4};

/// Cells of a group: enough to fill the lanes, few enough to share the pipes between threads.
const GROUP_CELLS: usize = 40;

/// Most pipes in a group.
pub const MAX_GROUP: usize = 16;

enum Kernels {
    /// In a copy that has not stepped yet: the columns are rebuilt from the pipes. `true` for double precision.
    Missing(bool),
    Single(Faces<f32x8>),
    Double(Faces<f64x4>),
}

impl Kernels {
    fn new(pipes: &[&Pipe], double: bool) -> Self {
        if double { Kernels::Double(Faces::new(pipes)) } else { Kernels::Single(Faces::new(pipes)) }
    }
}

impl Clone for Kernels {
    /// The columns hold nothing from one step to the next: not copied.
    fn clone(&self) -> Self {
        Kernels::Missing(matches!(self, Kernels::Double(_) | Kernels::Missing(true)))
    }
}

/// A fixed set of pipes stepped as one job.
#[derive(Clone)]
pub struct PipeGroup {
    members: Vec<usize>,
    kernels: Kernels,
}

impl PipeGroup {
    /// Shares the pipes `which` out into groups of about [`GROUP_CELLS`] cells (longest pipes first, each into the
    /// first group with room), in decreasing order of size. The grouping depends on the pipes only: the
    /// results do not depend on the thread count. `double`: fluxes in double precision instead of single.
    pub fn plan(pipes: &[Pipe], which: &[usize], double: bool) -> Vec<PipeGroup> {
        let mut order = which.to_vec();
        order.sort_by_key(|&i| std::cmp::Reverse(pipes[i].n_cells()));
        let mut groups: Vec<(usize, Vec<usize>)> = Vec::new();
        for i in order {
            let n = pipes[i].n_cells();
            match groups.iter_mut().find(|(cells, members)| members.len() < MAX_GROUP && cells + n <= GROUP_CELLS) {
                Some((cells, members)) => {
                    *cells += n;
                    members.push(i);
                }
                None => groups.push((n, vec![i])),
            }
        }
        groups.sort_by_key(|(cells, _)| std::cmp::Reverse(*cells));
        groups
            .into_iter()
            .map(|(_, members)| PipeGroup::new(pipes, members, double))
            .collect()
    }

    /// The group of the pipes `members` (at most [`MAX_GROUP`]).
    pub fn new(pipes: &[Pipe], members: Vec<usize>, double: bool) -> PipeGroup {
        let of: Vec<&Pipe> = members.iter().map(|&i| &pipes[i]).collect();
        let kernels = Kernels::new(&of, double);
        PipeGroup { members, kernels }
    }

    /// Indices of the pipes of the group.
    pub fn members(&self) -> &[usize] {
        &self.members
    }

    /// Advances the pipes of the group by `dt`; `pipes[k]` (all present) is pipe `members()[k]` and `flux[k]` its
    /// boundary fluxes (left, right). A pipe that needs CFL sub-steps is stepped alone, by `alone(k, pipe)`.
    pub fn step(&mut self, pipes: &mut [Option<&mut Pipe>], flux: &[[FaceFlux; 2]], gas: &GasModel, dt: f64, alone: &mut dyn FnMut(usize, &mut Pipe)) {
        if let Kernels::Missing(double) = self.kernels {
            let of: Vec<&Pipe> = pipes.iter().flatten().map(|p| &**p).collect();
            self.kernels = Kernels::new(&of, double);
        }
        match &mut self.kernels {
            Kernels::Missing(_) => unreachable!("built above"),
            Kernels::Single(f) => step(f, pipes, flux, gas, dt, alone),
            Kernels::Double(f) => step(f, pipes, flux, gas, dt, alone),
        }
    }
}

fn step<V: super::simd::Lane>(faces: &mut Faces<V>, pipes: &mut [Option<&mut Pipe>], flux: &[[FaceFlux; 2]], gas: &GasModel, dt: f64, alone: &mut dyn FnMut(usize, &mut Pipe)) {
    for (k, p) in pipes.iter_mut().flatten().enumerate() {
        if p.sub_steps(gas, dt) == 1 {
            time(Slot::PipeClosures, || p.closures());
            time(Slot::PipeSlopes, || faces.gather(k, p));
        }
    }
    time(Slot::PipePredict, || faces.compute(dt));
    for (k, p) in pipes.iter_mut().flatten().enumerate() {
        // The columns of a pipe with sub-steps hold an earlier, valid state: its fluxes are not used.
        if p.sub_steps(gas, dt) > 1 {
            alone(k, p);
            continue;
        }
        time(Slot::PipeFluxes, || {
            faces.fluxes_of(k, p);
            p.set_boundary_rates(&flux[k][0], &flux[k][1]);
        });
        p.finish_sub_step(gas, dt);
        p.clear_lateral();
    }
}
