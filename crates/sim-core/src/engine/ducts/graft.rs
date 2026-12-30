//! Replacing the whole intake or exhaust of a network, the pipes at the valves staying (architecture §40).

use super::{DuctLink, DuctPipe, DuctSystem, End, PerforateTarget, PortRef, ValveKind, reach};
use crate::preset::PresetError;
use crate::t;

fn other(end: End) -> End {
    if end == End::Left { End::Right } else { End::Left }
}

fn missing() -> PresetError {
    super::invalid("link", t!("a pipe end is open"))
}

impl DuctSystem {
    /// The pipe end at the valves of one side, for each cylinder.
    pub fn side_ports(&self, side: ValveKind, cylinders: usize) -> Result<Vec<PortRef>, PresetError> {
        (0..cylinders).map(|c| self.valve_port(c, side).ok_or_else(missing)).collect()
    }

    /// The pipe joined to pipe end `p`, if one only.
    pub fn joined(&self, p: PortRef) -> Option<PortRef> {
        match &self.links[self.link_of(p)?] {
            DuctLink::Junction { ports } if ports.len() == 2 => ports.iter().find(|q| **q != p).copied(),
            _ => None,
        }
    }

    /// The first volume met from pipe end `p`, going along pipes and elements.
    pub fn volume_beyond(&self, p: PortRef) -> Option<usize> {
        let mut at = p;
        for _ in 0..self.pipes.len() {
            match &self.links[self.link_of(at)?] {
                DuctLink::Volume { volume, .. } => return Some(*volume),
                DuctLink::Junction { ports } if ports.len() == 2 => at = *ports.iter().find(|q| **q != at)?,
                DuctLink::Throttle { a, b, .. } | DuctLink::Filter { a, b, .. } | DuctLink::Orifice { a, b, .. } => at = if *a == at { *b } else { *a },
                _ => return None,
            }
            at = PortRef { pipe: at.pipe, end: other(at.end) };
        }
        None
    }

    /// Takes everything beyond the pipes at the valves of one side off. Their far ends are left free.
    fn strip(&mut self, side: ValveKind, cylinders: usize) -> Result<(), PresetError> {
        let ports = self.side_ports(side, cylinders)?;
        let np = self.pipes.len();
        let adj = self.adjacency(true);
        let mut beyond = vec![false; adj.len()];
        for p in &ports {
            reach(&adj, p.pipe).into_iter().for_each(|n| beyond[n] = true);
        }
        let kept: Vec<usize> = ports.iter().map(|p| p.pipe).collect();
        let dead_pipe: Vec<bool> = (0..np).map(|i| beyond[i] && !kept.contains(&i)).collect();
        let dead_vol: Vec<bool> = (0..self.volumes.len()).map(|v| beyond[np + v]).collect();
        self.links.retain(|l| {
            let stays = matches!(l, DuctLink::Valves { .. }) || !Self::link_ports(l).iter().any(|p| beyond[p.pipe]);
            stays && !matches!(l, DuctLink::Volume { volume, .. } if dead_vol[*volume])
        });
        self.perforates.retain(|f| !dead_pipe[f.pipe] && !matches!(f.target, PerforateTarget::Volume(v) if dead_vol[v]));
        self.compact(&dead_pipe, &dead_vol);
        Ok(())
    }

    /// Puts the intake or the exhaust of `source` in place of this one. The pipes at the valves stay.
    pub fn replace_side(&mut self, source: &DuctSystem, side: ValveKind, cylinders: usize) -> Result<(), PresetError> {
        let mut s = self.clone();
        s.strip(side, cylinders)?;
        let (mine, theirs) = (s.side_ports(side, cylinders)?, source.side_ports(side, cylinders)?);
        let mut bare = source.clone();
        // What of the source is beyond its own valve pipes.
        let adj = bare.adjacency(true);
        let np = bare.pipes.len();
        let mut beyond = vec![false; adj.len()];
        for p in &theirs {
            reach(&adj, p.pipe).into_iter().for_each(|n| beyond[n] = true);
        }
        let mut pipes = vec![None; np];
        for (i, p) in bare.pipes.drain(..).enumerate() {
            if beyond[i] && !theirs.iter().any(|q| q.pipe == i) {
                let name = if s.pipes.iter().any(|q| q.name == p.name) { s.free_name(&p.name) } else { p.name.clone() };
                pipes[i] = Some(s.pipes.len());
                s.pipes.push(DuctPipe { name, ..p });
            }
        }
        let mut volumes = vec![None; bare.volumes.len()];
        for (i, mut v) in bare.volumes.drain(..).enumerate() {
            if beyond[np + i] {
                if s.volumes.iter().any(|w| w.name == v.name) {
                    v.name = s.free_name(&v.name);
                }
                volumes[i] = Some(s.volumes.len());
                s.volumes.push(v);
            }
        }
        for mut l in bare.links.into_iter().filter(|l| !matches!(l, DuctLink::Valves { .. }) && Self::link_ports(l).iter().any(|p| beyond[p.pipe])) {
            for p in Self::link_ports_mut(&mut l) {
                *p = match pipes[p.pipe] {
                    Some(pipe) => PortRef { pipe, end: p.end },
                    None => {
                        let c = theirs.iter().position(|q| q.pipe == p.pipe).ok_or_else(missing)?;
                        PortRef { pipe: mine[c].pipe, end: if p.end == theirs[c].end { mine[c].end } else { other(mine[c].end) } }
                    }
                };
            }
            if let DuctLink::Volume { volume, .. } = &mut l {
                *volume = volumes[*volume].ok_or_else(missing)?;
            }
            s.links.push(l);
        }
        s.validate(cylinders)?;
        *self = s;
        Ok(())
    }

    /// The smallest intake that runs: for each cylinder a tube of `length` open to the air, nothing else. The mouths
    /// take the place of `mouth`, the inlet of a complete intake.
    pub fn open_intake(&mut self, length: f64, mouth: &DuctLink, cylinders: usize) -> Result<(), PresetError> {
        let mut s = self.clone();
        s.strip(ValveKind::Intake, cylinders)?;
        for (c, port) in s.side_ports(ValveKind::Intake, cylinders)?.into_iter().enumerate() {
            let src = s.pipes[port.pipe].clone();
            let far = PortRef { pipe: port.pipe, end: other(port.end) };
            let d = s.diameter(far);
            let name = s.free_name(&format!("runner{}", c + 1));
            let n = s.pipes.len();
            s.pipes.push(DuctPipe { name, length, d_left: d, d_right: d, dx: src.dx.min(length / 4.0), head_port: None, heat: super::DuctHeat::Adiabatic, ..src });
            s.links.push(DuctLink::Junction { ports: vec![PortRef { pipe: n, end: End::Right }, far] });
            let mut l = mouth.clone();
            if let DuctLink::Open { port, .. } = &mut l {
                *port = PortRef { pipe: n, end: End::Left };
            }
            s.links.push(l);
        }
        s.validate(cylinders)?;
        *self = s;
        Ok(())
    }
}
