// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::{prelude::*, types::PyTuple};
use simulator::{
    geometry::Location,
    records::{ReachedTarget, RemovalRecord, TargetReachedRecord},
    simulation::Simulation,
};

use crate::routing::PyLocation;

/// What happened to agents since the last call of `Simulation.iterate()` began, which may have been many
/// iterations. The simulator only knows about its last one.
///
/// To be used by threads that have their turn of the simulation, so that it always fits what they see of
/// the simulation.
#[derive(Default)]
pub struct Records {
    /// The first targets reached, as `(agent id, target id or location, time, location)`. They are kept
    /// because a location only equals itself: with new ones, no two answers would be equal.
    answered: Vec<Py<PyTuple>>,
    /// The targets reached after those, that nobody has asked for yet.
    reached: Vec<TargetReachedRecord>,
    /// How many of the targets that the simulator says were reached are in here.
    seen: usize,
    removed: Vec<RemovalRecord>,
}

impl Records {
    /// Begins anew. Returns what was in here, to be dropped when nothing is locked any more: that may run
    /// Python code, for whoever has a `weakref` to a location.
    pub fn take(&mut self) -> Self {
        let empty = Self {
            seen: self.seen,
            ..Self::default()
        };
        std::mem::replace(self, empty)
    }

    /// To be called after every iteration of `simulation`.
    pub fn iterated(&mut self, simulation: &Simulation) -> simulator::Result<()> {
        self.seen = 0;
        self.agent_added(simulation)?;
        self.removed.extend(simulation.removed_agents()?);
        Ok(())
    }

    /// To be called after an agent was added to `simulation`: it may have reached its target.
    pub fn agent_added(&mut self, simulation: &Simulation) -> simulator::Result<()> {
        let reached = simulation.reached_targets()?;
        self.reached.extend(reached.iter().skip(self.seen));
        self.seen = self.seen.max(reached.len());
        Ok(())
    }

    /// All targets reached.
    pub fn reached(
        &mut self,
        py: Python<'_>,
        to_python: impl Fn(Location) -> PyLocation,
    ) -> PyResult<Vec<Py<PyTuple>>> {
        for record in self.reached.drain(..) {
            let target = match record.target {
                ReachedTarget::Stage(id) => id.get().into_pyobject(py)?.into_any(),
                ReachedTarget::Location(location) => {
                    Bound::new(py, to_python(location))?.into_any()
                }
            };
            let location = to_python(record.location);
            let item = (record.agent_id.get(), target, record.time, location);
            self.answered.push(item.into_pyobject(py)?.unbind());
        }
        Ok(self
            .answered
            .iter()
            .map(|item| item.clone_ref(py))
            .collect())
    }

    pub fn removed(&self) -> &[RemovalRecord] {
        &self.removed
    }

    /// For a fork of the simulation.
    pub fn fork(
        &mut self,
        py: Python<'_>,
        to_python: impl Fn(Location) -> PyLocation,
    ) -> PyResult<Self> {
        Ok(Self {
            answered: self.reached(py, to_python)?,
            reached: Vec::new(),
            seen: self.seen,
            removed: self.removed.clone(),
        })
    }
}
