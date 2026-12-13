// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use pyo3::prelude::*;
use simulator::simulation::Simulation;

use crate::{
    errors::{catch, to_exception},
    turns::Turns,
};

/// A simulation that several threads of Python may use at once: they take turns. The only way to the
/// simulation is through the methods here.
pub struct SharedSimulation {
    simulation: Simulation,
    turns: Arc<Turns>,
}

impl SharedSimulation {
    pub fn new(simulation: Simulation) -> Arc<Self> {
        Arc::new(Self {
            simulation,
            turns: Arc::default(),
        })
    }

    /// Calls the simulator, as [`crate::errors::call`] does.
    pub fn call<T>(&self, f: impl FnOnce(&Simulation) -> simulator::Result<T>) -> PyResult<T> {
        let result = self.turns.attached(|| catch(|| f(&self.simulation)));
        result.map_err(to_exception)
    }

    /// Like [`Self::call`], and lets other threads of Python run meanwhile, see [`Turns::detached`].
    pub fn call_detached<T: Send>(
        &self,
        py: Python<'_>,
        f: impl FnOnce(&Simulation) -> simulator::Result<T> + Send,
    ) -> PyResult<T> {
        let result = self.turns.detached(py, || catch(|| f(&self.simulation)));
        result.map_err(to_exception)
    }

    /// The simulation without waiting for a turn. Only for what the simulator allows at any time and
    /// cannot fail: its timers.
    pub fn at_any_time(&self) -> &Simulation {
        &self.simulation
    }
}
