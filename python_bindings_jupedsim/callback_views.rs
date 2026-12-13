// SPDX-License-Identifier: LGPL-3.0-or-later
//! What the views that a model written in Python gets have in common.
//!
//! The views of the simulator borrow the simulation and are gone when the callback returns. Python
//! may keep what it gets for as long as it likes. Hence its views borrow nothing: they own a copy of
//! what they show, and look the surroundings of the agent up in the simulation in every call. The
//! simulator borrows its agents for that time only, and refuses if they are being changed.

use std::sync::{
    Arc, Weak,
    atomic::{AtomicBool, Ordering},
};

use pyo3::prelude::*;
use simulator::{
    agent_view::{AgentStep, NeighborStateMapper},
    generic_agent::GenericAgent,
    operational_models::OperationalModelState,
};

use crate::{
    conversion::Load,
    errors::{from_exception, simulation_error},
    operational_model_state::{custom_state, state_to_python},
    shared_simulation::SharedSimulation,
    turns::run_python,
};

/// One call of a method of a model written in Python. The views it is passed, and every view derived
/// from them, share it. It ends when the method returns, and every later access raises.
pub struct Callback {
    running: AtomicBool,
    simulation: Weak<SharedSimulation>,
    /// The agent the model is called for, as it is at the beginning of the step.
    agent: GenericAgent,
    /// Duration of the step in seconds; NaN if the model is not called for one.
    dt: f64,
}

impl Callback {
    pub fn new(simulation: Weak<SharedSimulation>, agent: GenericAgent, dt: f64) -> Arc<Self> {
        Arc::new(Self {
            running: AtomicBool::new(true),
            simulation,
            agent,
            dt,
        })
    }

    /// For a model that this one delegates to. It may end before this one.
    pub fn nested(&self) -> Arc<Self> {
        Self::new(self.simulation.clone(), self.agent.clone(), self.dt)
    }

    /// Ends the callback when the result is dropped, i.e. on every way out of the method.
    pub fn end_on_exit(&self) -> impl Drop + use<'_> {
        struct End<'a>(&'a AtomicBool);
        impl Drop for End<'_> {
            fn drop(&mut self) {
                self.0.store(false, Ordering::Release);
            }
        }
        End(&self.running)
    }

    /// Fails once the callback has ended. `what` is the class that the user accessed.
    pub fn check(&self, what: &str) -> PyResult<()> {
        if self.running.load(Ordering::Acquire) {
            Ok(())
        } else {
            Err(expired(what))
        }
    }

    pub fn agent(&self) -> &GenericAgent {
        &self.agent
    }

    pub fn dt(&self) -> f64 {
        self.dt
    }

    /// Calls `f` with the step as the simulator sees it, which is also a view. Neighbors are seen
    /// through `mapper`, if there is one.
    pub fn with_step<R>(
        &self,
        mapper: Option<&dyn NeighborStateMapper>,
        f: impl FnOnce(&AgentStep<'_>) -> simulator::Result<R>,
    ) -> PyResult<R> {
        // It is there as long as the callback runs, as the simulation called the model.
        let simulation = self
            .simulation
            .upgrade()
            .ok_or_else(|| expired("AgentView"))?;
        simulation.call(|simulation| {
            let environment = simulation.environment()?;
            let step = AgentStep::new(environment.query(), &self.agent, self.dt);
            match mapper {
                Some(mapper) => f(&step.with_neighbor_state_mapping(mapper)),
                None => f(&step),
            }
        })
    }
}

fn expired(what: &str) -> PyErr {
    simulation_error(format!(
        "{what} is only valid during the callback it was passed to; do not store it."
    ))
}

/// Maps neighbor states through a Python callable, e.g. to hand a built-in model neighbors of the
/// state type it expects.
pub struct PythonNeighborStateMapper(pub Py<PyAny>);

impl PythonNeighborStateMapper {
    pub fn map(
        &self,
        py: Python<'_>,
        state: &OperationalModelState,
    ) -> PyResult<OperationalModelState> {
        let mapped = self.0.bind(py).call1((state_to_python(py, state)?,))?;
        // Anything that is not a built-in state is a custom state, exactly as when an agent is
        // added. This is what a Python model delegating to another Python model returns.
        Ok(OperationalModelState::load(&mapped)?.unwrap_or_else(|| custom_state(mapped.unbind())))
    }
}

impl NeighborStateMapper for PythonNeighborStateMapper {
    fn map_to_current_state(
        &self,
        state: &OperationalModelState,
    ) -> simulator::Result<OperationalModelState> {
        run_python(|py| self.map(py, state)).map_err(from_exception)
    }
}
