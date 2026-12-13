// SPDX-License-Identifier: LGPL-3.0-or-later

use pyo3::prelude::*;
use simulator::{
    generic_agent::{AgentId, GenericAgent},
    route::RouteId,
    routing_target::RoutingTarget,
    stage::StageId,
};

use crate::{
    class::add_class,
    conversion::{point_xy, xy},
    errors::call,
    operational_model_state::state_of_agent,
    routing::PyLocation,
    simulation::PySimulation,
};

// An agent of a simulation. Not the one users see: that one is written in Python and looks this one
// up in every access.
//
// It holds no more than the id and finds the agent every time, so it may be kept for as long as one
// likes, also when the agent has left.
#[pyclass(
    name = "_Agent",
    module = "jupedsim.pyjupedsim",
    frozen,
    subclass,
    weakref
)]
pub struct PyAgent {
    simulation: Py<PySimulation>,
    id: AgentId,
}

impl PyAgent {
    /// Fails if there is no such agent.
    pub fn new(simulation: &Bound<'_, PySimulation>, id: AgentId) -> PyResult<Self> {
        call(|| simulation.get().core().agent(id).map(drop))?;
        Ok(Self {
            simulation: simulation.clone().unbind(),
            id,
        })
    }

    fn read<R>(&self, f: impl FnOnce(&GenericAgent) -> R) -> PyResult<R> {
        call(|| Ok(f(&*self.simulation.get().core().agent_again(self.id)?)))
    }
}

#[pymethods]
impl PyAgent {
    #[getter]
    fn id(&self) -> PyResult<u64> {
        self.read(|agent| agent.id.get())
    }

    #[getter]
    fn name(&self) -> PyResult<String> {
        self.read(|agent| agent.name.clone())
    }

    #[getter]
    fn route_id(&self) -> PyResult<Option<u64>> {
        self.read(|agent| (agent.route_id != RouteId::INVALID).then(|| agent.route_id.get()))
    }

    #[getter]
    fn target_id(&self) -> PyResult<Option<u64>> {
        self.read(|agent| (agent.stage_id != StageId::INVALID).then(|| agent.stage_id.get()))
    }

    #[getter]
    fn position(&self) -> PyResult<(f64, f64)> {
        self.read(|agent| point_xy(agent.location.xy()))
    }

    #[getter]
    fn location(&self) -> PyResult<PyLocation> {
        let location = self.read(|agent| agent.location)?;
        Ok(self.simulation.get().location(location))
    }

    #[getter]
    fn current_target(&self) -> PyResult<Option<PyLocation>> {
        Ok(match self.read(|agent| agent.current_target)? {
            RoutingTarget::Location(location) => Some(self.simulation.get().location(location)),
            RoutingTarget::Destination(_) => None,
        })
    }

    #[getter]
    fn leaving(&self) -> PyResult<bool> {
        self.read(|agent| agent.leaving)
    }

    #[getter]
    fn route_orientation(&self) -> PyResult<(f64, f64)> {
        self.read(|agent| xy(agent.route_orientation))
    }

    /// Changing it changes the agent.
    #[getter]
    fn state<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        state_of_agent(self.simulation.bind(py), self.id)
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    add_class::<PyAgent>(m, &[])
}
