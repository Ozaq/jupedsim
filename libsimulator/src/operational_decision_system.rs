// SPDX-License-Identifier: LGPL-3.0-or-later

use atomic_refcell::{AtomicRef, AtomicRefCell};

use crate::{
    agent_generations::AgentGenerations,
    agent_view::{AgentStep, AgentView},
    environment_query::EnvironmentQuery,
    error::{Error, Result},
    generic_agent::GenericAgent,
    geometry::Geometry,
    neighborhood_search::NeighborhoodSearch,
    operational_models::{OperationalModel, OperationalModelState, OperationalModelType},
    workers::Workers,
};

/// Moves the agents as the model says.
pub struct OperationalDecisionSystem {
    /// Borrowed exclusively only while it seeds a state. No method that seeds or steps is entered
    /// from within another one, see `Simulation`.
    model: AtomicRefCell<Box<dyn OperationalModel>>,
    model_type: OperationalModelType,
    workers: Workers,
}

impl OperationalDecisionSystem {
    pub fn new(model: Box<dyn OperationalModel>) -> Self {
        Self {
            model_type: model.model_type(),
            model: AtomicRefCell::new(model),
            workers: Workers::none(),
        }
    }

    /// Lets `workers` help with the steps. The results stay the same.
    pub fn with_workers(self, workers: Workers) -> Self {
        Self { workers, ..self }
    }

    pub fn workers(&self) -> &Workers {
        &self.workers
    }

    pub fn model_type(&self) -> OperationalModelType {
        self.model_type
    }

    /// One step of all agents. `neighborhood_search` has to be built from the current ones.
    pub fn run(
        &self,
        dt: f64,
        neighborhood_search: &NeighborhoodSearch,
        geometry: &Geometry,
        agents: &mut AgentGenerations,
    ) -> Result<()> {
        let mut next = agents.take_next();
        let result = self.compute_next(dt, neighborhood_search, geometry, agents, &mut next);
        match result {
            Ok(()) => agents.finish_step(next),
            Err(_) => agents.abandon_step(next),
        }
        result
    }

    /// The part of [`Self::run`] that calls the model, between `AgentGenerations::take_next` and
    /// `finish_step` or `abandon_step`. Only reads the current agents, so the model may do so too.
    ///
    /// The neighborhood grid has to be rebuilt after the step.
    pub fn compute_next(
        &self,
        dt: f64,
        neighborhood_search: &NeighborhoodSearch,
        geometry: &Geometry,
        agents: &AgentGenerations,
        next: &mut [GenericAgent],
    ) -> Result<()> {
        let model = self.model("compute_next_state")?;
        let model: &dyn OperationalModel = &**model;
        let world = EnvironmentQuery::new(geometry, neighborhood_search, agents.current());
        let compute_next = |current: &GenericAgent, next: &mut GenericAgent| {
            let step = AgentStep::new(world, current, dt);
            let movement = model.compute_next_state(&current.state, &mut next.state, &step)?;
            next.location.move_on_surface(geometry, movement)
        };
        if self.workers.count() > 0 && model.supports_parallel_step() {
            agents.compute_next_with(&self.workers, next, compute_next)
        } else {
            agents.compute_next(next, compute_next)
        }
    }

    /// Fails if the model does not accept the new `agent` among `agents`.
    pub fn validate_agent(
        &self,
        agent: &GenericAgent,
        neighborhood_search: &NeighborhoodSearch,
        geometry: &Geometry,
        agents: &[GenericAgent],
    ) -> Result<()> {
        let world = EnvironmentQuery::new(geometry, neighborhood_search, agents);
        self.model("check_model_constraint")?
            .check_model_constraint(agent, &AgentView::new(world, agent))
    }

    pub fn seed_agent_state(&self, state: &mut OperationalModelState) -> Result<()> {
        let mut model = self
            .model
            .try_borrow_mut()
            .map_err(|_| in_use("seed_agent_state"))?;
        model.seed_agent_state(state)
    }

    /// For a fork of the simulation, with the copy that `copy` makes of the model.
    pub fn fork_with(
        &self,
        copy: impl FnOnce(&dyn OperationalModel) -> Result<Box<dyn OperationalModel>>,
    ) -> Result<Self> {
        Ok(Self {
            model: AtomicRefCell::new(copy(&**self.model("fork")?)?),
            model_type: self.model_type,
            workers: self.workers.clone(),
        })
    }

    fn model(&self, operation: &str) -> Result<AtomicRef<'_, Box<dyn OperationalModel>>> {
        self.model.try_borrow().map_err(|_| in_use(operation))
    }
}

/// Why a callback of the model cannot be called from within another one.
fn in_use(operation: &str) -> Error {
    Error::Internal(format!(
        "{operation} is not allowed while the model seeds or computes a state"
    ))
}
