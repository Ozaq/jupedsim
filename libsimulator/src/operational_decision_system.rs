// SPDX-License-Identifier: LGPL-3.0-or-later

use std::cell::RefCell;

use crate::{
    agent_generations::AgentGenerations,
    agent_view::{AgentStep, AgentView},
    environment_query::EnvironmentQuery,
    error::Result,
    generic_agent::GenericAgent,
    geometry::Geometry,
    neighborhood_search::NeighborhoodSearch,
    operational_models::{OperationalModel, OperationalModelState, OperationalModelType},
};

/// Moves the agents as the model says.
pub struct OperationalDecisionSystem {
    /// Borrowed exclusively only while it seeds a state. No method that seeds or steps is entered
    /// from within another one, see `Simulation`.
    model: RefCell<Box<dyn OperationalModel>>,
    model_type: OperationalModelType,
}

impl OperationalDecisionSystem {
    pub fn new(model: Box<dyn OperationalModel>) -> Self {
        Self {
            model_type: model.model_type(),
            model: RefCell::new(model),
        }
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
        let model = self.model.borrow();
        let world = EnvironmentQuery::new(geometry, neighborhood_search, agents.current());
        agents.compute_next(next, |current, next| {
            let step = AgentStep::new(world, current, dt);
            let movement = model.compute_next_state(&current.state, &mut next.state, &step)?;
            next.location.move_on_surface(geometry, movement)
        })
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
        self.model
            .borrow()
            .check_model_constraint(agent, &AgentView::new(world, agent))
    }

    pub fn seed_agent_state(&self, state: &mut OperationalModelState) -> Result<()> {
        self.model.borrow_mut().seed_agent_state(state)
    }
}
