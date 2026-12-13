// SPDX-License-Identifier: LGPL-3.0-or-later

use std::any::Any;

use crate::{
    agent_view::{AgentStep, AgentView},
    error::{Error, Result},
    fmt::{FmtDouble, Printed},
    generic_agent::GenericAgent,
    kernel::Vector,
    operational_models::{AgentState, ModelState, OperationalModelState, OperationalModelType},
};

/// Fails unless `value` lies in [`value_min`, `value_max`], or (`value_min`, `value_max`] with
/// `exclude_min`. NaN is never in range.
pub fn validate_constraint<T: Printed + PartialOrd>(
    value: T,
    value_min: T,
    value_max: T,
    name: &str,
    exclude_min: bool,
) -> Result<()> {
    let above_min = if exclude_min {
        value > value_min
    } else {
        value >= value_min
    };
    if above_min && value <= value_max {
        return Ok(());
    }
    let bracket = if exclude_min { '(' } else { '[' };
    Err(Error::InvalidValue(format!(
        "Model constraint violation: {name} {} not in allowed range, {name} needs to be in \
         {bracket}{},{}]",
        value.printed(),
        value_min.printed(),
        value_max.printed(),
    )))
}

/// Fails if a neighbor of the new agent is closer than the radii of both allow, or a wall is closer
/// than `radius`, the one of the agent. `radius_of` tells the radius of a neighbor.
pub(super) fn validate_no_contact<S: AgentState>(
    view: &AgentView<'_, S>,
    radius: f64,
    radius_of: impl Fn(&S) -> f64,
) -> Result<()> {
    let here = view.agent().location.xy();
    for neighbor in view.other_agents_in_range(2.0)? {
        let contact_distance = radius + radius_of(&neighbor.state);
        let distance = neighbor.relative_position.norm();
        if contact_distance >= distance {
            return Err(Error::InvalidValue(format!(
                "Model constraint violation: Agent {here} too close to agent {}: distance {}",
                here + neighbor.relative_position,
                FmtDouble(distance),
            )));
        }
    }
    if view.walls_in_range(radius)?.next().is_some() {
        return Err(Error::InvalidValue(format!(
            "Model constraint violation: Agent at {here} too close to geometry boundaries, \
             distance < {}",
            FmtDouble(radius),
        )));
    }
    Ok(())
}

/// More lenient than [`validate_no_contact`]: the center of a neighbor may not be within `radius`
/// of the new agent, and no wall within half of it.
pub(super) fn validate_limited_overlap<S: AgentState>(
    view: &AgentView<'_, S>,
    radius: f64,
) -> Result<()> {
    let here = view.agent().location.xy();
    for neighbor in view.other_agents_in_range(2.0)? {
        let distance = neighbor.relative_position.norm();
        if radius >= distance {
            return Err(Error::InvalidValue(format!(
                "Model constraint violation: Agent at {here} too close to agent at {}: distance \
                 {}, radius {}",
                here + neighbor.relative_position,
                FmtDouble(distance),
                FmtDouble(radius),
            )));
        }
    }
    if view.walls_in_range(radius / 2.0)?.next().is_some() {
        return Err(Error::InvalidValue(format!(
            "Model constraint violation: Agent at {here} too close to geometry boundaries, \
             distance < {}/2",
            FmtDouble(radius),
        )));
    }
    Ok(())
}

/// An operational model: how far an agent moves in a step. This is the trait to implement for a new
/// model, see "How to add an operational model" in CONTRIBUTING.md.
///
/// The simulation runs its models as [`OperationalModel`]s, which every `Model` is.
///
/// `Sync`, as a simulation may be shared by several threads. `Clone`, as a fork of a simulation gets
/// a model of its own: a clone must not share anything that changes.
pub trait Model: Clone + Send + Sync + 'static {
    /// What the model knows about an agent.
    type State: ModelState;

    /// Computes the agent's state for the next iteration and returns how far the agent wants to
    /// move during this step. `next` arrives as an exact copy of `current`; implementations
    /// overwrite only the fields they change. The returned movement is binding: the framework
    /// applies it as is.
    fn compute_next_state(
        &self,
        current: &Self::State,
        next: &mut Self::State,
        step: &AgentStep<'_, Self::State>,
    ) -> Result<Vector>;

    /// Fails if a new agent cannot be added with this `state`, or not where it stands. `view` is
    /// what it sees from there.
    fn check_model_constraint(
        &self,
        state: &Self::State,
        view: &AgentView<'_, Self::State>,
    ) -> Result<()>;

    /// Called once for every agent added to a simulation, after it passed validation. Models
    /// drawing random numbers give the agent its own stream here, the next one of a sequence
    /// seeded with the model's seed.
    fn seed_agent_state(&mut self, _state: &mut Self::State) -> Result<()> {
        Ok(())
    }

    /// Whether several threads may call [`Self::compute_next_state`] at once, for different agents.
    /// That is safe for every model, or it would not compile. Only a model that needs the thread that
    /// called the simulation, or the order of the agents, says no.
    fn supports_parallel_step(&self) -> bool {
        true
    }
}

/// A model as the simulation sees it: one that takes the states of all models and fails with
/// [`Error::WrongStateType`] if one is not its own. New models implement [`Model`] instead, which
/// makes them an `OperationalModel` as well.
pub trait OperationalModel: Any + Send + Sync {
    fn model_type(&self) -> OperationalModelType;

    /// See [`Model::compute_next_state`].
    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector>;

    /// See [`Model::check_model_constraint`]. `agent` is the new agent and `view` its view.
    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()>;

    /// See [`Model::seed_agent_state`].
    fn seed_agent_state(&mut self, _state: &mut OperationalModelState) -> Result<()> {
        Ok(())
    }

    /// See [`Model::supports_parallel_step`]. Not unless it says so: what implements this trait
    /// itself does that for a reason, e.g. because the model is written in Python.
    fn supports_parallel_step(&self) -> bool {
        false
    }

    /// An independent copy, for [`Simulation::fork`](crate::simulation::Simulation::fork): what one
    /// of them does later must not show in the other.
    fn fork(&self) -> Result<Box<dyn OperationalModel>> {
        Err(Error::Simulation(format!(
            "The model '{}' cannot be copied.",
            self.model_type()
        )))
    }
}

impl<M: Model> OperationalModel for M {
    fn model_type(&self) -> OperationalModelType {
        M::State::MODEL_TYPE
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let current = M::State::of(current)?;
        let next = M::State::of_mut(next)?;
        Model::compute_next_state(self, current, next, &step.with_state_type())
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        let state = M::State::of(&agent.state)?;
        Model::check_model_constraint(self, state, &view.with_state_type())
    }

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> Result<()> {
        Model::seed_agent_state(self, M::State::of_mut(state)?)
    }

    fn supports_parallel_step(&self) -> bool {
        Model::supports_parallel_step(self)
    }

    fn fork(&self) -> Result<Box<dyn OperationalModel>> {
        Ok(Box::new(self.clone()))
    }
}
