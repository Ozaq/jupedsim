// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::Display;

use crate::{
    agent_view::{AgentStep, AgentView},
    error::{Error, Result},
    fmt::FmtDouble,
    generic_agent::GenericAgent,
    kernel::Vector,
    operational_models::{OperationalModelState, OperationalModelType},
};

/// A number in a message about a constraint.
pub trait ConstraintValue: Copy + PartialOrd {
    fn display(self) -> impl Display;
}

impl ConstraintValue for f64 {
    fn display(self) -> impl Display {
        FmtDouble(self)
    }
}

impl ConstraintValue for i32 {
    fn display(self) -> impl Display {
        self
    }
}

/// Fails unless `value` lies in [`value_min`, `value_max`], or (`value_min`, `value_max`] with
/// `exclude_min`. NaN is never in range.
pub fn validate_constraint<T: ConstraintValue>(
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
        value.display(),
        value_min.display(),
        value_max.display(),
    )))
}

/// Fails if a neighbor of the new `agent` is closer than the radii of both allow, or a wall is
/// closer than `radius`, the one of the agent.
pub(super) fn validate_no_contact(
    agent: &GenericAgent,
    view: &AgentView<'_>,
    radius: f64,
    radius_of: impl Fn(&OperationalModelState) -> Result<f64>,
) -> Result<()> {
    let here = agent.location.xy();
    for neighbor in view.other_agents_in_range(2.0)? {
        let contact_distance = radius + radius_of(&neighbor.state)?;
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
/// of the new `agent`, and no wall within half of it.
pub(super) fn validate_limited_overlap(
    agent: &GenericAgent,
    view: &AgentView<'_>,
    radius: f64,
) -> Result<()> {
    let here = agent.location.xy();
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

/// `Sync`, as a simulation may be shared by several threads.
pub trait OperationalModel: Send + Sync {
    fn model_type(&self) -> OperationalModelType;

    /// Computes the agent's model state for the next iteration and returns how far it wants to
    /// move during this step. `next` arrives as an exact copy of `current`; implementations
    /// overwrite only the fields they change. The returned movement is binding: the framework
    /// applies it as is.
    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector>;

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()>;

    /// Called once for every agent added to a simulation, after it passed validation. Models
    /// drawing random numbers give the agent its own stream here, the next one of a sequence
    /// seeded with the model's seed.
    fn seed_agent_state(&mut self, _state: &mut OperationalModelState) -> Result<()> {
        Ok(())
    }
}
