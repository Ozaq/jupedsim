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

pub trait OperationalModel: Send {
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
