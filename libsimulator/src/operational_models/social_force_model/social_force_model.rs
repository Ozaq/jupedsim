// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use crate::{
    agent_view::{AgentStep, AgentView},
    error::Result,
    generic_agent::GenericAgent,
    kernel::Vector,
    operational_models::{OperationalModel, OperationalModelState, OperationalModelType},
};

#[derive(Clone, Debug)]
pub struct SocialForceModel {
    cut_off_radius: f64,
    /// k
    body_force: f64,
    /// kappa
    friction: f64,
}

impl SocialForceModel {
    pub fn new(body_force: f64, friction: f64) -> Self {
        Self {
            cut_off_radius: 2.5,
            body_force,
            friction,
        }
    }
}

impl OperationalModel for SocialForceModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::SocialForce
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        todo!()
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        todo!()
    }
}
