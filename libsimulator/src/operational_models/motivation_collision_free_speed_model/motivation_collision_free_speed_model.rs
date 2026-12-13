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
pub struct MotivationCollisionFreeSpeedModel {
    cut_off_radius: f64,
}

impl Default for MotivationCollisionFreeSpeedModel {
    fn default() -> Self {
        Self {
            cut_off_radius: 3.0,
        }
    }
}

impl MotivationCollisionFreeSpeedModel {
    pub fn new() -> Self {
        Self::default()
    }
}

impl OperationalModel for MotivationCollisionFreeSpeedModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::MotivationCollisionFreeSpeed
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
