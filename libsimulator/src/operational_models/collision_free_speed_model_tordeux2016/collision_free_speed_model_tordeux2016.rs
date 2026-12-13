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
pub struct CollisionFreeSpeedModelTordeux2016 {
    cut_off_radius: f64,
    strength_neighbor_repulsion: f64,
    range_neighbor_repulsion: f64,
    strength_geometry_repulsion: f64,
    range_geometry_repulsion: f64,
}

impl CollisionFreeSpeedModelTordeux2016 {
    pub fn new(
        strength_neighbor_repulsion: f64,
        range_neighbor_repulsion: f64,
        strength_geometry_repulsion: f64,
        range_geometry_repulsion: f64,
    ) -> Self {
        Self {
            cut_off_radius: 3.0,
            strength_neighbor_repulsion,
            range_neighbor_repulsion,
            strength_geometry_repulsion,
            range_geometry_repulsion,
        }
    }
}

impl OperationalModel for CollisionFreeSpeedModelTordeux2016 {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::CollisionFreeSpeedTordeux2016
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
