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
pub struct GeneralizedCentrifugalForceModel {
    /// TODO (MC) check this free parameter
    cut_off_radius: f64,
    strength_neighbor_repulsion: f64,
    strength_geometry_repulsion: f64,
    max_neighbor_interaction_distance: f64,
    max_geometry_interaction_distance: f64,
    max_neighbor_interpolation_distance: f64,
    max_geometry_interpolation_distance: f64,
    max_neighbor_repulsion_force: f64,
    max_geometry_repulsion_force: f64,
}

impl GeneralizedCentrifugalForceModel {
    pub fn new(
        strength_neighbor_repulsion: f64,
        strength_geometry_repulsion: f64,
        max_neighbor_interaction_distance: f64,
        max_geometry_interaction_distance: f64,
        max_neighbor_interpolation_distance: f64,
        max_geometry_interpolation_distance: f64,
        max_neighbor_repulsion_force: f64,
        max_geometry_repulsion_force: f64,
    ) -> Self {
        Self {
            cut_off_radius: 4.0,
            strength_neighbor_repulsion,
            strength_geometry_repulsion,
            max_neighbor_interaction_distance,
            max_geometry_interaction_distance,
            max_neighbor_interpolation_distance,
            max_geometry_interpolation_distance,
            max_neighbor_repulsion_force,
            max_geometry_repulsion_force,
        }
    }
}

impl OperationalModel for GeneralizedCentrifugalForceModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::GeneralizedCentrifugalForce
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
