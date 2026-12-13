// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use crate::{
    agent_view::{AgentStep, AgentView},
    error::Result,
    generic_agent::GenericAgent,
    kernel::Vector,
    operational_models::{
        OperationalModel, OperationalModelState, OperationalModelType, agent_rng::AgentRngSeeder,
    },
};

#[derive(Clone, Debug)]
pub struct AnticipationVelocityModel {
    /// Add a small outward component to maintain minimum distance from walls.
    pushout_strength: f64,
    cut_off_radius: f64,
    /// Hands out the agents' random number streams.
    rng_seeder: AgentRngSeeder,
}

impl AnticipationVelocityModel {
    pub fn new(pushout_strength: f64, rng_seed: u64) -> Self {
        Self {
            pushout_strength,
            cut_off_radius: 3.0,
            rng_seeder: AgentRngSeeder::new(rng_seed),
        }
    }
}

impl OperationalModel for AnticipationVelocityModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::AnticipationVelocityModel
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

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> Result<()> {
        state.anticipation_velocity_mut()?.rng = Some(self.rng_seeder.next_stream());
        Ok(())
    }
}
