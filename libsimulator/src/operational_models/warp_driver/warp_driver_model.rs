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

/// The parameters of a [`WarpDriverModel`]. `sigma` has no meaningful default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WarpDriverParameters {
    pub sigma: f64,
    pub time_horizon: f64,
    pub step_size: f64,
    pub time_uncertainty: f64,
    pub velocity_uncertainty_x: f64,
    pub velocity_uncertainty_y: f64,
    pub num_samples: i32,
    pub rng_seed: u64,
}

impl WarpDriverParameters {
    /// All others as they are by default.
    pub fn with_sigma(sigma: f64) -> Self {
        Self {
            sigma,
            time_horizon: 2.0,
            step_size: 0.5,
            time_uncertainty: 0.5,
            velocity_uncertainty_x: 0.2,
            velocity_uncertainty_y: 0.2,
            num_samples: 20,
            rng_seed: 42,
        }
    }
}

/// Precomputed 2D collision probability field I(x,y) and its gradient.
/// Constant along time axis; time is a validity window [0,1] normalized.
#[derive(Clone, Debug)]
struct IntrinsicField {
    values: Vec<f64>,
    /// (dI/dx, dI/dy)
    gradients: Vec<Vector>,
}

#[derive(Clone, Debug)]
pub struct WarpDriverModel {
    parameters: WarpDriverParameters,
    cut_off_radius: f64,
    intrinsic_field: IntrinsicField,
    /// Hands out the agents' random number streams.
    rng_seeder: AgentRngSeeder,
}

impl WarpDriverModel {
    pub fn new(parameters: WarpDriverParameters) -> Self {
        todo!()
    }
}

impl OperationalModel for WarpDriverModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::WarpDriver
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
        state.warp_driver_mut()?.rng = Some(self.rng_seeder.next_stream());
        Ok(())
    }
}
