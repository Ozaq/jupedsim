// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{
    kernel::Vector,
    operational_models::{agent_rng::AgentRngSlot, model_state},
};

model_state! {
    pub struct WarpDriverModelState, printed as "WarpDriver" {
        orientation: Vector = Vector::ZERO, printed as "orientation";
        radius: f64 = 0.15, printed as "radius";
        v0: f64 = 1.2, printed as "v0";
        stuck_time: f64 = 0.0;
        displacement_x: f64 = 0.0;
        displacement_y: f64 = 0.0;
        detour_time: f64 = 0.0;
        detour_side: i32 = 1;
        /// Set by the model, see `Model::seed_agent_state`.
        rng: AgentRngSlot = None;
    }
}
