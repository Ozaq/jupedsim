// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{
    kernel::Vector,
    operational_models::{agent_rng::AgentRngSlot, model_state},
};

model_state! {
    pub struct AnticipationVelocityModelState, printed as "AnticipationVelocityModel" {
        orientation: Vector = Vector::ZERO, printed as "orientation";
        strength_neighbor_repulsion: f64 = 8.0, printed as "strengthNeighborRepulsion";
        range_neighbor_repulsion: f64 = 0.1, printed as "rangeNeighborRepulsion";
        wall_buffer_distance: f64 = 0.1, printed as "wallBufferDistance";
        time_gap: f64 = 1.06, printed as "timeGap";
        v0: f64 = 1.2, printed as "v0";
        radius: f64 = 0.2, printed as "radius";
        reaction_time: f64 = 0.3, printed as "reactionTime";
        anticipation_time: f64 = 1.0, printed as "anticipationTime";
        velocity: Vector = Vector::ZERO, printed as "velocity";
        /// Set by the model, see `Model::seed_agent_state`.
        rng: AgentRngSlot = None;
    }
}
