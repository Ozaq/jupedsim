// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector, operational_models::agent_rng::AgentRngSlot};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnticipationVelocityModelState {
    pub orientation: Vector,
    pub strength_neighbor_repulsion: f64,
    pub range_neighbor_repulsion: f64,
    pub wall_buffer_distance: f64,
    pub anticipation_time: f64,
    pub reaction_time: f64,
    pub velocity: Vector,
    pub time_gap: f64,
    pub v0: f64,
    pub radius: f64,
    /// Set by the model, see `OperationalModel::seed_agent_state`.
    pub rng: AgentRngSlot,
}

impl Default for AnticipationVelocityModelState {
    fn default() -> Self {
        Self {
            orientation: Vector::ZERO,
            strength_neighbor_repulsion: 8.0,
            range_neighbor_repulsion: 0.1,
            wall_buffer_distance: 0.1,
            anticipation_time: 1.0,
            reaction_time: 0.3,
            velocity: Vector::ZERO,
            time_gap: 1.06,
            v0: 1.2,
            radius: 0.2,
            rng: None,
        }
    }
}

impl Display for AnticipationVelocityModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "AnticipationVelocityModel[orientation={}, strengthNeighborRepulsion={}, \
             rangeNeighborRepulsion={}, wallBufferDistance={}, timeGap={}, v0={}, radius={}, \
             reactionTime={}, anticipationTime={}, velocity={}]",
            self.orientation,
            FmtDouble(self.strength_neighbor_repulsion),
            FmtDouble(self.range_neighbor_repulsion),
            FmtDouble(self.wall_buffer_distance),
            FmtDouble(self.time_gap),
            FmtDouble(self.v0),
            FmtDouble(self.radius),
            FmtDouble(self.reaction_time),
            FmtDouble(self.anticipation_time),
            self.velocity
        )
    }
}
