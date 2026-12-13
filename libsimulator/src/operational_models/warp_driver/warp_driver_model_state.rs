// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector, operational_models::agent_rng::AgentRngSlot};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WarpDriverModelState {
    pub orientation: Vector,
    pub radius: f64,
    pub v0: f64,
    pub stuck_time: f64,
    pub displacement_x: f64,
    pub displacement_y: f64,
    pub detour_time: f64,
    pub detour_side: i32,
    /// Set by the model, see `OperationalModel::seed_agent_state`.
    pub rng: AgentRngSlot,
}

impl Default for WarpDriverModelState {
    fn default() -> Self {
        Self {
            orientation: Vector::ZERO,
            radius: 0.15,
            v0: 1.2,
            stuck_time: 0.0,
            displacement_x: 0.0,
            displacement_y: 0.0,
            detour_time: 0.0,
            detour_side: 1,
            rng: None,
        }
    }
}

impl Display for WarpDriverModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "WarpDriver[orientation={}, radius={}, v0={}]",
            self.orientation,
            FmtDouble(self.radius),
            FmtDouble(self.v0)
        )
    }
}
