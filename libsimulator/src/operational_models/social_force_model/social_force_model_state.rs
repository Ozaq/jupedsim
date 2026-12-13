// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, kernel::Vector};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SocialForceModelState {
    pub velocity: Vector,
    pub mass: f64,
    pub desired_speed: f64,
    pub reaction_time: f64,
    pub agent_scale: f64,
    pub obstacle_scale: f64,
    pub force_distance: f64,
    pub radius: f64,
}

impl Default for SocialForceModelState {
    fn default() -> Self {
        Self {
            velocity: Vector::ZERO,
            mass: 80.0,
            desired_speed: 0.8,
            reaction_time: 0.5,
            agent_scale: 2000.0,
            obstacle_scale: 2000.0,
            force_distance: 0.08,
            radius: 0.3,
        }
    }
}

impl Display for SocialForceModelState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "SFM[velocity={}, m={}, v0={}, tau={}, A_ped={}, A_obst={}, B={}, r={}]",
            self.velocity,
            FmtDouble(self.mass),
            FmtDouble(self.desired_speed),
            FmtDouble(self.reaction_time),
            FmtDouble(self.agent_scale),
            FmtDouble(self.obstacle_scale),
            FmtDouble(self.force_distance),
            FmtDouble(self.radius)
        )
    }
}
