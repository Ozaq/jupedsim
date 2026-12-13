// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{kernel::Vector, operational_models::model_state};

model_state! {
    pub struct SocialForceModelState, printed as "SFM" {
        velocity: Vector = Vector::ZERO, printed as "velocity";
        mass: f64 = 80.0, printed as "m";
        desired_speed: f64 = 0.8, printed as "v0";
        reaction_time: f64 = 0.5, printed as "tau";
        agent_scale: f64 = 2000.0, printed as "A_ped";
        obstacle_scale: f64 = 2000.0, printed as "A_obst";
        force_distance: f64 = 0.08, printed as "B";
        radius: f64 = 0.3, printed as "r";
    }
}
