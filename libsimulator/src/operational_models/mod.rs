// SPDX-License-Identifier: LGPL-3.0-or-later
//! The operational models: how far an agent moves in a step.
// A model's directory and main file share its name, as in the C++.
#![allow(clippy::module_inception)]

pub mod agent_rng;
mod anticipation_velocity_model;
mod collision_free_speed_model;
mod collision_free_speed_model_tordeux2016;
mod custom_model;
mod generalized_centrifugal_force_model;
mod motivation_collision_free_speed_model;
mod operational_model;
mod operational_model_state;
mod operational_model_type;
mod social_force_model;
mod warp_driver;

pub use anticipation_velocity_model::{AnticipationVelocityModel, AnticipationVelocityModelState};
pub use collision_free_speed_model::{CollisionFreeSpeedModel, CollisionFreeSpeedModelState};
pub use collision_free_speed_model_tordeux2016::{
    CollisionFreeSpeedModelTordeux2016, CollisionFreeSpeedModelTordeux2016State,
};
pub use custom_model::{CustomModelState, CustomState};
pub use generalized_centrifugal_force_model::{
    GeneralizedCentrifugalForceModel, GeneralizedCentrifugalForceModelState,
};
pub use motivation_collision_free_speed_model::{
    MotivationCollisionFreeSpeedModel, MotivationCollisionFreeSpeedModelState,
};
pub use operational_model::{OperationalModel, validate_constraint};
pub use operational_model_state::OperationalModelState;
pub use operational_model_type::OperationalModelType;
pub use social_force_model::{SocialForceModel, SocialForceModelState};
pub use warp_driver::{WarpDriverModel, WarpDriverModelState, WarpDriverParameters};
