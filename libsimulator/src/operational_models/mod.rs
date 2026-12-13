// SPDX-License-Identifier: LGPL-3.0-or-later
//! The operational models: how far an agent moves in a step.
//!
//! "How to add an operational model" in CONTRIBUTING.md explains how to write a new one, starting from
//! the complete model in `example_model.rs`.
//!
//! - [`Model`] is the trait that a model implements, with the type of the state of its agents.
//! - `model_state!` declares such a state, see `model_state.rs`.
//! - The table in `operational_model_state.rs` lists all models.
//! - [`OperationalModel`] is what the simulation makes of a [`Model`].
// A model's directory and main file share its name, as in the C++.
#![allow(clippy::module_inception)]

pub mod agent_rng;
mod anticipation_velocity_model;
mod collision_free_speed_model;
mod collision_free_speed_model_tordeux2016;
mod custom_model;
#[cfg(test)]
mod example_model;
mod generalized_centrifugal_force_model;
mod model_state;
mod motivation_collision_free_speed_model;
mod operational_model;
mod operational_model_state;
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
pub use model_state::{AgentState, ModelState};
pub use motivation_collision_free_speed_model::{
    MotivationCollisionFreeSpeedModel, MotivationCollisionFreeSpeedModelState,
};
pub use operational_model::{Model, OperationalModel, validate_constraint};
pub use operational_model_state::{OperationalModelState, OperationalModelType};
pub use social_force_model::{SocialForceModel, SocialForceModelState};
pub use warp_driver::{WarpDriverModel, WarpDriverModelState, WarpDriverParameters};

// For the models only.
use model_state::model_state;
use operational_model::{validate_limited_overlap, validate_no_contact};
