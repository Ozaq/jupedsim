// SPDX-License-Identifier: LGPL-3.0-or-later
//! The JuPedSim simulator core.

pub mod aabb;
pub mod ellipse;
pub mod error;
pub mod fmt;
pub mod geometric_functions;
pub mod id_and_name;
pub mod kernel;
pub mod line_segment;
pub mod logger;
pub mod mathematics;
pub mod operational_models;
pub mod polygon;
pub mod predicates;
pub mod simulation_clock;
pub mod surface_mesh;
pub mod unique_id;

pub use error::{Error, Result};
