// SPDX-License-Identifier: LGPL-3.0-or-later
//! The JuPedSim simulator core.

#![forbid(unsafe_code)]
// What fails is an error for the caller. Tests may panic, see clippy.toml.
#![warn(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

pub mod aabb;
pub mod agent_generations;
pub mod agent_removal_system;
pub mod agent_view;
pub mod destination;
pub mod ellipse;
pub mod environment_query;
pub mod error;
pub mod floorfield_routing_engine;
pub mod fmt;
pub mod generic_agent;
pub mod geometric_functions;
pub mod geometry;
pub mod id_and_name;
pub mod kernel;
pub mod line_segment;
pub mod logger;
pub mod mathematics;
pub mod neighborhood_search;
pub mod operational_decision_system;
pub mod operational_models;
pub mod polygon;
pub mod predicates;
pub mod records;
pub mod route;
pub mod routing_engine;
pub mod routing_target;
pub mod simulation;
pub mod simulation_clock;
pub mod stage;
pub mod stage_description;
pub mod stage_manager;
pub mod strategical_desicion_system;
pub mod surface_mesh;
pub mod surface_mesh_shortest_path_routing_engine;
pub mod tactical_decision_system;
pub mod timing;
pub mod tracing;
pub mod unique_id;

pub use error::{Error, Result};
