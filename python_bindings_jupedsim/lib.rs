// SPDX-License-Identifier: LGPL-3.0-or-later
//! The native module `jupedsim.pyjupedsim`.
//!
//! The public API is the Python package around it, python_modules/jupedsim/jupedsim, which hands the
//! classes and functions without a leading underscore on to the user. The type stubs are
//! python_modules/jupedsim/jupedsim/pyjupedsim.pyi and have to be kept up to date by hand.
//!
//! Rules for what is in here:
//!
//! - Python code can run whenever a Python object is called, converted or dropped, and it may get
//!   back to the object whose method is running. So all classes are frozen, and nothing is borrowed or
//!   locked while Python code runs unless a second access is refused with an exception.
//! - Long calls release the interpreter lock (GIL). Threads that use the same simulation then take
//!   [`turns`], which is the only thing here that ever waits, and only without the GIL.
//! - Every call into the simulator that can fail goes through [`errors::call`], or through
//!   [`shared_simulation::SharedSimulation`] if it is one of a simulation.
//! - Code of users that the simulator calls runs in [`turns::run_python`].
//! - There is no `unsafe`.
#![forbid(unsafe_code)]
#![warn(clippy::unwrap_used)]
// The documentation comments are the docstrings, which are written for Sphinx.
#![allow(clippy::doc_lazy_continuation, clippy::doc_overindented_list_items)]

mod agent;
mod agent_view;
mod anticipation_velocity_model;
#[path = "temporary/boundary_index.rs"]
mod boundary_index;
mod build_info;
mod callback_views;
mod class;
mod collision_free_speed_model;
mod collision_free_speed_model_tordeux2016;
mod conversion;
mod errors;
mod generalized_centrifugal_force_model;
mod geometry;
mod geometry_builder;
mod gil_share;
mod late;
mod logging;
mod motivation_collision_free_speed_model;
mod operational_model_state;
mod python_model;
mod records;
mod region;
mod routing;
mod shared_simulation;
mod simulation;
mod social_force_model;
mod trace;
mod transition;
mod turns;
mod warp_driver_model;

use pyo3::{prelude::*, types::PyDict};

// Runs with the GIL in free-threaded interpreters, too. Simulations would be safe without it, as
// threads take turns. But the other classes answer with exceptions if two threads use them at once.
#[pymodule(gil_used = true)]
fn pyjupedsim(m: &Bound<'_, PyModule>) -> PyResult<()> {
    errors::register(m)?;
    logging::register(m)?;
    turns::register(m)?;
    build_info::register(m)?;
    trace::register(m)?;
    python_model::register(m)?;
    generalized_centrifugal_force_model::register(m)?;
    collision_free_speed_model_tordeux2016::register(m)?;
    collision_free_speed_model::register(m)?;
    motivation_collision_free_speed_model::register(m)?;
    anticipation_velocity_model::register(m)?;
    social_force_model::register(m)?;
    warp_driver_model::register(m)?;
    agent_view::register(m)?;
    region::register(m)?;
    geometry::register(m)?;
    routing::register(m)?;
    agent::register(m)?;
    transition::register(m)?;
    simulation::register(m)?;
    boundary_index::register(m)?;
    geometry_builder::register(m)?;
    export_public_names(m)
}

/// Sets `__all__`.
fn export_public_names(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let names: Bound<'_, PyDict> = m.dict();
    let mut names: Vec<String> = names.keys().extract()?;
    names.retain(|name| !name.starts_with('_'));
    names.sort();
    m.setattr("__all__", names)
}
