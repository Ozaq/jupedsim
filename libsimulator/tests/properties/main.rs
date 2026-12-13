// SPDX-License-Identifier: LGPL-3.0-or-later
//! Properties checked on generated input, against brute force or against invariants.
//!
//! Not in the C++ suite. The generator runs from a fixed seed, so that a failure in CI can be
//! repeated. Wider searches:
//!
//! ```sh
//! PROPTEST_CASES=20000 PROPTEST_RNG_SEED=$RANDOM cargo test --release -p simulator --test properties
//! ```
mod common;
mod exact;
mod fmt_double;
mod geometry_builder;
mod neighborhood_search;
mod polygon;
mod segment_grid;
mod simulation;
