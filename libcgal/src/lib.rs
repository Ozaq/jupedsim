// SPDX-License-Identifier: LGPL-3.0-or-later
//! The CGAL algorithms JuPedSim needs, behind a `cxx` bridge.
//!
//! Whatever constructs points exactly or runs a CGAL algorithm stays in C++, verbatim, behind one
//! coarse call. Everything else, predicates included, is Rust in the `simulator` crate.
//!
//! One module per topic. Each holds its bridge (private module `ffi`) and the Rust API over it; its
//! C++ lies next to it in a `.hpp` and a `.cpp` of the same name. Plain data crosses the bridge,
//! except for opaque handles such as [`Surface`].

#![warn(clippy::unwrap_used)]

pub mod edge_clearance;
pub mod mesh_processing;
pub mod polygon;
pub mod predicates;
pub mod shortest_path;
pub mod surface;
pub mod triangulation;
pub mod visibility;

pub use shortest_path::ShortestPathTree;
pub use surface::{Surface, SurfaceBuilder};

/// A C++ exception, with the text of its `what()`.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct Error(String);

impl From<cxx::Exception> for Error {
    fn from(exception: cxx::Exception) -> Self {
        Self(exception.what().to_owned())
    }
}

pub type Result<T> = std::result::Result<T, Error>;
