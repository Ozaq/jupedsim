// SPDX-License-Identifier: LGPL-3.0-or-later
//! Shortest paths along the surface.

use cxx::UniquePtr;

use crate::{Result, Surface, surface::Point3};

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    /// What a point of a path lies on.
    #[derive(Debug)]
    enum Simplex {
        /// A halfedge the path crosses.
        Halfedge,
        /// A vertex the path runs through.
        Vertex,
        /// The inside of a face. Only where a path starts or ends.
        Face,
    }

    /// A point where a path may turn.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct PathPoint {
        on: Simplex,
        /// Of the halfedge, vertex or face.
        index: u32,
        /// On a halfedge: how far along it, from 0 at its source to 1 at its target.
        t: f64,
        point: Point3,
    }

    unsafe extern "C++" {
        include!("cgal-glue/src/shortest_path.hpp");
        include!("cgal-glue/src/surface.rs.h");

        type Point3 = crate::surface::ffi::Point3;
        type Surface = crate::surface::ffi::Surface;

        type ShortestPathTree;
        fn new_shortest_path_tree(
            surface: SharedPtr<Surface>,
            target: Point3,
        ) -> Result<UniquePtr<ShortestPathTree>>;
        fn trace(self: Pin<&mut ShortestPathTree>, source: Point3) -> Result<Vec<PathPoint>>;
        fn point_on_halfedge(self: &ShortestPathTree, halfedge: u32, t: f64) -> Result<Point3>;
    }
}

pub use ffi::{PathPoint, Simplex};

// SAFETY: the tree owns all its data except the mesh, which it only reads: that belongs to a
// `Surface`, which is `Sync` and kept alive by the tree. Nothing in it is bound to a thread.
unsafe impl Send for ffi::ShortestPathTree {}

/// The shortest paths along a surface to one target (`CGAL::Surface_mesh_shortest_path`).
pub struct ShortestPathTree(UniquePtr<ffi::ShortestPathTree>);

impl ShortestPathTree {
    /// `target` has to lie on the surface.
    pub fn new(surface: &Surface, target: Point3) -> Result<Self> {
        Ok(Self(ffi::new_shortest_path_tree(
            surface.0.clone(),
            target,
        )?))
    }

    /// The shortest path from `source`, a point on the surface, to the target. Both are part of
    /// it. Empty if there is none.
    pub fn trace(&mut self, source: Point3) -> Result<Vec<PathPoint>> {
        Ok(self.0.pin_mut().trace(source)?)
    }

    /// The point (1 - `t`) * source + `t` * target of a halfedge.
    pub fn point_on_halfedge(&self, halfedge: u32, t: f64) -> Result<Point3> {
        Ok(self.0.point_on_halfedge(halfedge, t)?)
    }
}

impl std::fmt::Debug for ShortestPathTree {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ShortestPathTree").finish_non_exhaustive()
    }
}
