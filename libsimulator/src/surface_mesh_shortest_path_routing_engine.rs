// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::sync::Arc;

use crate::{
    error::Result,
    geometry::{Geometry, Location},
    kernel::{Point3, Vector},
};

/// Point-to-point shortest paths along the surface.
///
/// The sequence tree of the last target is kept, so asking for the same target again in a row does
/// not rebuild it.
pub struct SurfaceMeshShortestPathRoutingEngine {
    geometry: Arc<Geometry>,
    wall_clearance: f64,
}

impl SurfaceMeshShortestPathRoutingEngine {
    pub const DEFAULT_WALL_CLEARANCE: f64 = 0.2;

    /// `wall_clearance`: how far a route is held off the wall corners it turns on.
    pub fn new(geometry: Arc<Geometry>, wall_clearance: f64) -> Result<Self> {
        todo!()
    }

    /// True iff `location` projects onto the walkable surface.
    pub fn is_valid_location(&self, location: Point3) -> Result<bool> {
        self.geometry.is_valid_location(location)
    }

    /// Compute the shortest path from `source` to `target`, held off wall corners by the engine's
    /// wall clearance. Includes `source` as first and `target` as last element.
    pub fn get_shortest_path(&mut self, source: Point3, target: Point3) -> Result<Vec<Point3>> {
        todo!()
    }

    /// Unit vector from `from` along the route to `to`, projected to x/y. Zero once `from` has
    /// reached `to`.
    pub fn get_orientation(&mut self, from: &Location, to: &Location) -> Result<Vector> {
        todo!()
    }

    pub fn wall_clearance(&self) -> f64 {
        self.wall_clearance
    }
}
