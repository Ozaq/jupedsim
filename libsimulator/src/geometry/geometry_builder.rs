// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::sync::Arc;

use crate::{
    error::Result, geometry::Geometry, kernel::Point3, line_segment::LineSegment,
    polygon::PolyWithHoles,
};

/// Assembles the walkable area of a simulation and creates the [`Geometry`] from it.
///
/// Flat regions (floors) are added with [`Self::add_region`] and joined by inclined connectors
/// (stairs, ramps) with [`Self::connect_regions`]. Each call validates its own input right away;
/// [`Self::build`] validates what needs all regions at once and creates the geometry. After a
/// successful `build()`, the builder cannot be used any more. Regions cannot be removed.
///
/// Every stored vertex is an input double; the builder never constructs a point, and connectors
/// reuse the vertices of the regions they join. Predicates on them are exact. Algorithms that
/// construct new points and test them again (Boolean set operations, sweeps, arrangements) run with
/// CGAL's exact constructions, as inexact ones may crash or give wrong answers there.
#[derive(Clone, Debug, Default)]
pub struct GeometryBuilder {
    global_vertices: Vec<Point3>,
    regions: Vec<Region>,
    built: bool,
}

#[derive(Clone, Debug)]
struct Region {
    /// Boundary (index 0) + holes as indices into the global vertices.
    polygons: Vec<Vec<usize>>,
    /// `None` for connectors, which are inclined instead of flat.
    height: Option<f64>,
    /// Polygons projected to x/y.
    poly_with_holes: PolyWithHoles,
    /// Empty if the region has no name.
    name: String,
    /// The regions connected to this one, in the order they were, each with the global vertex ids
    /// of the shared edge.
    seams: Vec<(usize, [usize; 2])>,
}

impl Region {
    /// Connectors may not be connected again.
    fn is_connectable(&self) -> bool {
        self.height.is_some()
    }
}

/// Minimum distance in meters between the walls of a region or connector, and between any two
/// vertices of the geometry in 3D.
const MIN_CLEARANCE: f64 = 0.025;
/// Largest absolute coordinate or height in meters, to avoid a loss in precision.
const MAX_COORDINATE: f64 = 1e5;
/// Sine of the largest angle between the seams of a connector between two heights
/// (about 0.01 degrees, i.e. 1.7 mm over 10 m).
const MAX_SEAM_ANGLE_SINE: f64 = 1.75e-4;
/// Heights closer than this in meters count as the same height, so that float noise like
/// 0.1 + 0.2 != 0.3 neither lets floors overlap nor tilts a flat connector.
const HEIGHT_TOLERANCE: f64 = 1e-6;
/// Smallest height difference in meters between floors above each other.
const MIN_HEADROOM: f64 = 1.5;

impl GeometryBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a flat region and returns its id. The rings of `polygon` may wind either way.
    /// `name` is unique among the regions and connectors of the geometry, unless empty, which means
    /// no name.
    pub fn add_region(
        &mut self,
        polygon: &PolyWithHoles,
        height: f64,
        name: &str,
    ) -> Result<usize> {
        todo!()
    }

    /// Adds a connector from an edge of one region to an edge of another and returns its id. For
    /// `name` see [`Self::add_region`].
    pub fn connect_regions(
        &mut self,
        from_region: usize,
        from: LineSegment,
        to_region: usize,
        to: LineSegment,
        name: &str,
    ) -> Result<usize> {
        todo!()
    }

    /// Creates the geometry from the regions and connections added so far. After success, the
    /// builder cannot be used any more; after an error, it is left unchanged.
    /// Validates what needs the whole input: all vertices need a clearance of `MIN_CLEARANCE`, and
    /// the resulting surface must be walkable, free of faces passing through each other and
    /// connected.
    /// Fails if the input does not form a valid geometry.
    pub fn build(&mut self) -> Result<Arc<Geometry>> {
        todo!()
    }
}
