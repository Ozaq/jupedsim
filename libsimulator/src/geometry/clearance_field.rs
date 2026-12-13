// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use crate::{error::Result, kernel::Point, line_segment::LineSegment};

/// The clearance field is a precomputed field discretized into a grid of cells, which remains
/// immutable during the iteration. For each cell, it stores a lower bound on the distance to the
/// nearest wall or seam of the region.
///
/// When a query asks for walls in a certain radius, the clearance field can be used to quickly
/// determine if there are any walls or seams within that radius. If the clearance value for a cell
/// is greater than the query radius, the query can exit early without further computation.
/// Currently, the clearance field is used for the call walls_nearby or walls_nearby_within_radius in
/// the BoundaryIndex class, as well as the no_geometry_between filter in the RoutingEngine class. By
/// treating seams as walls, the clearance field still holds as a lower bound on the distance to
/// nearest wall in the neighboring region.
///
/// All fields are initialized to a maximum clearance value and by iterating over all segments of the
/// region, the clearance values are updated to reflect the actual distance bound to the nearest
/// segment.
#[derive(Clone, Debug)]
pub struct ClearanceField {
    cell_size: f64,
    rasters: Vec<Raster>,
}

#[derive(Clone, Debug, Default)]
struct Raster {
    origin: Point,
    width: i64,
    height: i64,
    /// Row-major, width * height entries.
    values: Vec<f32>,
}

impl ClearanceField {
    pub const DEFAULT_CELL_SIZE: f64 = 0.5;
    pub const DEFAULT_MAX_CLEARANCE: f64 = 5.0;

    /// `segments_per_region`: all walls and seams of each region, indexed by region id.
    pub fn new(
        segments_per_region: &[Vec<LineSegment>],
        cell_size: f64,
        max_clearance: f64,
    ) -> Result<Self> {
        todo!()
    }

    /// Lower bound on the distance from `p` to the nearest segment of region `region`.
    /// Fails with `Error::Internal` for an unknown `region`, and for a `p` outside the region's
    /// bounding box (NaN included).
    pub fn clearance(&self, region: usize, p: Point) -> Result<f64> {
        todo!()
    }
}
