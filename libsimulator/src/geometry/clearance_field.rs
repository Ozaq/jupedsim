// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{
    error::{Error, Result, vec_with_room},
    geometry::RegionId,
    kernel::Point,
    line_segment::LineSegment,
    mathematics::{clamp, max, min},
};

/// Taken off every stored bound. Covers float storage (relative error ~6e-8 on values of a few
/// metres) and points that round into a neighbouring cell on lookup.
const SAFETY_MARGIN: f64 = 1e-5;

/// The clearance field is a precomputed field discretized into a grid of cells, which remains
/// immutable during the iteration. For each cell, it stores a lower bound on the distance to the
/// nearest wall or seam of the region.
///
/// When a query asks for walls in a certain radius, the clearance field can be used to quickly
/// determine if there are any walls or seams within that radius. If the clearance value for a cell
/// is greater than the query radius, the query can exit early without further computation.
/// Currently, the clearance field is used for the call walls_nearby_within_radius in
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
        let rasters = segments_per_region
            .iter()
            .map(|segments| Raster::new(segments, cell_size, max_clearance))
            .collect::<Result<_>>()?;
        Ok(Self { cell_size, rasters })
    }

    /// Lower bound on the distance from `p` to the nearest segment of region `region`.
    /// Fails with `Error::Internal` for an unknown `region`, and for a `p` outside the region's
    /// bounding box (NaN included).
    pub fn clearance(&self, region: RegionId, p: Point) -> Result<f64> {
        let Some(raster) = self.rasters.get(region.0) else {
            return Err(Error::Internal(format!(
                "ClearanceField: region id {region} out of range"
            )));
        };
        let fx = ((p.x - raster.origin.x) / self.cell_size).floor();
        let fy = ((p.y - raster.origin.y) / self.cell_size).floor();
        // Also rejects NaN: every comparison with it is false.
        if !(fx >= 0.0 && fy >= 0.0 && fx < raster.width as f64 && fy < raster.height as f64) {
            return Err(Error::Internal(format!(
                "ClearanceField: point {p} is outside the bounding box of region {region}"
            )));
        }
        Ok(f64::from(raster.values[raster.index(fx as i64, fy as i64)]))
    }
}

impl Raster {
    fn new(segments: &[LineSegment], cell_size: f64, max_clearance: f64) -> Result<Self> {
        if segments.is_empty() {
            return Ok(Self::default());
        }
        // Any point of a cell is at most half the cell diagonal away from the cell centre, so the
        // distance from the centre minus that is a bound for the whole cell.
        let half_diagonal = cell_size * 0.5_f64.sqrt();
        let reach = max_clearance + half_diagonal;

        let (mut xmin, mut ymin) = (f64::MAX, f64::MAX);
        let (mut xmax, mut ymax) = (f64::MIN, f64::MIN);
        for p in segments.iter().flat_map(|s| [s.p1, s.p2]) {
            xmin = min(xmin, p.x);
            ymin = min(ymin, p.y);
            xmax = max(xmax, p.x);
            ymax = max(ymax, p.y);
        }
        // The walls and seams enclose the region, so their bounding box covers all of it.
        let width = ((xmax - xmin) / cell_size).floor() as i64 + 1;
        let height = ((ymax - ymin) / cell_size).floor() as i64 + 1;
        let len = (width * height) as usize;
        let mut values = vec_with_room(len, "cells of a clearance field")?;
        values.resize(len, max_clearance as f32);
        let mut raster = Self {
            origin: Point::new(xmin, ymin),
            width,
            height,
            values,
        };

        let to_index = |v: f64, origin: f64, size: i64| {
            clamp(((v - origin) / cell_size).floor() as i64, 0, size - 1)
        };
        // Only cells whose centre lies within 'reach' of a segment can be closer than
        // 'max_clearance' to it, and all of those lie in the segment's box grown by 'reach'.
        for s in segments {
            let x0 = to_index(min(s.p1.x, s.p2.x) - reach, xmin, width);
            let x1 = to_index(max(s.p1.x, s.p2.x) + reach, xmin, width);
            let y0 = to_index(min(s.p1.y, s.p2.y) - reach, ymin, height);
            let y1 = to_index(max(s.p1.y, s.p2.y) + reach, ymin, height);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let centre = Point::new(
                        xmin + (x as f64 + 0.5) * cell_size,
                        ymin + (y as f64 + 0.5) * cell_size,
                    );
                    let bound = s.dist_to(centre) - half_diagonal - SAFETY_MARGIN;
                    let index = raster.index(x, y);
                    let value = &mut raster.values[index];
                    *value = min(*value, max(bound, 0.0) as f32);
                }
            }
        }
        Ok(raster)
    }

    /// Where the value of a cell of the raster is stored.
    fn index(&self, x: i64, y: i64) -> usize {
        (y * self.width + x) as usize
    }
}
