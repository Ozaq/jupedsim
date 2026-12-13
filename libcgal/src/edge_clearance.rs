// SPDX-License-Identifier: LGPL-3.0-or-later
//! Finds walls that come too close to each other.

use crate::{Result, polygon::Rings};

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    unsafe extern "C++" {
        include!("cgal-glue/src/edge_clearance.hpp");

        type Rings = crate::polygon::ffi::Rings;
        fn find_edge_clearance_violation(
            polygon: &Rings,
            dist: f64,
            violation: &mut [f64; 2],
        ) -> Result<bool>;
    }
}

/// Finds a vertex of `polygon` closer than `dist` to an edge it is not an end point of.
///
/// Runs in O(n log^2 n) for n vertices, plus the pairs whose bounding boxes overlap.
pub fn find_edge_clearance_violation(polygon: &Rings, dist: f64) -> Result<Option<[f64; 2]>> {
    let mut violation = [0.0; 2];
    let found = ffi::find_edge_clearance_violation(polygon, dist, &mut violation)?;
    Ok(found.then_some(violation))
}
