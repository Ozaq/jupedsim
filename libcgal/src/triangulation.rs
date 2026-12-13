// SPDX-License-Identifier: LGPL-3.0-or-later
//! Triangulation of polygons.

use crate::{Result, polygon::Rings};

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    unsafe extern "C++" {
        include!("cgal-glue/src/triangulation.hpp");

        type Rings = crate::polygon::ffi::Rings;
        fn triangulate(rings: &Rings, corners: &mut Vec<u32>) -> Result<bool>;
    }
}

/// Triangulates a polygon with holes, none of its rings empty, by a constrained Delaunay
/// triangulation.
///
/// Gives the corners of the triangles, counterclockwise, as indices into the points of all rings
/// taken together. `None` if the rings intersect each other.
pub fn triangulate(polygon: &Rings) -> Result<Option<Vec<[u32; 3]>>> {
    let mut corners = Vec::new();
    let fits = ffi::triangulate(polygon, &mut corners)?;
    Ok(fits.then(|| corners.as_chunks().0.to_vec()))
}
