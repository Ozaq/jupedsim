// SPDX-License-Identifier: LGPL-3.0-or-later
//! Algorithms on polygons in the plane.

use crate::Result;

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    unsafe extern "C++" {
        include!("cgal-glue/src/polygon.hpp");

        fn is_simple(coordinates: &[f64]) -> Result<bool>;
    }
}

/// Whether the ring is simple, i.e. `CGAL::Polygon_2::is_simple()`: no edge touches another one
/// except its neighbours at their common vertex. The coordinates have to be finite.
pub fn is_simple(ring: &[[f64; 2]]) -> Result<bool> {
    Ok(ffi::is_simple(ring.as_flattened())?)
}
