// SPDX-License-Identifier: LGPL-3.0-or-later
//! Exact predicates for the rare coordinates beyond the range `robust` can handle: so large or so
//! small that products over- or underflow.

use std::cmp::Ordering;

use crate::surface::Point3;

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
mod ffi {
    unsafe extern "C++" {
        include!("cgal-glue/src/predicates.hpp");

        fn orientation(coordinates: &[f64; 6]) -> i32;
        fn coplanar(coordinates: &[f64; 12]) -> bool;
    }
}

/// `CGAL::orientation(p, q, r)`: greater for a left turn, less for a right turn, equal for
/// collinear points.
pub fn orientation(p: [f64; 2], q: [f64; 2], r: [f64; 2]) -> Ordering {
    ffi::orientation(&[p[0], p[1], q[0], q[1], r[0], r[1]]).cmp(&0)
}

/// `CGAL::coplanar(p, q, r, s)`.
pub fn coplanar(points: [Point3; 4]) -> bool {
    let mut coordinates = [0.0; 12];
    for (xyz, p) in coordinates.as_chunks_mut::<3>().0.iter_mut().zip(points) {
        *xyz = [p.x, p.y, p.z];
    }
    ffi::coplanar(&coordinates)
}
