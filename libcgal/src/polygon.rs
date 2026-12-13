// SPDX-License-Identifier: LGPL-3.0-or-later
//! Algorithms on polygons in the plane.

use crate::Result;

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
pub(crate) mod ffi {
    /// Closed chains of points, all in one buffer. The first point of a ring is not repeated at its
    /// end.
    ///
    /// As a polygon with holes, the first ring is the outer boundary and the others are holes.
    #[derive(Clone, Debug, Default, PartialEq)]
    struct Rings {
        /// x, y of every point, ring after ring.
        coordinates: Vec<f64>,
        /// The number of points per ring.
        sizes: Vec<usize>,
    }

    /// What [`make_valid`](super::make_valid) found.
    #[derive(Debug)]
    enum RingsCheck {
        Valid,
        /// A ring has less than three points or touches itself.
        RingNotSimple,
        /// A hole does not lie strictly inside the boundary, or overlaps or touches another one.
        HolesMisplaced,
    }

    unsafe extern "C++" {
        include!("cgal-glue/src/polygon.hpp");

        fn is_simple(coordinates: &[f64]) -> Result<bool>;
        fn make_valid(rings: &mut Rings) -> Result<RingsCheck>;
        fn oriented_side(a: &Rings, b: &Rings) -> Result<i32>;
        fn clip(polygon: &Rings, area: &Rings) -> Result<Rings>;
    }
}

pub use ffi::{Rings, RingsCheck};

impl Rings {
    pub fn push(&mut self, ring: impl IntoIterator<Item = [f64; 2]>) {
        let before = self.coordinates.len();
        self.coordinates.extend(ring.into_iter().flatten());
        self.sizes.push((self.coordinates.len() - before) / 2);
    }

    pub fn iter(&self) -> impl Iterator<Item = &[[f64; 2]]> {
        let mut rest = self.coordinates.as_chunks::<2>().0;
        self.sizes.iter().map(move |&size| {
            let (ring, after) = rest.split_at(size);
            rest = after;
            ring
        })
    }
}

impl<Ring: IntoIterator<Item = [f64; 2]>> FromIterator<Ring> for Rings {
    fn from_iter<Iter: IntoIterator<Item = Ring>>(iter: Iter) -> Self {
        let mut rings = Self::default();
        for ring in iter {
            rings.push(ring);
        }
        rings
    }
}

/// How two polygons lie to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PolygonContact {
    /// Their interiors have points in common.
    Overlapping,
    /// Only their boundaries have points in common.
    Touching,
    Apart,
}

/// Whether the ring is simple, i.e. `CGAL::Polygon_2::is_simple()`: no edge touches another one
/// except its neighbours at their common vertex. The coordinates have to be finite.
pub fn is_simple(ring: &[[f64; 2]]) -> Result<bool> {
    Ok(ffi::is_simple(ring.as_flattened())?)
}

/// Checks a polygon with holes. If it is valid, its boundary becomes counterclockwise and its holes
/// clockwise; a ring that changes its direction keeps its first point. The coordinates have to be
/// finite.
pub fn make_valid(polygon: &mut Rings) -> Result<RingsCheck> {
    Ok(ffi::make_valid(polygon)?)
}

/// How two valid polygons with holes lie to each other.
pub fn contact(a: &Rings, b: &Rings) -> Result<PolygonContact> {
    Ok(match ffi::oriented_side(a, b)? {
        0 => PolygonContact::Touching,
        1 => PolygonContact::Overlapping,
        _ => PolygonContact::Apart,
    })
}

/// The part of `area`, a simple counterclockwise ring, inside of `polygon`, a valid polygon with
/// holes. Gives the outer boundary of every piece: its holes are dropped.
///
/// The cut is exact, the result is rounded to doubles.
pub fn clip(polygon: &Rings, area: &Rings) -> Result<Rings> {
    Ok(ffi::clip(polygon, area)?)
}
