// SPDX-License-Identifier: LGPL-3.0-or-later
//! Polygons on their way to CGAL and back.

use cgal_glue::polygon::Rings;

use crate::{
    kernel::Point,
    polygon::{PolyWithHoles, Ring},
};

pub fn ring_as_rings(ring: &[Point]) -> Rings {
    [ring].into_iter().map(coordinates).collect()
}

pub fn polygon_as_rings(polygon: &PolyWithHoles) -> Rings {
    polygon.rings().map(|ring| coordinates(ring)).collect()
}

fn coordinates(ring: &[Point]) -> impl Iterator<Item = [f64; 2]> {
    ring.iter().map(|p| [p.x, p.y])
}

pub fn as_rings(rings: &Rings) -> impl Iterator<Item = Ring> {
    rings
        .iter()
        .map(|ring| ring.iter().map(|&[x, y]| Point::new(x, y)).collect())
}

/// The first ring is the outer boundary.
pub fn as_polygon(rings: &Rings) -> PolyWithHoles {
    let mut rings = as_rings(rings);
    PolyWithHoles {
        outer: rings.next().unwrap_or_default(),
        holes: rings.collect(),
    }
}
