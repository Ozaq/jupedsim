// SPDX-License-Identifier: LGPL-3.0-or-later
//! Exact geometric predicates.
//!
//! They agree with those of CGAL's `Exact_predicates_inexact_constructions_kernel` for all finite
//! coordinates: both are exact. Only `do_intersect` needs care, where CGAL's case analysis is
//! followed so that degenerate segments behave the same.

use std::cmp::Ordering;

use robust::{Coord, Coord3D};

use crate::{
    kernel::{Point, Point3},
    line_segment::LineSegment,
    mathematics::{max, min},
};

/// How three points turn, or on which side of a line a point lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Orientation {
    /// A right turn.
    Clockwise,
    Collinear,
    /// A left turn.
    Counterclockwise,
}

impl Orientation {
    fn of_sign(value: f64) -> Self {
        if value > 0.0 {
            Self::Counterclockwise
        } else if value < 0.0 {
            Self::Clockwise
        } else {
            Self::Collinear
        }
    }
}

/// Whether products of up to three such coordinates neither overflow nor lose bits to underflow,
/// which `robust` relies on.
fn is_in_safe_range(coordinate: f64) -> bool {
    coordinate == 0.0 || (1e-70..1e90).contains(&coordinate.abs())
}

/// The turn taken at `q` on the way from `p` over `q` to `r`.
pub fn orientation(p: Point, q: Point, r: Point) -> Orientation {
    // The filter CGAL tries first. It decides almost all cases.
    let pq = q - p;
    let pr = r - p;
    let det = pq.determinant(pr);
    // Unlike `f64::max`, this treats NaN as CGAL does.
    let max_x = max(pq.x.abs(), pr.x.abs());
    let max_y = max(pq.y.abs(), pr.y.abs());
    let (lower, upper) = if max_x > max_y {
        (max_y, max_x)
    } else {
        (max_x, max_y)
    };
    if lower < 1e-146 {
        if lower == 0.0 {
            return Orientation::Collinear;
        }
    } else if upper < 1e153 {
        let eps = 8.8872057372592798e-16 * lower * upper;
        if det > eps {
            return Orientation::Counterclockwise;
        }
        if det < -eps {
            return Orientation::Clockwise;
        }
    }
    exact_orientation(p, q, r)
}

#[cold]
fn exact_orientation(p: Point, q: Point, r: Point) -> Orientation {
    let coordinates = [p.x, p.y, q.x, q.y, r.x, r.y];
    if coordinates.into_iter().all(is_in_safe_range) {
        let coord = |p: Point| Coord { x: p.x, y: p.y };
        Orientation::of_sign(robust::orient2d(coord(p), coord(q), coord(r)))
    } else {
        match cgal_glue::predicates::orientation([p.x, p.y], [q.x, q.y], [r.x, r.y]) {
            Ordering::Less => Orientation::Clockwise,
            Ordering::Equal => Orientation::Collinear,
            Ordering::Greater => Orientation::Counterclockwise,
        }
    }
}

/// Whether four points lie in one plane.
pub fn coplanar(p: Point3, q: Point3, r: Point3, s: Point3) -> bool {
    let coord = |p: Point3| Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    };
    if [p, q, r, s]
        .into_iter()
        .flat_map(|p| [p.x, p.y, p.z])
        .all(is_in_safe_range)
    {
        robust::orient3d(coord(p), coord(q), coord(r), coord(s)) == 0.0
    } else {
        cgal_glue::predicates::coplanar([p, q, r, s])
    }
}

/// Whether three points in space lie on one line.
pub fn collinear(p: Point3, q: Point3, r: Point3) -> bool {
    // Exactly if their projections onto all three coordinate planes do.
    let projections: [fn(Point3) -> Point; 3] = [
        |p| Point::new(p.x, p.y),
        |p| Point::new(p.x, p.z),
        |p| Point::new(p.y, p.z),
    ];
    projections
        .into_iter()
        .all(|onto| orientation(onto(p), onto(q), onto(r)) == Orientation::Collinear)
}

/// Whether two segments have a point in common.
///
/// Follows `CGAL::do_intersect(Segment_2, Segment_2)`.
pub fn do_intersect(a: LineSegment, b: LineSegment) -> bool {
    let (a_low, a_high) = (min(a.p1.y, a.p2.y), max(a.p1.y, a.p2.y));
    let (b_low, b_high) = (min(b.p1.y, b.p2.y), max(b.p1.y, b.p2.y));
    if a_high < b_low || b_high < a_low {
        return false;
    }
    let sorted = |s: LineSegment| {
        if s.p1 < s.p2 {
            (s.p1, s.p2)
        } else {
            (s.p2, s.p1)
        }
    };
    let (a1, a2) = sorted(a);
    let (b1, b2) = sorted(b);
    if a2 < b1 || b2 < a1 {
        return false;
    }
    match compare_xy(a1, b1) {
        Ordering::Equal => true,
        Ordering::Less => overlapping_segments_intersect((a1, a2), (b1, b2)),
        Ordering::Greater => overlapping_segments_intersect((b1, b2), (a1, a2)),
    }
}

/// Lexicographic comparison. The coordinates are finite, so it is total.
fn compare_xy(p: Point, q: Point) -> Ordering {
    p.partial_cmp(&q).unwrap_or(Ordering::Equal)
}

/// Whether two segments intersect, both given from their smaller to their larger end and the first
/// one starting before the second one.
fn overlapping_segments_intersect(
    (first1, first2): (Point, Point),
    (second1, second2): (Point, Point),
) -> bool {
    match compare_xy(first2, second1) {
        Ordering::Less => false,
        Ordering::Equal => true,
        Ordering::Greater => match compare_xy(first2, second2) {
            Ordering::Less => crossing_segments_intersect(first1, first2, second1, second2),
            Ordering::Equal => true,
            Ordering::Greater => contained_segments_intersect(first1, first2, second1, second2),
        },
    }
}

/// For p1 < p3 < p2 < p4.
fn crossing_segments_intersect(p1: Point, p2: Point, p3: Point, p4: Point) -> bool {
    match orientation(p1, p2, p3) {
        Orientation::Collinear => true,
        Orientation::Counterclockwise => orientation(p3, p4, p2) != Orientation::Clockwise,
        Orientation::Clockwise => orientation(p3, p4, p2) != Orientation::Counterclockwise,
    }
}

/// For p1 < p3 <= p4 < p2.
fn contained_segments_intersect(p1: Point, p2: Point, p3: Point, p4: Point) -> bool {
    match orientation(p1, p2, p3) {
        Orientation::Collinear => true,
        side => orientation(p1, p2, p4) != side,
    }
}
