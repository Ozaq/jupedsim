// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{cmp::Ordering, fmt::Write as _};

use crate::{
    error::{Error, Result},
    fmt::FmtDouble,
    kernel::{Point, Vector, at_offset, offset_from_origin},
    mathematics::max,
    predicates::{Orientation, orientation},
};

/// The corners of a polygon without holes, in order. The first one is not repeated at the end.
pub type Ring = Vec<Point>;

/// A polygon with holes. Boundaries run counterclockwise, holes clockwise, unless stated
/// otherwise.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolyWithHoles {
    pub outer: Ring,
    pub holes: Vec<Ring>,
}

impl PolyWithHoles {
    /// All rings: the outer boundary, then the holes.
    pub fn rings(&self) -> impl Iterator<Item = &Ring> {
        std::iter::once(&self.outer).chain(&self.holes)
    }

    /// All vertices, ring by ring.
    pub fn vertices(&self) -> impl Iterator<Item = Point> {
        self.rings().flatten().copied()
    }
}

/// A simple polygon with counterclockwise boundary.
#[derive(Clone, Debug, PartialEq)]
pub struct Polygon {
    ring: Ring,
}

/// On which side of a polygon's boundary a point lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BoundedSide {
    Inside,
    Boundary,
    Outside,
}

impl Polygon {
    const MAX_COORDINATE: f64 = 1e300;

    /// A polygon given by its corners in either direction. A repeated closing point is dropped.
    pub fn new(points: &[Point]) -> Result<Self> {
        if points.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
            return Err(Error::InvalidValue(
                "Polygon coordinates must be finite".into(),
            ));
        }
        // CGAL dereferences a null pointer when the difference of two coordinates overflows.
        if points
            .iter()
            .any(|p| max(p.x.abs(), p.y.abs()) > Self::MAX_COORDINATE)
        {
            return Err(Error::InvalidValue(format!(
                "Polygon coordinates must not be larger than {:e}",
                Self::MAX_COORDINATE
            )));
        }
        let ring = match points {
            [first, middle @ .., last] if (*last - *first).is_zero_length() => {
                &points[..=middle.len()]
            }
            _ => points,
        };
        if ring.len() < 3 {
            return Err(Error::InvalidValue(
                "Polygon must have at least 3 points".into(),
            ));
        }
        let mut ring = ring.to_vec();

        if !is_simple(&ring)? {
            return Err(Error::InvalidValue("Polygon is not simple".into()));
        }

        match ring_orientation(&ring) {
            Orientation::Collinear => {
                return Err(Error::InvalidValue("Polygon may not be collinear.".into()));
            }
            Orientation::Clockwise => reverse_orientation(&mut ring),
            Orientation::Counterclockwise => {}
        }
        Ok(Self { ring })
    }

    /// Takes a ring known to be simple and counterclockwise as it is.
    pub fn from_valid_ring(ring: Ring) -> Self {
        Self { ring }
    }

    /// The corners, counterclockwise.
    pub fn ring(&self) -> &Ring {
        &self.ring
    }

    pub fn into_ring(self) -> Ring {
        self.ring
    }

    pub fn is_convex(&self) -> bool {
        is_convex(&self.ring)
    }

    /// Whether `p` lies in the polygon or on its boundary.
    pub fn is_inside(&self, p: Point) -> bool {
        bounded_side(&self.ring, p) != BoundedSide::Outside
    }

    /// The mean of the corners.
    pub fn centroid(&self) -> Point {
        let mut sum = Vector::ZERO;
        for &p in &self.ring {
            sum += offset_from_origin(p);
        }
        at_offset(sum / self.ring.len() as f64)
    }

    /// Center and radius of a circle around the centroid that contains the polygon.
    pub fn containing_circle(&self) -> (Point, f64) {
        let center = self.centroid();
        let radius = self
            .ring
            .iter()
            .fold(0.0, |distance, &p| max(distance, (center - p).norm()));
        (center, radius)
    }
}

/// Whether no edge of the ring touches another one, except its neighbours at their common corner.
pub fn is_simple(ring: &[Point]) -> Result<bool> {
    let coordinates: Vec<[f64; 2]> = ring.iter().map(|p| [p.x, p.y]).collect();
    Ok(cgal_glue::polygon::is_simple(&coordinates)?)
}

/// The direction in which the corners of a simple ring are given. The ring may not be empty.
pub fn ring_orientation(ring: &[Point]) -> Orientation {
    // As in CGAL: the turn at the lexicographically smallest corner.
    let mut smallest = 0;
    for index in 1..ring.len() {
        if ring[index] < ring[smallest] {
            smallest = index;
        }
    }
    let previous = (smallest + ring.len() - 1) % ring.len();
    let next = (smallest + 1) % ring.len();
    orientation(ring[previous], ring[smallest], ring[next])
}

/// Reverses the direction of the ring. Its first corner stays the first one.
pub fn reverse_orientation(ring: &mut [Point]) {
    if let Some(rest) = ring.get_mut(1..) {
        rest.reverse();
    }
}

/// `CGAL::is_convex_2`.
fn is_convex(ring: &[Point]) -> bool {
    let last = ring.len();
    if last < 3 {
        return true;
    }
    let mut first = 0;
    let (mut previous, mut current, mut next) = (0, 1, 2);
    while ring[previous] == ring[current] {
        current = next;
        next += 1;
        if next == last {
            return true;
        }
    }

    let mut has_clockwise_triples = false;
    let mut has_counterclockwise_triples = false;
    let mut order = ring[previous] < ring[current];
    let mut num_order_changes = 0;
    let after = |index: usize, first: usize| {
        if index + 1 == last { first } else { index + 1 }
    };

    loop {
        loop {
            match orientation(ring[previous], ring[current], ring[next]) {
                Orientation::Clockwise => has_clockwise_triples = true,
                Orientation::Counterclockwise => has_counterclockwise_triples = true,
                Orientation::Collinear => {
                    // Skip repeated points.
                    if ring[current] == ring[next] {
                        if next == first {
                            first = current;
                        }
                        next = after(next, first);
                        continue;
                    }
                }
            }
            break;
        }

        let new_order = ring[current] < ring[next];
        if order != new_order {
            num_order_changes += 1;
        }
        if num_order_changes > 2 {
            return false;
        }
        if has_clockwise_triples && has_counterclockwise_triples {
            return false;
        }

        previous = current;
        current = next;
        next = after(next, first);
        order = new_order;
        if previous == first {
            return true;
        }
    }
}

/// Compares coordinates like CGAL, which takes NaN for equal to everything.
fn compare(a: f64, b: f64) -> Ordering {
    a.partial_cmp(&b).unwrap_or(Ordering::Equal)
}

fn compare_x(p: Point, q: Point) -> Ordering {
    compare(p.x, q.x)
}

/// `CGAL::bounded_side_2`: shoots a horizontal ray from the point to the right and counts the
/// intersections with the edges. Horizontal edges do not count; of the others, the upper end
/// belongs to the edge and the lower one does not.
fn bounded_side(ring: &[Point], point: Point) -> BoundedSide {
    if ring.len() < 2 {
        return BoundedSide::Outside;
    }
    let mut is_inside = false;
    for (index, &current) in ring.iter().enumerate() {
        let next = ring[(index + 1) % ring.len()];
        let current_y = compare(current.y, point.y);
        let next_y = compare(next.y, point.y);
        // Where the point lies relative to the edge, seen horizontally.
        let side = match (current_y, next_y) {
            (Ordering::Less, Ordering::Less) | (Ordering::Greater, Ordering::Greater) => continue,
            (Ordering::Less, Ordering::Equal) => compare_x(point, next),
            (Ordering::Equal, Ordering::Less) => compare_x(point, current),
            (Ordering::Less, Ordering::Greater) => side_in_slab(point, current, next),
            (Ordering::Greater, Ordering::Less) => side_in_slab(point, next, current),
            (Ordering::Equal, Ordering::Equal) => {
                let on_edge = match compare_x(point, current) {
                    Ordering::Less => compare_x(point, next) != Ordering::Less,
                    Ordering::Equal => true,
                    Ordering::Greater => compare_x(point, next) != Ordering::Greater,
                };
                if on_edge {
                    return BoundedSide::Boundary;
                }
                continue;
            }
            // The lower end does not belong to the edge, but to the boundary.
            (Ordering::Equal, Ordering::Greater) => {
                if compare_x(point, current) == Ordering::Equal {
                    return BoundedSide::Boundary;
                }
                continue;
            }
            (Ordering::Greater, Ordering::Equal) => {
                if compare_x(point, next) == Ordering::Equal {
                    return BoundedSide::Boundary;
                }
                continue;
            }
        };
        match side {
            Ordering::Less => is_inside = !is_inside,
            Ordering::Equal => return BoundedSide::Boundary,
            Ordering::Greater => {}
        }
    }

    if is_inside {
        BoundedSide::Inside
    } else {
        BoundedSide::Outside
    }
}

/// Whether the point lies to the left of the edge from `low` to `high` (less), on it (equal) or to
/// its right (greater), for low.y < point.y < high.y.
fn side_in_slab(point: Point, low: Point, high: Point) -> Ordering {
    match (compare_x(point, low), compare_x(point, high)) {
        (Ordering::Less, Ordering::Less) => return Ordering::Less,
        (Ordering::Equal, Ordering::Equal) => return Ordering::Equal,
        (Ordering::Equal | Ordering::Greater, Ordering::Equal | Ordering::Greater) => {
            return Ordering::Greater;
        }
        _ => {}
    }
    match orientation(low, point, high) {
        Orientation::Counterclockwise => Ordering::Greater,
        Orientation::Clockwise => Ordering::Less,
        Orientation::Collinear => Ordering::Equal,
    }
}

/// The polygon as well-known text. Fails if `polygon` is empty.
pub fn as_wkt(polygon: &PolyWithHoles) -> Result<String> {
    if polygon.outer.is_empty() {
        return Err(Error::Internal("Empty polygon.".into()));
    }
    let mut wkt = String::from("POLYGON (");
    for (index, ring) in polygon.rings().enumerate() {
        if index > 0 {
            wkt += ", ";
        }
        wkt.push('(');
        for (index, q) in ring.iter().chain(ring.first()).enumerate() {
            if index > 0 {
                wkt += ", ";
            }
            let written = write!(wkt, "{} {}", FmtDouble(q.x), FmtDouble(q.y));
            debug_assert!(written.is_ok(), "writing to a String cannot fail");
        }
        wkt.push(')');
    }
    wkt.push(')');
    Ok(wkt)
}
