// SPDX-License-Identifier: LGPL-3.0-or-later
//! Polygons with whole coordinates, in quarter meters, against exact integer arithmetic.
use proptest::prelude::*;
use simulator::{
    kernel::Point,
    polygon::{Polygon, is_simple, ring_orientation},
    predicates::Orientation,
};

use crate::exact::{Unit, cross, on_box, touch};

fn point((x, y): Unit) -> Point {
    Point::new(x as f64 / 4.0, y as f64 / 4.0)
}

fn points(ring: &[Unit]) -> Vec<Point> {
    ring.iter().copied().map(point).collect()
}

/// Twice the area, positive for a ring that runs counterclockwise.
fn double_area(ring: &[Unit]) -> i128 {
    ring.iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(a, b)| i128::from(a.0) * i128::from(b.1) - i128::from(b.0) * i128::from(a.1))
        .sum()
}

fn edges(ring: &[Unit]) -> Vec<(Unit, Unit)> {
    ring.iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(&a, &b)| (a, b))
        .collect()
}

/// Whether the corners are all different, and no edge touches another, except the next one in
/// the corner they share. A next edge that doubles back along the one before touches it along a
/// stretch.
fn is_simple_by_brute_force(ring: &[Unit]) -> bool {
    let count = ring.len();
    if (0..count).any(|i| (i + 1..count).any(|j| ring[i] == ring[j])) {
        return false;
    }
    for i in 0..count {
        let (p, q, r) = (ring[i], ring[(i + 1) % count], ring[(i + 2) % count]);
        let towards_p = (i128::from(p.0 - q.0), i128::from(p.1 - q.1));
        let towards_r = (i128::from(r.0 - q.0), i128::from(r.1 - q.1));
        if cross(p, q, r) == 0 && towards_p.0 * towards_r.0 + towards_p.1 * towards_r.1 > 0 {
            return false;
        }
    }
    let edges = edges(ring);
    for i in 0..count {
        for j in i + 2..count {
            let neighbours = i == 0 && j == count - 1;
            if !neighbours && touch(edges[i], edges[j]) {
                return false;
            }
        }
    }
    true
}

/// Where a point lies to a ring, as `Polygon::is_inside` sees it: inside or on the boundary.
/// Counts the crossings of a ray to the right, with the coordinates doubled so that the points
/// can lie between the corners.
fn is_inside_by_brute_force(ring: &[Unit], p: Unit) -> bool {
    let ring: Vec<Unit> = ring.iter().map(|&(x, y)| (2 * x, 2 * y)).collect();
    let mut inside = false;
    for (a, b) in edges(&ring) {
        if cross(a, b, p) == 0 && on_box(p, a, b) {
            return true;
        }
        // The upper end of an edge belongs to it, the lower end does not.
        if (a.1 <= p.1) != (b.1 <= p.1) {
            let turn = cross(a, b, p);
            if (b.1 > a.1) == (turn > 0) {
                inside = !inside;
            }
        }
    }
    inside
}

fn is_convex_by_brute_force(ring: &[Unit]) -> bool {
    let mut turns = ring
        .iter()
        .zip(ring.iter().cycle().skip(1))
        .zip(ring.iter().cycle().skip(2))
        .map(|((&a, &b), &c)| cross(a, b, c).signum())
        .filter(|&turn| turn != 0);
    turns
        .next()
        .is_none_or(|first| turns.all(|turn| turn == first))
}

/// A polygon without holes that is simple by construction and runs counterclockwise: between two
/// polylines that go from left to right and do not touch, one lies above the other.
fn monotone_rings() -> impl Strategy<Value = Vec<Unit>> {
    (
        prop::collection::btree_set(-20_i64..=20, 2..7),
        prop::collection::vec((-12_i64..=12, 1_i64..=10), 7),
    )
        .prop_map(|(columns, heights)| {
            let corners: Vec<_> = columns
                .into_iter()
                .zip(heights)
                .map(|(x, (low, gap))| ((x, low), (x, low + gap)))
                .collect();
            let lower = corners.iter().map(|&(low, _)| low);
            let upper = corners.iter().rev().map(|&(_, high)| high);
            lower.chain(upper).collect()
        })
}

fn start_and_direction(ring: Vec<Unit>, start: usize, reversed: bool) -> Vec<Unit> {
    let mut ring = ring;
    let length = ring.len();
    ring.rotate_left(start % length);
    if reversed {
        ring.reverse();
    }
    ring
}

proptest! {
    #![proptest_config(crate::common::config(500))]

    #[test]
    fn a_polygon_is_counterclockwise_whichever_way_it_was_given(
        ring in monotone_rings(),
        start in 0_usize..20,
        reversed in any::<bool>(),
    ) {
        let given = start_and_direction(ring.clone(), start, reversed);
        let polygon = Polygon::new(&points(&given)).map_err(|e| TestCaseError::fail(e.to_string()))?;
        let corners = polygon.ring();
        prop_assert_eq!(corners.len(), given.len());
        let units: Vec<Unit> = corners.iter().map(|p| ((p.x * 4.0) as i64, (p.y * 4.0) as i64)).collect();
        prop_assert!(double_area(&units) > 0);
        prop_assert_eq!(ring_orientation(corners), Orientation::Counterclockwise);
        prop_assert_eq!(ring_orientation(&points(&given)) == Orientation::Counterclockwise, double_area(&given) > 0);
        // The same corners, in the same order, from some corner on.
        let doubled: Vec<_> = ring.iter().chain(&ring).copied().collect();
        prop_assert!(doubled.windows(ring.len()).any(|window| window == units.as_slice()));
        prop_assert!(is_simple(&points(&given)).unwrap());
        prop_assert_eq!(polygon.is_convex(), is_convex_by_brute_force(&ring));
    }

    #[test]
    fn containment_agrees_with_counting_crossings(
        ring in monotone_rings(),
        start in 0_usize..20,
        reversed in any::<bool>(),
    ) {
        let given = start_and_direction(ring.clone(), start, reversed);
        let polygon = Polygon::new(&points(&given)).map_err(|e| TestCaseError::fail(e.to_string()))?;
        // Every half unit in and around the polygon, so that corners, edges and the points beside
        // them are all met.
        for x in -44..=44 {
            for y in -28..=48 {
                let at = (x, y);
                let expected = is_inside_by_brute_force(&ring, at);
                let p = Point::new(x as f64 / 8.0, y as f64 / 8.0);
                prop_assert_eq!(polygon.is_inside(p), expected, "point {:?}, ring {:?}", at, ring);
            }
        }
    }

    /// Rings of up to 7 corners on a 6 x 6 lattice, with repeated corners, edges that lie on each
    /// other and corners on edges.
    #[test]
    fn simple_and_convex_agree_with_testing_every_pair(
        ring in prop::collection::vec((0_i64..6, 0_i64..6), 3..8),
    ) {
        prop_assert_eq!(is_simple(&points(&ring)).unwrap(), is_simple_by_brute_force(&ring), "ring {:?}", ring);
        // The first corner repeated at the end only closes the ring.
        let corners = match ring.split_last() {
            Some((last, rest)) if rest.first() == Some(last) => rest,
            _ => &ring[..],
        };
        let polygon = Polygon::new(&points(&ring));
        let usable = corners.len() >= 3
            && is_simple_by_brute_force(corners)
            && double_area(corners) != 0;
        prop_assert_eq!(polygon.is_ok(), usable, "ring {:?}: {:?}", ring, polygon);
        if let Ok(polygon) = polygon {
            prop_assert_eq!(polygon.is_convex(), is_convex_by_brute_force(corners), "ring {:?}", ring);
        }
    }
}
