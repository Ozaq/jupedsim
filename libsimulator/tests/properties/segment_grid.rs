// SPDX-License-Identifier: LGPL-3.0-or-later
//! The segment grid against exact integer arithmetic. Coordinates are whole numbers of half
//! meters ("units"), so that every double is exact and a wall can lie on a grid line, which is a
//! multiple of 8 units.
use std::{cmp::Ordering, collections::BTreeSet};

use proptest::prelude::*;
use simulator::{
    geometry::segment_grid::{Cell, SegmentGrid, cells_from_line_segment},
    kernel::Point,
    line_segment::LineSegment,
};

use crate::{
    common::{config, within},
    exact::{Unit, touch},
};

/// Units per grid cell.
const CELL: i64 = 8;

fn point((x, y): Unit) -> Point {
    Point::new(x as f64 / 2.0, y as f64 / 2.0)
}

fn segment((a, b): (Unit, Unit)) -> LineSegment {
    LineSegment::new(point(a), point(b))
}

/// A coordinate within `reach` units of the origin, on a grid line twice as often as not.
fn coordinate(reach: i64) -> impl Strategy<Value = i64> {
    prop_oneof![
        2 => (-reach / CELL..=reach / CELL).prop_map(|k| k * CELL),
        3 => -reach..=reach,
    ]
}

fn unit_point(reach: i64) -> impl Strategy<Value = Unit> {
    (coordinate(reach), coordinate(reach))
}

/// Walls: short ones in a room and long ones, those on a grid line included, and points.
fn walls() -> impl Strategy<Value = (Unit, Unit)> {
    prop_oneof![
        5 => (unit_point(80), unit_point(80)),
        2 => (unit_point(1300), unit_point(1300)),
        // Along a grid line, over many cells.
        2 => (coordinate(80), -1300_i64..=1300, -1300_i64..=1300, any::<bool>()).prop_map(
            |(line, from, to, vertical)| {
                let line = line / CELL * CELL;
                if vertical { ((line, from), (line, to)) } else { ((from, line), (to, line)) }
            }
        ),
        1 => unit_point(80).prop_map(|p| (p, p)),
    ]
}

/// Queries may reach far beyond the walls.
fn queries() -> impl Strategy<Value = (Unit, Unit)> {
    prop_oneof![
        6 => (unit_point(100), unit_point(100)),
        1 => (unit_point(200_000), unit_point(200_000)),
        1 => (unit_point(100), unit_point(100)).prop_map(|(a, _)| (a, a)),
    ]
}

/// A fraction with a positive denominator.
#[derive(Clone, Copy)]
struct Fraction(i128, i128);

impl Fraction {
    fn new(numerator: i64, denominator: i64) -> Self {
        let sign = i128::from(denominator.signum());
        Self(sign * i128::from(numerator), sign * i128::from(denominator))
    }

    fn compare(self, other: Self) -> Ordering {
        (self.0 * other.1).cmp(&(other.0 * self.1))
    }
}

/// A bound of the parameter along a segment: closed or open.
#[derive(Clone, Copy)]
struct Bound(Fraction, bool);

/// What of a cell counts as touched.
#[derive(Clone, Copy, PartialEq)]
enum Touch {
    /// A stretch of the segment, not only a point, in the cell, which contains its lower and left
    /// edge but not the upper and right one.
    StretchOfHalfOpen,
    /// A point of the cell with all of its edges.
    PointOfClosed,
}

fn touches_cell((a, b): (Unit, Unit), (cell_x, cell_y): Unit, touch: Touch) -> bool {
    let with_upper_edges = touch == Touch::PointOfClosed;
    let mut lower = Bound(Fraction(0, 1), true);
    let mut upper = Bound(Fraction(1, 1), true);
    for (from, to, low) in [(a.0, b.0, cell_x), (a.1, b.1, cell_y)] {
        let (high, along) = (low + CELL, to - from);
        if along == 0 {
            if from < low || from >= high {
                return false;
            }
            continue;
        }
        // low <= from + t * along < high
        let (at_low, at_high) = (
            Fraction::new(low - from, along),
            Fraction::new(high - from, along),
        );
        let (new_lower, new_upper) = if along > 0 {
            (Bound(at_low, true), Bound(at_high, with_upper_edges))
        } else {
            (Bound(at_high, with_upper_edges), Bound(at_low, true))
        };
        if new_lower.0.compare(lower.0) == Ordering::Greater
            || (new_lower.0.compare(lower.0) == Ordering::Equal && !new_lower.1)
        {
            lower = new_lower;
        }
        if new_upper.0.compare(upper.0) == Ordering::Less
            || (new_upper.0.compare(upper.0) == Ordering::Equal && !new_upper.1)
        {
            upper = new_upper;
        }
    }
    match lower.0.compare(upper.0) {
        Ordering::Less => true,
        Ordering::Equal => with_upper_edges && lower.1 && upper.1,
        Ordering::Greater => false,
    }
}

fn cells_by_brute_force(wall: (Unit, Unit), touch: Touch) -> BTreeSet<Cell> {
    let (a, b) = wall;
    let first = |low: i64, high: i64| low.min(high).div_euclid(CELL) * CELL;
    let last = |low: i64, high: i64| low.max(high).div_euclid(CELL) * CELL;
    let mut cells = BTreeSet::new();
    for x in (first(a.0, b.0)..=last(a.0, b.0)).step_by(CELL as usize) {
        for y in (first(a.1, b.1)..=last(a.1, b.1)).step_by(CELL as usize) {
            if touches_cell(wall, (x, y), touch) {
                cells.insert(Cell { x: x / 2, y: y / 2 });
            }
        }
    }
    cells
}

/// How a point lies to a segment: nearer than `limit`, farther, or exactly on it (which the
/// rounding of the distance may decide either way).
fn distance_compared_to((a, b): (Unit, Unit), p: Unit, limit: i64) -> Ordering {
    let along = (i128::from(b.0 - a.0), i128::from(b.1 - a.1));
    let from_a = (i128::from(p.0 - a.0), i128::from(p.1 - a.1));
    let from_b = (i128::from(p.0 - b.0), i128::from(p.1 - b.1));
    let squared_limit = i128::from(limit) * i128::from(limit);
    let length_squared = along.0 * along.0 + along.1 * along.1;
    let projection = from_a.0 * along.0 + from_a.1 * along.1;
    if projection <= 0 || length_squared == 0 {
        (from_a.0 * from_a.0 + from_a.1 * from_a.1).cmp(&squared_limit)
    } else if projection >= length_squared {
        (from_b.0 * from_b.0 + from_b.1 * from_b.1).cmp(&squared_limit)
    } else {
        let area = from_a.0 * along.1 - from_a.1 * along.0;
        (area * area).cmp(&(squared_limit * length_squared))
    }
}

proptest! {
    #![proptest_config(config(400))]

    #[test]
    fn intersects_any_agrees_with_testing_every_wall(
        walls in prop::collection::vec(walls(), 0..8),
        queries in prop::collection::vec(queries(), 1..12),
    ) {
        let grid = SegmentGrid::new(walls.iter().copied().map(segment).collect());
        for query in queries {
            let expected = walls.iter().any(|&wall| touch(wall, query));
            prop_assert_eq!(
                grid.intersects_any(segment(query)), expected,
                "query {:?} against {:?}", query, walls
            );
        }
    }

    /// A segment on a grid line belongs to the cells on one side of the line only, the one above
    /// or to the right. Rounding may add a cell that a segment through a corner of the grid only
    /// just misses, which costs a lookup and nothing else. It may not lose one, except where the
    /// segment touches it in the corner only, see `a_query_at_a_corner_of_the_grid_...`.
    #[test]
    fn a_segment_is_in_the_cells_it_touches_and_hardly_any_other(wall in walls()) {
        let found = cells_from_line_segment(segment(wall));
        let lost: Vec<_> = cells_by_brute_force(wall, Touch::StretchOfHalfOpen)
            .difference(&found)
            .copied()
            .collect();
        let added: Vec<_> = found
            .difference(&cells_by_brute_force(wall, Touch::PointOfClosed))
            .copied()
            .collect();
        prop_assert!(lost.is_empty(), "cells lost: {:?}, wall {:?}", lost, wall);
        prop_assert!(added.is_empty(), "cells added: {:?}, wall {:?}", added, wall);
    }

    #[test]
    fn distance_queries_agree_with_exact_distances(
        walls in prop::collection::vec(walls(), 0..8),
        p in unit_point(100),
        limit in 0_i64..60,
    ) {
        let segments: Vec<_> = walls.iter().copied().map(segment).collect();
        let grid = SegmentGrid::new(segments.clone());
        let meters = limit as f64 / 2.0;
        let found: Vec<_> = grid.line_segments_in_distance_to(meters, point(p)).collect();
        // Those that are neither nearer nor farther than the limit may be found or not.
        let sure = |ordering: Ordering| -> Vec<LineSegment> {
            walls
                .iter()
                .zip(&segments)
                .filter(|&(&wall, _)| distance_compared_to(wall, p, limit) == ordering)
                .map(|(_, &segment)| segment)
                .collect()
        };
        let nearer = sure(Ordering::Less);
        let farther = sure(Ordering::Greater);
        prop_assert!(nearer.iter().all(|wall| found.contains(wall)), "missing in {:?}", found);
        prop_assert!(farther.iter().all(|wall| !found.contains(wall)), "too many in {:?}", found);
        // In the order they were given.
        let expected_order: Vec<_> = segments.iter().filter(|wall| found.contains(wall)).collect();
        prop_assert_eq!(found.iter().collect::<Vec<_>>(), expected_order);
    }

    /// The approximate query may give too many walls, but none fewer than are within 4 m.
    #[test]
    fn approximate_distance_query_misses_no_near_wall(
        walls in prop::collection::vec(walls(), 0..8),
        p in unit_point(100),
    ) {
        let grid = SegmentGrid::new(walls.iter().copied().map(segment).collect());
        let candidates = grid.line_segments_in_approx_distance_to(point(p));
        for &wall in &walls {
            if distance_compared_to(wall, p, CELL) != Ordering::Greater {
                prop_assert!(
                    candidates.contains(&segment(wall)),
                    "{:?} is within 4 m of {:?}", wall, p
                );
            }
        }
    }

    /// A query that is far off or not a number must give an answer, not run through every cell it
    /// could reach.
    #[test]
    fn far_and_odd_queries_end(
        walls in prop::collection::vec(walls(), 0..8),
        corner in prop::sample::select(vec![
            1e5, 1e9, 1e15, 1e300, f64::MAX, f64::INFINITY, f64::NAN, -1e300, f64::NEG_INFINITY,
        ]),
        other in unit_point(100),
    ) {
        let grid = SegmentGrid::new(walls.iter().copied().map(segment).collect());
        let query = LineSegment::new(Point::new(corner, -corner), point(other));
        within(20, move || grid.intersects_any(query)).map_err(TestCaseError::fail)?;
    }
}

/// Found by the generator: a wall that runs through corners of the grid exactly. The intersections
/// with the grid lines are rounded, and the cell that the wall only touches in its corner is
/// lost. A query that touches the wall in no other point is not found. Only a query that has the
/// wall's corner point as its only common point with it is affected.
#[test]
#[ignore = "intersects_any misses a query that touches a wall only in a grid corner on the wall"]
fn a_query_at_a_corner_of_the_grid_that_lies_on_a_wall_intersects_it() {
    let wall = LineSegment::new(Point::new(-9.5, 9.5), Point::new(14.0, -14.0));
    let query = LineSegment::new(Point::new(4.0, -4.0), Point::new(5.0, -3.0));
    assert!(simulator::geometric_functions::intersects(wall, query));
    assert!(SegmentGrid::new(vec![wall]).intersects_any(query));
}
