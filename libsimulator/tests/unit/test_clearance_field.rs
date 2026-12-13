// SPDX-License-Identifier: LGPL-3.0-or-later
use std::f64::consts::FRAC_1_SQRT_2;

use simulator::{
    error::Error,
    geometric_functions::intersects,
    geometry::{ClearanceField, RegionId},
    kernel::{Point, distance},
    line_segment::LineSegment,
};

use crate::geometry_fixtures::{self, Random, Xy, edge};

fn square_walls((left, bottom): Xy, (right, top): Xy) -> [LineSegment; 4] {
    [
        edge((left, bottom), (right, bottom)),
        edge((right, bottom), (right, top)),
        edge((right, top), (left, top)),
        edge((left, top), (left, bottom)),
    ]
}

/// The walls of a 10 x 10 room with a 2 x 2 hole in its middle.
fn room_with_hole_walls() -> Vec<LineSegment> {
    [
        square_walls((0., 0.), (10., 10.)),
        square_walls((4., 4.), (6., 6.)),
    ]
    .concat()
}

fn default_field() -> ClearanceField {
    ClearanceField::new(
        &[room_with_hole_walls()],
        ClearanceField::DEFAULT_CELL_SIZE,
        ClearanceField::DEFAULT_MAX_CLEARANCE,
    )
    .unwrap()
}

fn true_clearance(segments: &[LineSegment], p: Point) -> f64 {
    segments
        .iter()
        .map(|s| s.dist_to(p))
        .fold(f64::MAX, f64::min)
}

#[test]
fn never_exceeds_the_true_distance_and_stays_close() {
    const CELL: f64 = 0.5;
    const CAP: f64 = 3.0;
    let walls = room_with_hole_walls();
    let field = ClearanceField::new(std::slice::from_ref(&walls), CELL, CAP).unwrap();
    let slack = 2.0 * CELL * FRAC_1_SQRT_2 + 1e-4;

    let mut random = Random(42);
    for _ in 0..10000 {
        let p = Point::new(random.uniform(0.0, 10.0), random.uniform(0.0, 10.0));
        let truth = true_clearance(&walls, p);
        let bound = field.clearance(RegionId(0), p).unwrap();
        assert!(bound <= truth, "at {p}");
        assert!(bound >= truth.min(CAP) - slack, "at {p}");
    }
}

#[test]
fn is_capped_far_from_all_segments() {
    let square = square_walls((0., 0.), (100., 100.)).to_vec();
    let field = ClearanceField::new(&[square], 0.5, 2.0).unwrap();
    let clearance = |x, y| field.clearance(RegionId(0), Point::new(x, y)).unwrap();
    assert_eq!(clearance(50., 50.), 2.0);
    assert_eq!(clearance(50., 0.1), 0.0);
    assert!(clearance(50., 1.5) > 0.5);
    assert!(clearance(50., 1.5) < 1.5);
}

#[test]
fn rejects_an_unknown_region() {
    let result = default_field().clearance(RegionId(1), Point::new(2., 2.));
    assert!(matches!(result, Err(Error::Internal(_))));
}

#[test]
fn rejects_a_point_outside_the_regions_bounding_box() {
    let field = default_field();
    for (x, y) in [(-1., 5.), (5., 11.), (f64::NAN, 2.)] {
        let result = field.clearance(RegionId(0), Point::new(x, y));
        assert!(matches!(result, Err(Error::Internal(_))), "({x}, {y})");
    }
}

#[test]
fn covers_the_whole_bounding_box() {
    // The far edges map into the last row and column, not past them.
    let field = default_field();
    for (x, y) in [(0., 0.), (10., 0.), (0., 10.), (10., 10.)] {
        assert!(
            field.clearance(RegionId(0), Point::new(x, y)).is_ok(),
            "({x}, {y})"
        );
    }
}

#[test]
fn geometry_agrees_with_brute_force_sight() {
    // Single region: whether the straight line between two points is clear is exactly whether it
    // crosses no wall. The early exit must not change a single answer.
    let room = geometry_fixtures::rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    let walls = room_with_hole_walls();
    let geo = room.geometry;
    let in_hole = |p: Point| p.x > 4. && p.x < 6. && p.y > 4. && p.y < 6.;

    let mut random = Random(7);
    let mut shortcut_taken = 0;
    for _ in 0..5000 {
        let from = loop {
            let p = Point::new(random.uniform(0.05, 9.95), random.uniform(0.05, 9.95));
            if !in_hole(p) {
                break p;
            }
        };
        let a = geo.get_location(from, room.room_id).unwrap();
        // Mostly short sight lines, so the early exit gets exercised.
        let mut near = |c: f64| (c + random.uniform(-3.0, 3.0)).clamp(0.05, 9.95);
        let target = Point::new(near(from.x), near(from.y));
        if in_hole(target) {
            continue;
        }
        let b = geo.get_location(target, room.room_id).unwrap();
        let chord = LineSegment::new(a.xy(), b.xy());
        let expected = !walls.iter().any(|&wall| intersects(chord, wall));
        if geo.clearance(&a).unwrap() > distance(a.xy(), b.xy()) {
            shortcut_taken += 1;
        }
        assert_eq!(geo.no_geometry_between(&a, &b).unwrap(), expected);
        let along = geo.no_geometry_along(&a, b.xy() - a.xy()).unwrap();
        assert_eq!(along, expected);
        // The wall query answers nothing exactly when no wall comes within reach.
        const R: f64 = 0.3;
        let in_range = geo.line_segments_in_range(&a, R).unwrap();
        assert_eq!(in_range.is_empty(), true_clearance(&walls, a.xy()) > R);
    }
    assert!(shortcut_taken > 100);
}

#[test]
fn stacked_floors_are_not_seen_through_the_ceiling() {
    // Right above each other and far from any wall: the early exit fires, and still the agent on
    // the upper floor is not in sight -- it stands in another region.
    let floors = geometry_fixtures::stacked_floors((0., 0.), (10., 10.), 3.0);
    let geo = &floors.geometry;
    let at = |x, y, region| geo.get_location(Point::new(x, y), region).unwrap();
    let below = at(5., 5., floors.room_1);
    let above = at(5., 5.5, floors.room_2);
    let beside = at(5., 5.5, floors.room_1);
    assert!(geo.clearance(&below).unwrap() > 0.5);
    assert!(!geo.no_geometry_between(&below, &above).unwrap());
    assert!(geo.no_geometry_between(&below, &beside).unwrap());
    assert!(geo.line_segments_in_range(&below, 0.3).unwrap().is_empty());
}
