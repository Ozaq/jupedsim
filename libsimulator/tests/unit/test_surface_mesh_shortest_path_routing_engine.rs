// SPDX-License-Identifier: LGPL-3.0-or-later
use std::sync::Arc;

use simulator::{
    geometry::{Geometry, Location, NEAR_Z_TOLERANCE},
    kernel::{Point, Point3, Vector, onto_xy},
    surface_mesh_shortest_path_routing_engine::SurfaceMeshShortestPathRoutingEngine,
};

use crate::geometry_fixtures::{Xy, corridor_with_door_recesses, from_polygon, rectangle, ring};

/// The L-shape (CCW) with a single reflex corner at (1, 1).
const L_SHAPE: [Xy; 6] = [(0., 0.), (3., 0.), (3., 1.), (1., 1.), (1., 3.), (0., 3.)];

fn located(geometry: &Geometry, x: f64, y: f64) -> Location {
    geometry
        .get_location_near_z(Point::new(x, y), 0.0, NEAR_Z_TOLERANCE)
        .unwrap()
        .unwrap()
}

fn engine(geometry: &Arc<Geometry>) -> SurfaceMeshShortestPathRoutingEngine {
    engine_keeping(
        geometry,
        SurfaceMeshShortestPathRoutingEngine::DEFAULT_WALL_CLEARANCE,
    )
}

fn engine_keeping(
    geometry: &Arc<Geometry>,
    wall_clearance: f64,
) -> SurfaceMeshShortestPathRoutingEngine {
    SurfaceMeshShortestPathRoutingEngine::new(Arc::clone(geometry), wall_clearance).unwrap()
}

#[track_caller]
fn assert_near(actual: f64, expected: f64, tolerance: f64) {
    let is_near = (actual - expected).abs() <= tolerance;
    assert!(is_near, "{actual} != {expected}");
}

#[test]
fn orientation_robust_when_source_on_edge() {
    let geometry = rectangle((0., 0.), (10., 10.)).geometry;
    // source sits exactly on the shared diagonal (y=x). CGAL then emits a duplicate leading
    // waypoint; get_orientation must skip it and still return the real heading instead of a
    // spurious (0,0).
    let (from, to) = (located(&geometry, 4., 4.), located(&geometry, 8., 7.));
    let dir = engine(&geometry).get_orientation(&from, &to).unwrap();
    // Heading towards (8,7) from (4,4): (4,3) normalized = (0.8, 0.6).
    assert_near(dir.x, 0.8, 1e-6);
    assert_near(dir.y, 0.6, 1e-6);
}

#[test]
fn orientation_bends_towards_reflex_corner() {
    let geometry = from_polygon(ring(&L_SHAPE), Vec::new()).geometry;
    let mut engine = engine(&geometry);

    // The route bends around the reflex corner (1,1), so the heading points there rather than at
    // the target -- at the turn the route makes, which is held off the corner itself. Heading for
    // the corner exactly is what leaves an agent stuck against it.
    let off_the_corner = Vector::new(-1., -1.).normalized() * engine.wall_clearance();
    let turn = Point::new(1., 1.) + off_the_corner;
    let from = located(&geometry, 2.5, 0.5);
    let to = located(&geometry, 0.5, 2.5);
    let dir = engine.get_orientation(&from, &to).unwrap();
    let expected = (turn - Point::new(2.5, 0.5)).normalized();
    assert_near(dir.x, expected.x, 1e-6);
    assert_near(dir.y, expected.y, 1e-6);

    // Already at the target: no heading.
    let at_goal = engine.get_orientation(&from, &from).unwrap();
    assert_eq!(at_goal, Vector::ZERO);
}

#[test]
fn negative_is_no_distance() {
    let geometry = rectangle((0., 0.), (10., 10.)).geometry;
    let error = SurfaceMeshShortestPathRoutingEngine::new(geometry, -0.1)
        .err()
        .unwrap();
    assert!(error.is_simulation_error());
}

#[test]
fn the_surface_engine_keeps_it_too() {
    let geometry = from_polygon(ring(&L_SHAPE), Vec::new()).geometry;
    let turn_of = |wall_clearance| {
        let [source, target] = [(2.5, 0.5), (0.5, 2.5)].map(|(x, y)| Point3 { x, y, z: 1. });
        let path = engine_keeping(&geometry, wall_clearance)
            .get_shortest_path(source, target)
            .unwrap();
        assert_eq!(path.len(), 3);
        onto_xy(path[1])
    };

    // Zero routes through the corner, which is the bare geodesic.
    let through_the_corner = turn_of(0.0);
    assert_near(through_the_corner.x, 1.0, 1e-9);
    assert_near(through_the_corner.y, 1.0, 1e-9);

    // And whatever distance is asked for is the distance kept.
    let distance = (turn_of(0.3) - Point::new(1., 1.)).norm();
    assert_near(distance, 0.3, 1e-9);
}

#[test]
fn the_orientation_never_vanishes_on_the_way() {
    let geometry = corridor_with_door_recesses().geometry;

    // On triangles this long the path comes back with its own source point far enough off to
    // survive as a waypoint of its own -- and a step that short has no direction, so the agent is
    // sent to where it stands and stays there.
    let mut engine = engine(&geometry);
    let mut walker = located(&geometry, 2.0, 0.9);
    let exit = located(&geometry, 44.0, 1.0);

    const STRIDE: f64 = 0.05;
    let mut steps = 0;
    while (exit.xy() - walker.xy()).norm() > STRIDE {
        let onwards = engine.get_orientation(&walker, &exit).unwrap();
        assert!(!onwards.is_zero_length(), "stuck at x={}", walker.xy().x);
        steps += 1;
        assert!(steps < 2000, "no progress at x={}", walker.xy().x);
        walker.move_on_surface(&geometry, onwards * STRIDE).unwrap();
    }
}

/// Whatever the engine was asked for before, and also if that was more than it keeps.
#[test]
fn orientations_do_not_depend_on_earlier_targets() {
    let geometry = from_polygon(ring(&L_SHAPE), Vec::new()).geometry;
    let mut used = engine(&geometry);
    let from = located(&geometry, 2.5, 0.5);
    let targets = [(0.5, 2.5), (0.9, 1.1), (2.0, 0.9), (0.3, 0.2)];
    let targets = targets.map(|(x, y)| located(&geometry, x, y));
    let expected = targets.map(|to| engine(&geometry).get_orientation(&from, &to).unwrap());

    for round in 0..3 {
        for (to, expected) in targets.iter().zip(&expected) {
            assert_eq!(used.get_orientation(&from, to).unwrap(), *expected);
        }
        if round == 1 {
            used.forget_unused_targets();
        }
    }
    for number in 0..15_000 {
        let to = located(&geometry, 0.1, 0.1 + f64::from(number) * 1e-4);
        used.get_orientation(&from, &to).unwrap();
    }
    for (to, expected) in targets.iter().zip(&expected) {
        assert_eq!(used.get_orientation(&from, to).unwrap(), *expected);
    }
}
