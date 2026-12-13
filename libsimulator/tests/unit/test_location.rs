// SPDX-License-Identifier: LGPL-3.0-or-later
use std::sync::Arc;

use cgal_glue::Surface;
use simulator::{
    geometry::{Geometry, Location, NEAR_Z_TOLERANCE, RegionId},
    kernel::{Point, Vector},
    line_segment::LineSegment,
};

use crate::{
    geometry_fixtures::{self, Xy, ramp, rectangle, rectangle_with_hole, stacked_floors},
    mesh_fixtures::surface,
};

/// A flat square split into four triangles by a centre vertex (1,1), so a straight move can pass
/// exactly *through* that vertex from one triangle to a non-adjacent one -- the hits-vertex /
/// start-on-vertex case.
fn fan_square() -> Surface {
    let vertices = [
        (0., 0., 0.),
        (2., 0., 0.),
        (2., 2., 0.),
        (0., 2., 0.),
        (1., 1., 0.),
    ];
    // bottom, right, top, left
    surface(&vertices, &[[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]])
}

/// A connected flat strip of `n` unit quads along x-axis (2*n triangles sharing vertices), for
/// straight moves that cross many faces.
fn flat_strip(n: u32) -> Surface {
    let vertices: Vec<_> = (0..=n)
        .flat_map(|i| [(f64::from(i), 0., 0.), (f64::from(i), 1., 0.)])
        .collect();
    let faces: Vec<_> = (0..n)
        .flat_map(|i| {
            let (bottom, top) = (2 * i, 2 * i + 1);
            [[bottom, bottom + 2, top + 2], [bottom, top + 2, top]]
        })
        .collect();
    surface(&vertices, &faces)
}

/// A fan of `n` slivers sharing an apex at the origin; rim vertices sit at x=1, y=i*`spacing`.
/// Moving close to the apex crosses all of triangles within a tiny band. "Stress test" for the
/// face walk.
fn sliver_fan(n: u32, spacing: f64) -> Surface {
    let rim = (0..=n).map(|i| (1., f64::from(i) * spacing, 0.));
    let vertices: Vec<_> = std::iter::once((0., 0., 0.)).chain(rim).collect();
    let faces: Vec<_> = (0..n).map(|i| [0, i + 1, i + 2]).collect();
    surface(&vertices, &faces)
}

/// Two stacked rows of triangles sharing the horizontal interior edge chain at y=1 (vertices
/// (i,1)). A straight move along y=1 runs exactly along that edge chain -- the collinear "walk
/// along an edge" degenerate case.
fn two_row_strip(n: u32) -> Surface {
    let vertices: Vec<_> = (0..=n)
        .flat_map(|i| [0., 1., 2.].map(|y| (f64::from(i), y, 0.)))
        .collect();
    let faces: Vec<_> = (0..n)
        .flat_map(|i| {
            let [b, m, t] = [3 * i, 3 * i + 1, 3 * i + 2];
            [
                [b, b + 3, m], // row 0 (y in [0,1])
                [b + 3, m + 3, m],
                [m, m + 3, t], // row 1 (y in [1,2])
                [m + 3, t + 3, t],
            ]
        })
        .collect();
    surface(&vertices, &faces)
}

fn geometry(surface: Surface) -> Arc<Geometry> {
    Geometry::new(surface).unwrap()
}

fn near_z(geo: &Geometry, (x, y): Xy, z: f64, tolerance: f64) -> Option<Location> {
    geo.get_location_near_z(Point::new(x, y), z, tolerance)
        .unwrap()
}

/// Location at (x,y) on a single-sheet mesh, disambiguation off (generous z tolerance).
#[track_caller]
fn location_at(geo: &Geometry, xy: Xy) -> Location {
    near_z(geo, xy, 0.0, 100.0).expect("off the surface")
}

#[track_caller]
fn assert_near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() <= 1e-9, "{actual} != {expected}");
}

/// Asserts that `loc` is at `xy`, up to the last few bits, and at height `z`.
#[track_caller]
fn assert_at(loc: &Location, (x, y): Xy, z: f64) {
    assert!((loc.xy().x - x).abs() <= 4.0 * f64::EPSILON * x.abs());
    assert!((loc.xy().y - y).abs() <= 4.0 * f64::EPSILON * y.abs());
    assert_near(loc.z(), z);
}

#[test]
fn location_on_flat_ground() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    assert_eq!(geo.region_count(), 1);

    let loc = near_z(&geo, (5., 5.), 0.0, NEAR_Z_TOLERANCE).unwrap();
    assert_at(&loc, (5., 5.), 0.0);
    assert_eq!(loc.region(), RegionId(0));
}

#[test]
fn xy_is_the_exact_and_z_correctly_calculated() {
    let geo = ramp((5., 0.), (15., 10.), 4.0).geometry;
    // On the ramp z == 0.4*y; the location keeps the exact (x,y) and caches z.
    let loc = near_z(&geo, (10., 2.), 0.0, 1.0).unwrap();
    assert_eq!(loc.xy(), Point::new(10.0, 2.0));
    assert_near(loc.z(), 0.8);
}

#[test]
fn position_3d_combines_xy_and_cached_z() {
    let geo = ramp((5., 0.), (15., 10.), 4.0).geometry;
    let loc = near_z(&geo, (10., 9.), 3.6, 0.1).unwrap();
    assert_near(loc.z(), 3.6);
    let p = loc.position_3d();
    assert_eq!((p.x, p.y), (10.0, 9.0));
    assert_near(p.z, 3.6);
}

#[test]
fn near_z_disambiguates_stacked_sheets() {
    let geo = stacked_floors((0., 0.), (10., 10.), 3.0).geometry;
    assert_eq!(geo.region_count(), 3); // both floors and the stair joining them

    let lower = near_z(&geo, (5., 5.), 0.0, NEAR_Z_TOLERANCE).unwrap();
    assert_near(lower.z(), 0.0);
    let upper = near_z(&geo, (5., 5.), 3.0, NEAR_Z_TOLERANCE).unwrap();
    assert_near(upper.z(), 3.0);

    // The two sheets are distinct regions.
    assert_ne!(lower.region(), upper.region());
}

#[test]
fn near_z_picks_the_nearer_sheet_within_tolerance() {
    let geo = stacked_floors((0., 0.), (10., 10.), 3.0).geometry;
    // Hint closer to the upper sheet -- default tolerance still resolves it.
    let loc = near_z(&geo, (5., 5.), 2.95, NEAR_Z_TOLERANCE).unwrap();
    assert_near(loc.z(), 3.0);
}

#[test]
fn near_z_beyond_tolerance_of_any_sheet_misses() {
    let geo = stacked_floors((0., 0.), (10., 10.), 3.0).geometry;
    // Midway between the sheets (z=0 and z=3): 1.4 m from the nearer one, beyond the 0.1 default
    // tolerance -> no location.
    assert!(near_z(&geo, (5., 5.), 1.4, NEAR_Z_TOLERANCE).is_none());
    // A generous explicit tolerance recovers the nearer sheet.
    assert_near(near_z(&geo, (5., 5.), 1.4, 1.5).unwrap().z(), 0.0);
}

#[test]
fn point_outside_footprint_misses() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    assert!(near_z(&geo, (20., 20.), 0.0, NEAR_Z_TOLERANCE).is_none());
}

#[test]
fn point_inside_hole_misses() {
    let geo = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.)).geometry;
    assert!(near_z(&geo, (1., 1.), 0.0, NEAR_Z_TOLERANCE).is_some());
    assert!(near_z(&geo, (5., 5.), 0.0, NEAR_Z_TOLERANCE).is_none()); // inside the hole
}

// -- move_on_surface --

/// Where the straight step `direction` from `xy` ends.
#[track_caller]
fn moved(geo: &Geometry, xy: Xy, direction: Vector) -> Location {
    let mut loc = location_at(geo, xy);
    loc.move_on_surface(geo, direction).unwrap();
    loc
}

#[test]
fn across_interior_diagonal_keeps_region_and_interpolates_height() {
    let ramp = ramp((5., 0.), (15., 10.), 4.0);
    // (10,2) and (10,8) sit in the two triangles of the ramp quad; the straight move crosses the
    // shared diagonal, stays in one region, z tracks 0.4*y.
    let loc = moved(&ramp.geometry, (10., 2.), Vector::new(0., 6.));
    assert_at(&loc, (10., 8.), 3.2);
    assert_eq!(loc.region(), ramp.connector);
}

#[test]
fn hits_vertex_while_walking() {
    let geo = geometry(fan_square());
    // Target (1,1.7) sits in the top triangle, touching the start (bottom) triangle only at the
    // centre vertex (1,1); the move hits that vertex.
    let loc = moved(&geo, (1., 0.3), Vector::new(0., 1.4));
    assert_at(&loc, (1., 1.7), 0.0);
}

#[test]
fn starting_exactly_on_vertex_resolves_to_neighbour() {
    let geo = geometry(fan_square());
    // The Location sits exactly on the centre vertex (1,1); its cached face is an arbitrary
    // incident one. A move into any of the four fan triangles (bottom, right, top, left) must
    // resolve to the correct one.
    for (x, y) in [(1., 0.3), (1.7, 1.), (1., 1.7), (0.3, 1.)] {
        let direction = Point::new(x, y) - Point::new(1., 1.);
        assert_at(&moved(&geo, (1., 1.), direction), (x, y), 0.0);
    }
}

#[test]
fn within_one_triangle_returns_target_height() {
    let geo = ramp((5., 0.), (15., 10.), 4.0).geometry;
    let loc = moved(&geo, (10., 2.), Vector::new(1., 1.));
    assert_at(&loc, (11., 3.), 1.2); // 0.4*3
}

#[test]
fn leaving_walkable_area_throws_and_leaves_location_unchanged() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    let mut loc = location_at(&geo, (3., 2.));
    let before = loc;
    // The straight path to (20,20) crosses a border edge -> leaves the walkable area.
    assert!(loc.move_on_surface(&geo, Vector::new(17., 18.)).is_err());
    assert_eq!(loc, before);
}

#[test]
fn leaving_over_a_boundary_corner_throws() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    // The straight path to (16,17) passes exactly through the boundary corner (10,10) and
    // continues outward. It leaves the walkable area *at the vertex*.
    let mut loc = location_at(&geo, (4., 3.));
    let before = loc;
    assert!(loc.move_on_surface(&geo, Vector::new(12., 14.)).is_err());
    assert_eq!(loc, before);
}

#[test]
fn along_an_interior_edge_chain() {
    let geo = geometry(two_row_strip(4));
    assert_eq!(geo.region_count(), 1);
    // The path runs exactly along the interior edge chain at y=1, through every vertex (i,1) and
    // collinear with each edge -- the "walk along an edge" degenerate case.
    let loc = moved(&geo, (0.5, 1.0), Vector::new(3., 0.));
    assert_at(&loc, (3.5, 1.0), 0.0);
    assert_eq!(loc.region(), RegionId(0));
}

#[test]
fn near_the_apex_of_a_sliver_fan() {
    const N: u32 = 20;
    const SPACING: f64 = 1e-3;
    let geo = geometry(sliver_fan(N, SPACING));
    assert_eq!(geo.region_count(), 1);

    // A vertical move at x=EPS, very close to the apex, crosses every fan edge within a band only
    // SPACING*EPS wide.
    const EPS: f64 = 1e-3;
    let start = (EPS, SPACING * EPS * 0.5);
    let target = SPACING * EPS * (f64::from(N) - 0.5);
    let loc = moved(&geo, start, Vector::new(0., target - start.1));
    assert_eq!(loc.xy().x, EPS);
    assert!((loc.xy().y - target).abs() <= 1e-18);
    assert_near(loc.z(), 0.0);
}

#[test]
fn long_step_crosses_many_faces() {
    let geo = geometry(flat_strip(50)); // 100 triangles
    // One straight step from the first quad to the last, crossing 2 faces per quad. Checks whether
    // long steps are fine.
    let direction = Point::new(49.5, 0.7) - Point::new(0.5, 0.3);
    let loc = moved(&geo, (0.5, 0.3), direction);
    assert_at(&loc, (49.5, 0.7), 0.0);
    assert_eq!(loc.region(), RegionId(0));
}

// -- try_move_on_surface (feasibility variant, gives None) --

#[test]
fn succeeds_returns_result_and_leaves_source_unchanged() {
    let ramp = ramp((5., 0.), (15., 10.), 4.0);
    let loc = location_at(&ramp.geometry, (10., 2.));
    let moved = loc.try_move_on_surface(&ramp.geometry, Vector::new(1., 1.));
    let moved = moved.unwrap().unwrap();
    assert_at(&moved, (11., 3.), 1.2);
    assert_eq!(moved.region(), ramp.connector);
    assert_eq!(loc.xy(), Point::new(10., 2.));
}

#[test]
fn leaving_across_border_edge_returns_none() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    let loc = location_at(&geo, (3., 2.));
    // Straight path to (20,20) crosses a border edge -> no result (instead of an error).
    let moved = loc.try_move_on_surface(&geo, Vector::new(17., 18.));
    assert!(moved.unwrap().is_none());
    assert_eq!(loc.xy(), Point::new(3., 2.));
}

#[test]
fn leaving_over_boundary_corner_returns_none() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    // Straight path passes exactly through the boundary corner (10,10) and continues outward ->
    // leaves the area at the vertex.
    let loc = location_at(&geo, (4., 3.));
    let moved = loc.try_move_on_surface(&geo, Vector::new(12., 14.));
    assert!(moved.unwrap().is_none());
}

// -- wall_along (the wall a straight path would leave through) --

#[track_caller]
fn wall_along(geo: &Geometry, from: Xy, direction: Vector) -> LineSegment {
    let wall = location_at(geo, from).wall_along(geo, direction);
    wall.unwrap().unwrap()
}

#[test]
fn crossing_a_border_edge_returns_that_edge() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    // leaves through x = 10 at y ≈ 9.4
    let wall = wall_along(&geo, (3., 2.), Vector::new(17., 18.));
    assert_eq!((wall.p1.x, wall.p2.x), (10., 10.));
}

#[test]
fn leaving_over_a_corner_returns_the_corner_as_a_point() {
    let geo = rectangle((0., 0.), (10., 10.)).geometry;
    let wall = wall_along(&geo, (4., 3.), Vector::new(12., 14.)); // through (10,10)
    assert_eq!(wall, geometry_fixtures::edge((10., 10.), (10., 10.)));
}

#[test]
fn stops_at_the_first_wall() {
    // The hole's near face at x = 0.9 lies in front of the outer boundary at x = 100.
    let room = rectangle_with_hole((-100., -100.), (100., 100.), (0.9, -50.), (1.1, 50.));
    let wall = wall_along(&room.geometry, (-1., 2.), Vector::new(200., 0.));
    assert_eq!((wall.p1.x, wall.p2.x), (0.9, 0.9));
}
