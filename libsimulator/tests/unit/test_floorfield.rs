// SPDX-License-Identifier: LGPL-3.0-or-later
//! Multi-region floor fields (libfloorfield) over geometries built by `GeometryBuilder`, the way a
//! routing engine uses them: translate the region graph, build the field, register destinations,
//! follow directions and query travel times.

use std::sync::Arc;

use floorfield::{
    AreaPiece, DestinationId, Point2d, Region, RegionGraph, Ring, Seam,
    multi_region::{FieldSettings, MultiRegionError, MultiRegionFloorfield},
};
use simulator::{
    geometry::{Geometry, GeometryBuilder, Location, RegionId},
    kernel::{Point, Point3, Vector},
    polygon::{PolyWithHoles, Polygon},
    surface_mesh_shortest_path_routing_engine::SurfaceMeshShortestPathRoutingEngine,
};

use crate::geometry_fixtures::{
    Xy, edge, floors_joined_by_stairs, rectangle_points, ring, stacked_floors_with_ramp, two_rooms,
};

fn to_ring(points: &[Point]) -> Ring {
    Ring {
        points: points.iter().map(|p| Point2d { x: p.x, y: p.y }).collect(),
    }
}

/// The region graph of `geometry` as the floor field takes it: regions with their rings, and every
/// directed edge as a seam through ring edge (ring, index) of its source. The floor field checks
/// it; this only copies.
fn to_floorfield(geometry: &Geometry) -> RegionGraph {
    let mut out = RegionGraph {
        regions: Vec::new(),
        seams: Vec::new(),
    };
    for (from, region) in geometry
        .region_ids()
        .zip(geometry.region_graph_2d().unwrap())
    {
        let polygon = &region.polygon;
        out.regions.push(Region {
            outer: to_ring(&polygon.outer),
            holes: polygon.holes.iter().map(|hole| to_ring(hole)).collect(),
        });
        out.seams
            .extend(region.seams.iter().map(|&(to, seam)| Seam {
                from,
                to,
                ring: seam.ring.try_into().unwrap(),
                index: seam.index.try_into().unwrap(),
            }));
    }
    out
}

fn field_of(
    graph: &RegionGraph,
    cell_size: f64,
) -> Result<MultiRegionFloorfield, MultiRegionError> {
    let settings = FieldSettings {
        cell_size,
        wall_influence_radius: 0.5,
    };
    MultiRegionFloorfield::new(graph, &settings)
}

/// A floor field over the region graph of `geometry`, which must be built by `GeometryBuilder`.
fn field_over(geometry: &Geometry, cell_size: f64) -> MultiRegionFloorfield {
    field_of(&to_floorfield(geometry), cell_size).unwrap()
}

fn location(geometry: &Geometry, (x, y): Xy, region: RegionId) -> Location {
    geometry.get_location(Point::new(x, y), region).unwrap()
}

fn p2d((x, y): Xy) -> Point2d {
    Point2d { x, y }
}

/// Travel time at `(x, y)` in `region`.
fn time_at(
    field: &mut MultiRegionFloorfield,
    region: RegionId,
    dest: DestinationId,
    (x, y): Xy,
) -> f64 {
    let grid = field.region_grid(region).unwrap();
    let col = ((x - grid.origin_x) / grid.cell_size).floor() as usize;
    let row = ((y - grid.origin_y) / grid.cell_size).floor() as usize;
    field.region_travel_times(region, dest).unwrap()[row * grid.width as usize + col]
}

/// Follow the field's directions from `from` the way an agent does, in steps of 0.1 m: every step
/// moves a [`Location`] over the surface mesh, which tracks the region across seams and keeps
/// stacked floors apart. Stops on arrival (a zero direction, or the destination's cell with travel
/// time 0), when a step would leave the walkable surface, or after a step budget.
fn trace(
    geometry: &Geometry,
    field: &mut MultiRegionFloorfield,
    mut from: Location,
    dest: DestinationId,
) -> Vec<Location> {
    let mut path = vec![from];
    for _ in 0..2000 {
        let xy = (from.xy().x, from.xy().y);
        if time_at(field, from.region(), dest, xy) == 0.0 {
            break;
        }
        let dir = field
            .region_direction(from.region(), p2d(xy), dest)
            .unwrap();
        if dir.x == 0.0 && dir.y == 0.0 {
            break;
        }
        let step = Vector::new(dir.x, dir.y) * 0.1;
        let Some(moved) = from.try_move_on_surface(geometry, step).unwrap() else {
            break;
        };
        from = moved;
        path.push(from);
    }
    path
}

fn distance_3d(a: Point3, b: Point3) -> f64 {
    ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt()
}

fn length_3d(path: impl IntoIterator<Item = Point3>) -> f64 {
    let path: Vec<Point3> = path.into_iter().collect();
    path.windows(2).map(|w| distance_3d(w[0], w[1])).sum()
}

fn length_of(path: &[Location]) -> f64 {
    length_3d(path.iter().map(Location::position_3d))
}

#[track_caller]
fn assert_near(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not near {b}");
}

#[test]
fn climbs_the_stairs_to_the_upper_floor() {
    let floors = floors_joined_by_stairs();
    let geo = &floors.geometry;
    let mut field = field_over(geo, 0.1);
    let dest = field
        .add_point_destination(floors.room_2, 14., 2.5)
        .unwrap();
    let start = location(geo, (1., 2.5), floors.room_1);
    let path = trace(geo, &mut field, start, dest);

    assert!(path.len() >= 3);
    let last = path.last().unwrap();
    assert_eq!(path[0].z(), 0.0);
    assert_near(last.xy().x, 14.0, 0.1);
    assert_eq!(last.region(), floors.room_2);
    assert_near(last.z(), 3.0, 1e-9);
    // Height never decreases on the way up.
    for (i, w) in path.windows(2).enumerate() {
        assert!(w[1].z() >= w[0].z() - 1e-9, "step {i}");
    }
    // 4 m ground + sqrt(34) m stairs + 4 m upper floor.
    assert_near(length_of(&path), 8.0 + 34_f64.sqrt(), 0.3);
}

/// Down again: the way leaves the upper floor and the stairs through the low-x side of their grids,
/// where the halo past each seam needs room of its own.
#[test]
fn descends_the_stairs_to_the_ground() {
    let floors = floors_joined_by_stairs();
    let geo = &floors.geometry;
    let mut field = field_over(geo, 0.1);
    let dest = field.add_point_destination(floors.room_1, 1., 2.5).unwrap();
    let start = location(geo, (14., 2.5), floors.room_2);
    let path = trace(geo, &mut field, start, dest);

    let last = path.last().unwrap();
    assert_near(last.xy().x, 1.0, 0.1);
    assert_eq!(last.region(), floors.room_1);
    assert_near(last.z(), 0.0, 1e-9);
    for (i, w) in path.windows(2).enumerate() {
        assert!(w[1].z() <= w[0].z() + 1e-9, "step {i}");
    }
    assert_near(length_of(&path), 8.0 + 34_f64.sqrt(), 0.3);
}

#[test]
fn direction_is_a_unit_vector_towards_the_target() {
    let floors = floors_joined_by_stairs();
    let mut field = field_over(&floors.geometry, 0.1);
    let dest = field
        .add_point_destination(floors.room_2, 14., 2.5)
        .unwrap();

    let dir = field
        .region_direction(floors.room_1, p2d((1., 2.5)), dest)
        .unwrap();
    assert_near(dir.x.hypot(dir.y), 1.0, 1e-12);
    assert!(dir.x > 0.99);
}

fn without_holes(points: &[Xy]) -> PolyWithHoles {
    PolyWithHoles {
        outer: ring(points),
        holes: Vec::new(),
    }
}

/// A doorway narrower than a cell holds no cell centre: the grid cannot pass it, so the room behind
/// it is unreachable and building the field fails.
#[test]
fn room_behind_a_doorway_narrower_than_a_cell_throws() {
    let mut surface = GeometryBuilder::new();
    let left = without_holes(&[
        (0., 0.),
        (10., 0.),
        (10., 5.),
        (10., 5.04),
        (10., 10.),
        (0., 10.),
    ]);
    let right = without_holes(&[
        (11., 0.),
        (21., 0.),
        (21., 10.),
        (11., 10.),
        (11., 5.04),
        (11., 5.),
    ]);
    let a = surface.add_region(&left, 0.0, "").unwrap();
    let b = surface.add_region(&right, 0.0, "").unwrap();
    surface
        .connect_regions(
            a,
            edge((10., 5.), (10., 5.04)),
            b,
            edge((11., 5.), (11., 5.04)),
            "",
        )
        .unwrap();
    let geo: Arc<Geometry> = surface.build().unwrap();
    assert!(field_of(&to_floorfield(&geo), 0.1).is_err());
}

#[test]
fn routable_locations() {
    let floors = floors_joined_by_stairs();
    let field = field_over(&floors.geometry, 0.1);
    assert!(field.region_can_route_from(floors.room_1, p2d((2.5, 2.5))));
    assert!(field.region_can_route_from(floors.room_2, p2d((12.5, 2.5))));
    // On the upper floor, not the ground.
    assert!(!field.region_can_route_from(floors.room_1, p2d((12.5, 2.5))));
    // Off the surface.
    assert!(!field.region_can_route_from(floors.room_1, p2d((20., 2.5))));
}

/// An exit over both rooms and the doorway between them is one destination: inside any piece the
/// travel time is zero, and each room heads for its own side.
#[test]
fn exit_spanning_several_regions() {
    let rooms = two_rooms();
    let geo = &rooms.geometry;
    let exit = Polygon::new(&rectangle_points((9.5, 4.), (11.5, 6.))).unwrap();
    let pieces: Vec<AreaPiece> = geo
        .region_ids()
        .flat_map(|region| geo.clip_to_region(&exit, region).unwrap())
        .map(|piece| AreaPiece {
            region: piece.region_id,
            outer: to_ring(&piece.polygon),
        })
        .collect();
    assert_eq!(pieces.len(), 3);

    let mut field = field_over(geo, 0.1);
    let dest = field.add_area_destination(&pieces).unwrap();

    // Inside the exit, in each of its three pieces: there, the zero vector.
    for (region, p) in [
        (rooms.room_1, (9.8, 5.)),
        (rooms.connector, (10.5, 5.)),
        (rooms.room_2, (11.2, 5.)),
    ] {
        assert_eq!(time_at(&mut field, region, dest, p), 0.0, "region {region}");
        let dir = field.region_direction(region, p2d(p), dest).unwrap();
        assert_eq!((dir.x, dir.y), (0.0, 0.0), "region {region}");
    }
    // Just outside it in room 1 (the exit spans x 9.5..11.5): a unit vector towards it.
    let outside = field
        .region_direction(rooms.room_1, p2d((8.5, 5.)), dest)
        .unwrap();
    assert_near(outside.x.hypot(outside.y), 1.0, 1e-12);
    assert!(outside.x > 0.9);

    let start = location(geo, (2., 5.), rooms.room_1);
    let path = trace(geo, &mut field, start, dest);
    let last = path.last().unwrap();
    assert_eq!(
        last.region(),
        rooms.room_1,
        "room 1 heads for its own piece"
    );
    assert!(last.xy().x > 9.4);
}

/// A seam on a hole edge: the ground floor opens through the inner edge of its hole onto a ramp
/// leading up to a platform inside the hole.
#[test]
fn seam_on_a_hole_edge() {
    let mut surface = GeometryBuilder::new();
    let ground = PolyWithHoles {
        outer: rectangle_points((0., 0.), (20., 10.)),
        holes: vec![ring(&[
            (2., 2.),
            (18., 2.),
            (18., 8.),
            (2., 8.),
            (2., 7.),
            (2., 3.),
        ])],
    };
    let ground = surface.add_region(&ground, 0.0, "").unwrap();
    let platform = without_holes(&[(12., 3.), (17., 3.), (17., 7.), (12., 7.)]);
    let platform = surface.add_region(&platform, 1.0, "").unwrap();
    surface
        .connect_regions(
            ground,
            edge((2., 3.), (2., 7.)),
            platform,
            edge((12., 3.), (12., 7.)),
            "",
        )
        .unwrap();
    let geo = surface.build().unwrap();

    let mut field = field_over(&geo, 0.1);
    let dest = field.add_point_destination(platform, 15., 5.).unwrap();
    let path = trace(&geo, &mut field, location(&geo, (1., 5.), ground), dest);
    let last = path.last().unwrap();
    assert_eq!(last.region(), platform);
    assert_near(last.xy().x, 15.0, 0.15);
    assert_near(last.z(), 1.0, 1e-9);
}

/// Two floors over the same footprint: a destination on the upper floor is reached by the ramp,
/// never straight through the floor above or below.
#[test]
fn stacked_floors_are_kept_apart() {
    let floors = stacked_floors_with_ramp(3.0);
    let geo = &floors.geometry;
    let mut field = field_over(geo, 0.1);
    let dest = field.add_point_destination(floors.room_2, 2., 2.).unwrap();

    // Right below the target: 4.5 m to the ramp, ~8.5 m up it, ~12.4 m back on the upper floor.
    assert!(time_at(&mut field, floors.room_1, dest, (2., 2.)) > 20.0);

    let start = location(geo, (2., 2.), floors.room_1);
    let path = trace(geo, &mut field, start, dest);
    assert!(path.iter().any(|p| p.region() == floors.connector));
    let last = path.last().unwrap();
    assert_eq!(last.region(), floors.room_2);
    assert_near(last.xy().x, 2.0, 0.15);
}

/// The length walked along the field's directions, against the exact geodesic.
#[test]
fn compared_with_the_exact_geodesic() {
    let floors = floors_joined_by_stairs();
    let rooms = two_rooms();
    let cases = [
        (
            "two floors + stairs",
            &floors.geometry,
            (floors.room_1, (1., 2.5, 0.)),
            (floors.room_2, (14., 4., 3.)),
        ),
        (
            "doorway",
            &rooms.geometry,
            (rooms.room_1, (5., 1., 0.)),
            (rooms.room_2, (20., 9., 0.)),
        ),
    ];
    for (name, geo, (from_region, from), (to_region, to)) in cases {
        let p3d = |(x, y, z): (f64, f64, f64)| Point3 { x, y, z };
        let mut geodesic = SurfaceMeshShortestPathRoutingEngine::new(
            Arc::clone(geo),
            SurfaceMeshShortestPathRoutingEngine::DEFAULT_WALL_CLEARANCE,
        )
        .unwrap();
        let shortest = length_3d(geodesic.get_shortest_path(p3d(from), p3d(to)).unwrap());
        let mut field = field_over(geo, 0.1);
        let dest = field.add_point_destination(to_region, to.0, to.1).unwrap();
        let start = location(geo, (from.0, from.1), from_region);
        let walked = length_of(&trace(geo, &mut field, start, dest));

        assert!(
            (walked / shortest - 1.0).abs() < 0.03,
            "{name}: walked {walked} vs {shortest}"
        );
    }
}

/// The texts are not compared in the C++ suite.
#[test]
fn errors_become_exceptions() {
    #[track_caller]
    fn fails<T>(result: Result<T, MultiRegionError>, text: &str) {
        assert_eq!(result.err().unwrap().to_string(), text);
    }
    let floors = floors_joined_by_stairs();
    let geo = &floors.geometry;
    let ground = floors.room_1;
    let mut field = field_over(geo, 0.1);
    fails(
        field.add_point_destination(ground, 50., 50.),
        "(50, 50) is not walkable in region 0",
    );
    fails(
        field.add_point_destination(RegionId(7), 1., 1.),
        "unknown region 7",
    );
    fails(
        field.region_direction(ground, p2d((1., 1.)), DestinationId(42)),
        "unknown destination 42",
    );
    let dest = field.add_point_destination(ground, 1., 2.5).unwrap();
    fails(
        field.add_point_destination(ground, f64::NAN, 1.),
        "invalid input: coordinates must be finite, got (NaN, 1)",
    );
    fails(
        field.region_direction(ground, p2d((f64::INFINITY, 1.)), dest),
        "invalid input: coordinates must be finite, got (inf, 1)",
    );
    // Far off the grid.
    assert!(
        field
            .region_direction(ground, p2d((1e300, 1.)), dest)
            .is_err()
    );
    let graph = to_floorfield(geo);
    assert!(field_of(&graph, 0.0).is_err(), "cell size");
    assert!(field_of(&graph, 1e-5).is_err(), "grid too large");

    let mut no_such_edge = graph.clone();
    no_such_edge.seams[0].index = 99;
    assert!(field_of(&no_such_edge, 0.1).is_err());
    let mut one_direction_only = graph;
    one_direction_only.seams.pop();
    assert!(field_of(&one_direction_only, 0.1).is_err());
}
