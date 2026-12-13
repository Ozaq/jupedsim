// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    error::{Error, Result},
    geometry::{Geometry, GeometryBuilder, RegionId},
    kernel::Point,
    polygon::{PolyWithHoles, Ring},
    predicates::{Orientation, orientation},
};

use crate::geometry_fixtures::{
    Xy, edge, rectangle_points, ring, stacked_floors_with_ramp, straight_stair_to_a_landing,
};

fn polygon(outer: &[Xy], holes: &[&[Xy]]) -> PolyWithHoles {
    PolyWithHoles {
        outer: ring(outer),
        holes: holes.iter().map(|hole| ring(hole)).collect(),
    }
}

fn rectangle(lower_left: Xy, upper_right: Xy) -> PolyWithHoles {
    PolyWithHoles {
        outer: rectangle_points(lower_left, upper_right),
        holes: Vec::new(),
    }
}

/// The two floors most tests connect: ground, x in [0, 10], z = 0, and upper, x in [14, 20], z = 1;
/// y in [0, 10].
fn two_floors() -> (GeometryBuilder, RegionId, RegionId) {
    let mut builder = GeometryBuilder::new();
    let ground = rectangle((0., 0.), (10., 10.));
    let ground = builder.add_region(&ground, 0.0, "").unwrap();
    let upper = rectangle((14., 0.), (20., 10.));
    let upper = builder.add_region(&upper, 1.0, "").unwrap();
    (builder, ground, upper)
}

/// Joins `two_floors` by a flight.
fn connect(builder: &mut GeometryBuilder, ground: RegionId, upper: RegionId) -> Result<RegionId> {
    let (from, to) = (edge((10., 0.), (10., 10.)), edge((14., 0.), (14., 10.)));
    builder.connect_regions(ground, from, upper, to, "")
}

/// Checks that the seam (between regions `from` and `to`) connects `a` and `b` and that the point
/// `inside` is left to the seam (has to be in region `from`).
#[track_caller]
fn assert_seam(
    geometry: &Geometry,
    (from, to): (RegionId, RegionId),
    (a, b): (Xy, Xy),
    inside: Xy,
) {
    let region = &geometry.region_graph_2d().unwrap()[from.0];
    let (_, seam) = region.seams.iter().find(|(other, _)| *other == to).unwrap();
    let ring = region.polygon.rings().nth(seam.ring).unwrap();
    let source = ring[seam.index];
    let target = ring[(seam.index + 1) % ring.len()];
    assert_eq!((source, target), (a.into_point(), b.into_point()));
    let turn = orientation(source, target, inside.into_point());
    assert_eq!(turn, Orientation::Counterclockwise);
}

trait IntoPoint {
    fn into_point(self) -> Point;
}

impl IntoPoint for Xy {
    fn into_point(self) -> Point {
        Point::new(self.0, self.1)
    }
}

/// Asserts that `result` is an error of the simulation containing `message`.
#[track_caller]
fn assert_error<T>(result: Result<T>, message: &str) {
    let error = result.err().expect("no error");
    assert!(error.is_simulation_error());
    assert!(error.to_string().contains(message), "{error}");
}

/// Asserts that `add_region` rejects `polygon` with an error containing `message`.
#[track_caller]
fn assert_rejected(polygon: &PolyWithHoles, message: &str) {
    let result = GeometryBuilder::new().add_region(polygon, 0.0, "");
    assert_error(result, message);
}

#[test]
fn non_finite_coordinates_are_rejected() {
    let square = rectangle((0., 0.), (1., 1.));
    for bad in [f64::INFINITY, f64::NAN] {
        let with_bad_corner = polygon(&[(0., 0.), (bad, 0.), (1., 1.), (0., 1.)], &[]);
        let mut builder = GeometryBuilder::new();
        assert_error(builder.add_region(&with_bad_corner, 0.0, ""), "finite");
        assert_error(builder.add_region(&square, bad, ""), "finite");
    }
}

#[test]
fn non_finite_or_huge_coordinates_anywhere_are_rejected() {
    const OUTER: &[Xy] = &[(0., 0.), (10., 0.), (10., 10.), (0., 10.)];
    for bad in [f64::INFINITY, f64::NEG_INFINITY, f64::NAN, 1e155] {
        let mut builder = GeometryBuilder::new();
        let in_outer = polygon(&[(0., 0.), (1., bad), (1., 1.)], &[]);
        assert_error(builder.add_region(&in_outer, 0.0, ""), "finite");
        let in_hole = polygon(OUTER, &[&[(2., 2.), (3., 2.), (3., bad)]]);
        assert_error(builder.add_region(&in_hole, 0.0, ""), "finite");
        let height = builder.add_region(&polygon(OUTER, &[]), bad, "");
        assert_error(height, "finite");
    }
}

#[test]
fn closed_rings_are_rejected() {
    const CLOSED: &[Xy] = &[(0., 0.), (1., 0.), (1., 1.), (0., 0.)];
    const OUTER: &[Xy] = &[(-1., -1.), (2., -1.), (2., 2.), (-1., 2.)];
    assert_rejected(&polygon(CLOSED, &[]), "");
    assert_rejected(&polygon(OUTER, &[CLOSED]), "");
}

/// Compares like CGAL does: where a ring starts is of no importance.
#[track_caller]
fn assert_same_ring(actual: &Ring, expected: &[Xy]) {
    let expected = ring(expected);
    let start = expected.iter().position(|p| *p == actual[0]).unwrap();
    let rotated: Vec<_> = [&expected[start..], &expected[..start]].concat();
    assert_eq!(*actual, rotated);
}

#[test]
fn polygon_rings_have_correct_orientation() {
    // Boundary clockwise and hole counterclockwise: the wrong way around.
    let input = polygon(
        &[(0., 0.), (0., 10.), (10., 10.), (10., 0.)],
        &[&[(2., 2.), (4., 2.), (4., 4.), (2., 4.)]],
    );
    let mut builder = GeometryBuilder::new();
    let region = builder.add_region(&input, 0.0, "").unwrap();

    let geometry = builder.build().unwrap();
    let poly = &geometry.region_graph_2d().unwrap()[region.0].polygon;
    // boundary should be counterclockwise, hole clockwise.
    assert_same_ring(&poly.outer, &[(0., 0.), (10., 0.), (10., 10.), (0., 10.)]);
    assert_eq!(poly.holes.len(), 1);
    assert_same_ring(&poly.holes[0], &[(2., 2.), (2., 4.), (4., 4.), (4., 2.)]);
}

#[test]
fn check_stairs_poly() {
    let stair = straight_stair_to_a_landing();
    let graph = stair.geometry.region_graph_2d().unwrap();
    assert_eq!(graph.len(), 3);
    let flight = &graph[stair.connector.0].polygon;
    assert_same_ring(&flight.outer, &[(10., 0.), (15., 0.), (15., 8.), (10., 8.)]);
    assert!(flight.holes.is_empty());
}

#[test]
fn seams_of_connection() {
    let stair = straight_stair_to_a_landing();
    let (ground, flight, landing) = (stair.room_1, stair.connector, stair.room_2);
    let (on_ground, on_flight, on_landing) = ((5., 4.), (12.5, 4.), (17.5, 4.));

    let geo = &stair.geometry;
    let graph = geo.region_graph_2d().unwrap();
    let seams: usize = graph.iter().map(|region| region.seams.len()).sum();
    assert_eq!(seams, 4); // both directions at each seam
    let is_joined = |from: RegionId, to| graph[from.0].seams.iter().any(|(other, _)| *other == to);
    assert!(!is_joined(ground, landing));
    assert!(!is_joined(landing, ground));

    let (foot, head) = (((10., 0.), (10., 8.)), ((15., 0.), (15., 8.)));
    let reversed = |(a, b)| (b, a);
    assert_seam(geo, (ground, flight), foot, on_ground);
    assert_seam(geo, (flight, ground), reversed(foot), on_flight);
    assert_seam(geo, (flight, landing), head, on_flight);
    assert_seam(geo, (landing, flight), reversed(head), on_landing);
}

#[test]
fn seam_on_hole_edge() {
    let mut builder = GeometryBuilder::new();
    let with_hole = polygon(
        &[(0., 0.), (20., 0.), (20., 10.), (0., 10.)],
        &[&[(2., 2.), (18., 2.), (18., 8.), (2., 8.), (2., 7.), (2., 3.)]],
    );
    let ground = builder.add_region(&with_hole, 0.0, "").unwrap();
    let upper = rectangle((12., 3.), (17., 7.));
    let upper = builder.add_region(&upper, 1.0, "").unwrap();
    let (from, to) = (edge((2., 3.), (2., 7.)), edge((12., 3.), (12., 7.)));
    let stairs = builder.connect_regions(ground, from, upper, to, "");
    let stairs = stairs.unwrap();

    let geometry = builder.build().unwrap();
    let (other, seam) = &geometry.region_graph_2d().unwrap()[ground.0].seams[0];
    assert_eq!((*other, seam.ring), (stairs, 1));
    assert_seam(&geometry, (ground, stairs), ((2., 3.), (2., 7.)), (1., 5.));
    assert_seam(&geometry, (stairs, ground), ((2., 7.), (2., 3.)), (7., 5.));
}

#[test]
fn builder_cannot_be_used_after_build() {
    let (mut builder, ground, upper) = two_floors();
    connect(&mut builder, ground, upper).unwrap();
    builder.build().unwrap();

    assert_error(builder.build(), "already built");
    let another = rectangle((0., 20.), (10., 30.));
    assert_error(builder.add_region(&another, 0.0, ""), "already built");
    let (from, to) = (edge((0., 10.), (0., 0.)), edge((20., 0.), (20., 10.)));
    assert_error(
        builder.connect_regions(ground, from, upper, to, ""),
        "already built",
    );
}

#[test]
fn name_reaches_the_geometry() {
    let mut builder = GeometryBuilder::new();
    let ground = rectangle((0., 0.), (10., 10.));
    let ground = builder.add_region(&ground, 0.0, "ground").unwrap();
    let upper = rectangle((14., 0.), (20., 10.));
    let upper = builder.add_region(&upper, 1.0, "").unwrap();
    let (from, to) = (edge((10., 0.), (10., 10.)), edge((14., 0.), (14., 10.)));
    let stair = builder.connect_regions(ground, from, upper, to, "stair");
    let geometry = builder.build().unwrap();

    assert_eq!(geometry.region_name(ground), "ground");
    assert_eq!(geometry.region_name(upper), "");
    assert_eq!(geometry.region_name(stair.unwrap()), "stair");
}

#[test]
fn the_empty_name_names_no_region() {
    let (mut builder, ground, upper) = two_floors();
    connect(&mut builder, ground, upper).unwrap();
}

#[test]
fn name_used_twice_is_rejected() {
    const MESSAGE: &str = "The region name 'ground' is already used.";
    let mut builder = GeometryBuilder::new();
    let ground = rectangle((0., 0.), (10., 10.));
    let ground = builder.add_region(&ground, 0.0, "ground").unwrap();
    let upper = rectangle((14., 0.), (20., 10.));
    let upper = builder.add_region(&upper, 1.0, "").unwrap();

    let another = rectangle((0., 20.), (10., 30.));
    assert_error(builder.add_region(&another, 0.0, "ground"), MESSAGE);
    let (from, to) = (edge((10., 0.), (10., 10.)), edge((14., 0.), (14., 10.)));
    let connector = builder.connect_regions(ground, from, upper, to, "ground");
    assert_error(connector, MESSAGE);
}

#[test]
fn name_follows_the_id_in_messages() {
    let mut builder = GeometryBuilder::new();
    let ground = rectangle((0., 0.), (10., 10.));
    builder.add_region(&ground, 0.0, "ground").unwrap();
    let unnamed = rectangle((0., 20.), (10., 30.));
    builder.add_region(&unnamed, 0.0, "").unwrap();

    assert_error(
        builder.add_region(&rectangle((5., 5.), (15., 8.)), 0.0, ""),
        "New region overlaps with region 0 (name='ground').",
    );
    assert_error(
        builder.add_region(&rectangle((5., 25.), (15., 28.)), 0.0, ""),
        "New region overlaps with region 1 (name='').",
    );
}

#[test]
fn failed_add_or_connect_leaves_the_builder_unchanged() {
    let mut builder = GeometryBuilder::new();
    let ground = rectangle((0., 0.), (10., 10.));
    let ground = builder.add_region(&ground, 0.0, "").unwrap();
    let overlapping = rectangle((5., 5.), (15., 15.));
    assert_error(builder.add_region(&overlapping, 0.0, ""), "overlaps");
    let upper = rectangle((14., 0.), (20., 10.));
    let upper = builder.add_region(&upper, 1.0, "").unwrap();
    // Fails as the connector is not simple; its seams must not count as connected afterwards.
    let (from, to) = (edge((10., 0.), (10., 10.)), edge((14., 0.), (20., 0.)));
    let connector = builder.connect_regions(ground, from, upper, to, "");
    assert_error(connector, "");

    connect(&mut builder, ground, upper).unwrap();
    assert_eq!(builder.build().unwrap().region_count(), 3);
}

#[test]
fn failed_build_leaves_the_builder_usable() {
    let (mut builder, ground, upper) = two_floors();
    assert_error(builder.build(), "not connected");

    connect(&mut builder, ground, upper).unwrap();
    assert_eq!(builder.build().unwrap().region_count(), 3);
}

#[test]
fn connector_ignores_seam_direction() {
    let froms = [((10., 0.), (10., 10.)), ((10., 10.), (10., 0.))];
    let tos = [((14., 0.), (14., 10.)), ((14., 10.), (14., 0.))];
    for from in froms {
        for to in tos {
            let (mut builder, ground, upper) = two_floors();
            let (from, to) = (edge(from.0, from.1), edge(to.0, to.1));
            let connector = builder.connect_regions(ground, from, upper, to, "");
            connector.unwrap();
            assert_eq!(builder.build().unwrap().region_count(), 3);
        }
    }
}

/// Connects the edge `from` of the first floor to the edge `to` of the second one.
fn connect_floors(
    (first, first_height, from): (PolyWithHoles, f64, (Xy, Xy)),
    (second, second_height, to): (PolyWithHoles, f64, (Xy, Xy)),
) -> Result<RegionId> {
    let mut builder = GeometryBuilder::new();
    let first = builder.add_region(&first, first_height, "").unwrap();
    let second = builder.add_region(&second, second_height, "").unwrap();
    let (from, to) = (edge(from.0, from.1), edge(to.0, to.1));
    builder.connect_regions(first, from, second, to, "")
}

#[test]
fn connector_on_top_of_both_regions_is_rejected() {
    let square = rectangle((0., 0.), (5., 5.));
    let connector = connect_floors(
        (square.clone(), 0.0, ((5., 0.), (5., 5.))),
        (square, 3.0, ((0., 0.), (0., 5.))),
    );
    assert_error(connector, "");
}

#[test]
fn nearly_parallel_seams_are_accepted() {
    // Parallel on paper, but 2.3 - 2 != 0.3 in double.
    let ground = polygon(&[(0., -1.), (1., -1.), (1., 0.3), (0., 0.)], &[]);
    let upper = polygon(&[(0., 2.), (1., 2.3), (1., 3.3), (0., 3.)], &[]);
    let connector = connect_floors(
        (ground, 0.0, ((0., 0.), (1., 0.3))),
        (upper, 1.0, ((0., 2.), (1., 2.3))),
    );
    connector.unwrap();
}

#[test]
fn non_parallel_seams_are_rejected() {
    let connector = connect_floors(
        (rectangle((0., 0.), (5., 5.)), 0.0, ((5., 0.), (5., 5.))),
        (
            rectangle((10., 10.), (15., 15.)),
            3.0,
            ((10., 10.), (15., 10.)),
        ),
    );
    assert_error(connector, "");
}

#[test]
fn narrow_connector_is_rejected() {
    let connector = connect_floors(
        (
            rectangle((0., 0.), (10., 10.)),
            0.0,
            ((10., 0.), (10., 10.)),
        ),
        (
            rectangle((10.01, 0.), (20., 10.)),
            0.0,
            ((10.01, 0.), (10.01, 10.)),
        ),
    );
    assert_error(connector, "closer than");
}

#[test]
fn flat_connector_may_have_three_collinear_corners() {
    // The connector (0, 0), (1, 0), (2, 0), (0, 1) is a triangle with a corner on one side.
    let second = polygon(&[(0., 1.), (2., 0.), (3., 2.), (0., 3.)], &[]);
    let connector = connect_floors(
        (rectangle((0., -1.), (1., 0.)), 0.0, ((0., 0.), (1., 0.))),
        (second, 0.0, ((0., 1.), (2., 0.))),
    );
    connector.unwrap();
}

#[test]
fn overlapping_floors_are_rejected() {
    let mut builder = GeometryBuilder::new();
    let floor = rectangle((0., 0.), (10., 10.));
    builder.add_region(&floor, 0.0, "").unwrap();
    let overlapping = rectangle((5., 5.), (15., 15.));
    let result = builder.add_region(&overlapping, 0.0, "");
    assert_error(result, "overlaps with region");
}

#[test]
fn floors_less_than_the_headroom_above_each_other_are_rejected() {
    // The floors of `stacked_floors_with_ramp(1.0)`.
    let floor = PolyWithHoles {
        outer: rectangle_points((0., 0.), (20., 10.)),
        holes: vec![rectangle_points((6., 4.), (14., 6.))],
    };
    let mut builder = GeometryBuilder::new();
    builder.add_region(&floor, 0.0, "").unwrap();
    assert_error(builder.add_region(&floor, 1.0, ""), "headroom");
}

#[test]
fn floors_the_headroom_above_each_other_are_accepted() {
    stacked_floors_with_ramp(1.5);
}

#[test]
fn floors_touching_along_an_edge_are_rejected() {
    let mut builder = GeometryBuilder::new();
    let floor = rectangle((0., 0.), (10., 10.));
    builder.add_region(&floor, 0.0, "").unwrap();
    let touching = rectangle((10., 2.), (20., 8.));
    let result = builder.add_region(&touching, 0.0, "");
    assert_error(result, "touches region");
}

#[test]
fn empty_builder_is_rejected() {
    let result = GeometryBuilder::new().build();
    assert!(matches!(result, Err(Error::Simulation(_))));
}

#[test]
fn seam_carries_one_connector() {
    let (mut builder, ground, upper) = two_floors();
    let other = rectangle((14., 12.), (20., 20.));
    let other = builder.add_region(&other, 1.0, "").unwrap();
    connect(&mut builder, ground, upper).unwrap();

    let other_edge = edge((14., 12.), (14., 20.));
    let from_ground = edge((10., 10.), (10., 0.));
    let connector = builder.connect_regions(ground, from_ground, other, other_edge, "");
    assert_error(connector, "already connected");
    let to_upper = edge((14., 10.), (14., 0.));
    let connector = builder.connect_regions(other, other_edge, upper, to_upper, "");
    assert_error(connector, "already connected");
}

#[test]
fn nearly_degenerate_overlap_is_rejected_exactly() {
    // Two rotated rooms sharing part of a wall; the inexact check crashed on this pair.
    let mut builder = GeometryBuilder::new();
    let first = polygon(
        &[
            (100., 50.),
            (103.27540230041636, 50.402168833236985),
            (102.94635507322246, 53.08204344266856),
            (99.6709527728061, 52.67987460943157),
        ],
        &[],
    );
    builder.add_region(&first, 0.0, "").unwrap();
    let second = polygon(
        &[
            (103.21446762871379, 50.898441909057645),
            (106.48986992913015, 51.30061074229464),
            (106.2826920453414, 52.98793920008488),
            (103.00728974492503, 52.585770366847896),
        ],
        &[],
    );
    assert_error(builder.add_region(&second, 0.0, ""), "region");
}

#[test]
fn floors_whose_heights_differ_by_float_noise_overlap() {
    let height = 0.1 + 0.2;
    assert_ne!(height, 0.3);
    let mut builder = GeometryBuilder::new();
    let floor = rectangle((0., 0.), (10., 10.));
    builder.add_region(&floor, 0.3, "").unwrap();
    let overlapping = rectangle((5., 5.), (15., 15.));
    let result = builder.add_region(&overlapping, height, "");
    assert_error(result, "overlaps with region");
}

#[test]
fn connector_between_heights_differing_by_float_noise_is_flat() {
    // Non-parallel seams are fine for a flat connector.
    let height = 0.1 + 0.2;
    assert_ne!(height, 0.3);
    let second = polygon(&[(14., 0.), (20., 0.), (20., 10.), (12., 10.)], &[]);
    let connector = connect_floors(
        (
            rectangle((0., 0.), (10., 10.)),
            0.3,
            ((10., 0.), (10., 10.)),
        ),
        (second, height, ((12., 10.), (14., 0.))),
    );
    connector.unwrap();
}

#[test]
fn vertex_within_rounding_of_an_edge_is_reported() {
    // The hole's first vertex lies 8.6e-16 m inside the slanted boundary edge.
    let input = polygon(
        &[
            (-1.7621260100290268, 6.333376538516342),
            (2.40986716807019, 3.577569411394854),
            (20.202159898075355, 30.513171385057028),
            (16.030166719976137, 33.26897851217851),
        ],
        &[&[
            (8.882473605724929, 13.37639373282793),
            (7.772494257392937, 13.510355840442305),
            (8.323655682817234, 14.34475447606215),
        ]],
    );
    assert_rejected(&input, "closer than");
}

const SQUARE: &[Xy] = &[(0., 0.), (10., 0.), (10., 10.), (0., 10.)];

#[test]
fn hole_nearly_touching_the_boundary_is_rejected() {
    let input = polygon(SQUARE, &[&[(1e-9, 5.), (2., 4.), (2., 6.)]]);
    assert_rejected(&input, "closer than");
}

#[test]
fn vertex_near_an_edge_is_rejected() {
    // A narrow slit from the top whose tip ends 1 mm above the bottom edge.
    let slit = [
        (0., 0.),
        (10., 0.),
        (10., 10.),
        (5., 10.),
        (5., 0.001),
        (4.9, 10.),
        (0., 10.),
    ];
    assert_rejected(&polygon(&slit, &[]), "closer than");
}

#[test]
fn parallel_walls_near_each_other_are_rejected() {
    // The holes' facing edges are 1 mm apart, their vertices are not close to each other.
    let holes: [&[Xy]; 2] = [
        &[(2., 2.), (8., 2.), (8., 4.), (2., 4.)],
        &[(3., 4.001), (7., 4.001), (7., 6.), (3., 6.)],
    ];
    assert_rejected(&polygon(SQUARE, &holes), "closer than");
}

#[test]
fn holes_sharing_a_vertex_are_rejected() {
    let holes: [&[Xy]; 2] = [
        &[(2., 2.), (4., 2.), (4., 4.), (2., 4.)],
        &[(4., 4.), (6., 4.), (6., 6.)],
    ];
    assert_rejected(
        &polygon(SQUARE, &holes),
        "closer than 0.025 m to each other at (4, 4)",
    );
}

#[test]
fn hole_at_the_clearance_from_the_boundary_is_accepted() {
    let input = polygon(SQUARE, &[&[(0.03, 5.), (2., 4.), (2., 6.)]]);
    let result = GeometryBuilder::new().add_region(&input, 0.0, "");
    result.unwrap();
}
