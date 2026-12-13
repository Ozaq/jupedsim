// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    error::Error,
    geometry::{AreaPiece, Geometry, Location, NEAR_Z_TOLERANCE, RegionId},
    kernel::{Point, Point3, Vector},
    line_segment::LineSegment,
    polygon::{Polygon, ring_orientation},
    predicates::Orientation,
};

use crate::geometry_fixtures::{
    Xy, edge, from_polygon, ramp, rectangle, rectangle_points, rectangle_with_hole, ring,
    stacked_floors, stair_turning_on_a_landing, straight_stair_to_a_landing, switchback_stair,
    two_rooms, u_stair,
};

/// True iff some segment of `answer` lies on `wall`.
///
/// An answer is made of the visible stretches of a wall, clipped to the query radius, so a wall is
/// named by where it runs and not by a segment to compare against.
fn sees_part_of(answer: &[LineSegment], (from, to): (Xy, Xy)) -> bool {
    let wall = edge(from, to);
    let along = wall.p2 - wall.p1;
    let on_wall = |p: Point| {
        let offset = p - wall.p1;
        let t = offset.scalar_product(along) / along.scalar_product(along);
        along.cross_product(offset).abs() <= 1e-9 && (-1e-9..=1.0 + 1e-9).contains(&t)
    };
    answer
        .iter()
        .any(|piece| on_wall(piece.p1) && on_wall(piece.p2))
}

/// How many answered pieces run along the horizontal line at `y`. Where two storeys carry a wall on
/// the same line in plan, counting is what tells one storey's answer from two.
fn pieces_along(answer: &[LineSegment], y: f64) -> usize {
    answer
        .iter()
        .filter(|piece| piece.p1.y == y && piece.p2.y == y)
        .count()
}

fn total_area(pieces: &[AreaPiece]) -> f64 {
    let doubled_area = |ring: &[Point]| -> f64 {
        std::iter::zip(ring, ring.iter().cycle().skip(1))
            .map(|(p, q)| p.x * q.y - q.x * p.y)
            .sum()
    };
    pieces.iter().map(|p| doubled_area(&p.polygon) / 2.0).sum()
}

#[track_caller]
fn assert_near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() <= 1e-9, "{actual} != {expected}");
}

#[track_caller]
fn near_z(geo: &Geometry, x: f64, y: f64, z: f64, tolerance: f64) -> Location {
    geo.get_location_near_z(Point::new(x, y), z, tolerance)
        .unwrap()
        .expect("no surface there")
}

/// Height at (x, y) in the given region, which has to lie there.
#[track_caller]
fn height_in_region(geo: &Geometry, region: RegionId, x: f64, y: f64) -> f64 {
    let location = geo.locate_in_region(region, Point::new(x, y)).unwrap();
    location.unwrap().point.z
}

// -- locate --

#[test]
fn flat_region_yields_ground_height() {
    let room = rectangle((0., 0.), (10., 10.));
    assert_eq!(room.geometry.region_count(), 1);
    let location = room
        .geometry
        .locate_in_region(room.room_id, Point::new(5., 5.));
    let point = location.unwrap().unwrap().point;
    assert_near(point.x, 5.0);
    assert_near(point.y, 5.0);
    assert_near(point.z, 0.0);
}

#[test]
fn point_outside_region_footprint_misses() {
    let floors = stacked_floors((0., 0.), (10., 10.), 3.0);
    let location = floors
        .geometry
        .locate_in_region(floors.room_1, Point::new(20., 20.));
    assert_eq!(location.unwrap(), None);
}

#[test]
fn ramp_interpolates_height_on_face() {
    // by construction: z == 0.4*y
    let ramp = ramp((5., 0.), (15., 10.), 4.0);
    let height = |x, y| height_in_region(&ramp.geometry, ramp.connector, x, y);
    assert_near(height(10., 2.), 0.8);
    assert_near(height(10., 9.), 3.6);
}

#[test]
fn region_id_disambiguates_stacked_floors() {
    let rooms = stacked_floors((0., 0.), (10., 10.), 3.0);
    assert_eq!(rooms.geometry.region_count(), 3); // both floors and the stair joining them
    // Same (x,y), two sheets: the region id picks which one.
    let height = |region| height_in_region(&rooms.geometry, region, 5., 5.);
    assert_near(height(rooms.room_1), 0.0);
    assert_near(height(rooms.room_2), 3.0);
}

// -- get_location --

#[track_caller]
fn assert_no_location(geo: &Geometry, x: f64, y: f64, region: RegionId) {
    let error = geo.get_location(Point::new(x, y), region).unwrap_err();
    assert!(error.is_simulation_error());
}

#[test]
fn off_the_surface_throws() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    assert_no_location(&room.geometry, 20., 20., room.room_id);
    assert_no_location(&room.geometry, 5., 5., room.room_id);
}

#[test]
fn region_id_picks_among_floors_on_top_of_each_other() {
    // Over (5, 6) the upper floor lies above the ground floor.
    let stair = switchback_stair();
    let loc = stair
        .geometry
        .get_location(Point::new(5., 6.), stair.room_2);
    let loc = loc.unwrap();
    assert_eq!(loc.region(), stair.room_2);
    assert_near(loc.z(), 3.0);
}

#[test]
fn point_off_the_given_region_throws() {
    let stair = straight_stair_to_a_landing();
    assert_no_location(&stair.geometry, 5., 4., stair.room_2);
}

#[test]
fn unknown_region_id_throws() {
    let stair = straight_stair_to_a_landing();
    assert_eq!(stair.geometry.region_count(), 3);
    assert_no_location(&stair.geometry, 5., 4., RegionId(3));
}

#[test]
fn near_z_on_a_seam_takes_the_lowest_region_id() {
    // Seams at the foot (x = 10) and the head (x = 15) of the flight.
    let stair = straight_stair_to_a_landing();

    let foot = near_z(&stair.geometry, 10., 4., 0.0, NEAR_Z_TOLERANCE);
    assert_eq!(foot.region(), stair.room_1.min(stair.connector));
    assert_near(foot.z(), 0.0);

    let head = near_z(&stair.geometry, 15., 4., 3.0, NEAR_Z_TOLERANCE);
    assert_eq!(head.region(), stair.connector.min(stair.room_2));
    assert_near(head.z(), 3.0);
}

#[test]
fn on_a_seam_either_region_id_is_accepted() {
    // The foot of the flight, x = 10, lies on both the ground floor and the flight.
    let stair = straight_stair_to_a_landing();
    for region in [stair.room_1, stair.connector] {
        let loc = stair.geometry.get_location(Point::new(10., 4.), region);
        assert_eq!(loc.unwrap().region(), region);
    }
}

// -- from a polygon --

#[test]
fn hole_is_not_walkable() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    assert_eq!(room.geometry.region_count(), 1);
    let is_valid = |x, y| {
        let p = Point3 { x, y, z: 1. };
        room.geometry.is_valid_location(p).unwrap()
    };
    assert!(is_valid(1., 1.));
    assert!(!is_valid(5., 5.)); // inside the hole
    assert!(!is_valid(20., 20.)); // outside geometry
    // All lifted vertices sit at z=0.
    assert!(room.geometry.vertices().iter().all(|v| v.z == 0.0));
}

#[test]
fn keeps_the_polygon_it_was_lifted_from() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    let poly = room.geometry.polygon(room.room_id).unwrap();
    assert_eq!(poly.outer.len(), 4);
    assert_eq!(poly.holes.len(), 1);
}

#[test]
fn region_id_out_of_range_throws() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    assert!(
        room.geometry
            .polygon(RegionId(1))
            .unwrap_err()
            .is_simulation_error()
    );
}

// -- model queries --

#[test]
fn everything_answered_is_within_the_radius() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    let who = near_z(&room.geometry, 2., 5., 0.0, NEAR_Z_TOLERANCE);

    let walls = room.geometry.line_segments_in_range(&who, 5.0).unwrap();
    assert!(!walls.is_empty());
    assert!(walls.iter().all(|w| w.dist_to(who.xy()) <= 5.0 + 1e-9));
    // The hole's near side and the room's west wall are both 2 m away and in plain sight.
    assert!(sees_part_of(&walls, ((4., 4.), (4., 6.))));
    assert!(sees_part_of(&walls, ((0., 0.), (0., 10.))));
    // The hole's far side is 4 m away and stands behind its near side.
    assert!(!sees_part_of(&walls, ((6., 4.), (6., 6.))));
}

#[test]
fn no_geometry_between_matches_flat_view() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    let geo = &room.geometry;
    let left = near_z(geo, 2., 5., 0.0, NEAR_Z_TOLERANCE);
    let right = near_z(geo, 8., 5., 0.0, NEAR_Z_TOLERANCE);
    let below = near_z(geo, 2., 2., 0.0, NEAR_Z_TOLERANCE);
    // Straight line 2,5 -> 8,5 runs through the central hole: blocked.
    assert!(
        !geo.no_geometry_along(&left, right.xy() - left.xy())
            .unwrap()
    );
    // 2,5 -> 2,2 stays clear of the hole: visible.
    assert!(
        geo.no_geometry_along(&left, below.xy() - left.xy())
            .unwrap()
    );
}

#[test]
fn a_step_is_judged_by_the_way_there_not_by_where_it_lands() {
    let room = rectangle_with_hole((0., 0.), (10., 10.), (4., 4.), (6., 6.));
    let who = near_z(&room.geometry, 2., 5., 0.0, NEAR_Z_TOLERANCE);
    let is_free = |x, y| {
        let step = Point::new(x, y) - who.xy();
        room.geometry.no_geometry_along(&who, step).unwrap()
    };
    assert!(is_free(1., 1.));
    assert!(!is_free(5., 5.)); // inside the central hole
    assert!(!is_free(20., 20.)); // outside geometry
    assert!(!is_free(8., 5.)); // free again, but only reachable around the hole

    // The last one is where the two questions part ways: it lands on walkable ground, and there is
    // still no straight step to it.
    let beyond_hole = Point3 {
        x: 8.,
        y: 5.,
        z: 0.,
    };
    assert!(room.geometry.is_valid_location(beyond_hole).unwrap());
}

// -- visibility --

#[test]
fn the_floor_above_is_not_in_sight_though_nothing_stands_between() {
    let floors = stacked_floors((0., 0.), (10., 10.), 3.0);
    let geo = &floors.geometry;
    let below = near_z(geo, 2., 5., 0.0, NEAR_Z_TOLERANCE);
    let beside = near_z(geo, 8., 5., 0.0, NEAR_Z_TOLERANCE);
    let above = near_z(geo, 8., 5., 3.0, NEAR_Z_TOLERANCE);
    // The two floors are joined only outside their footprint, so the chord crosses no seam and
    // meets no wall either way. What separates them is which sheet each end is on, and nothing
    // else.
    assert!(geo.no_geometry_between(&below, &beside).unwrap());
    assert!(!geo.no_geometry_between(&below, &above).unwrap());
}

#[test]
fn crossing_a_seam_onto_the_surface_does_not_block() {
    let geo = switchback_stair().geometry;
    let who = near_z(&geo, 12.0, 2.0, 1.5, 0.5);
    assert!(geo.no_geometry_along(&who, Vector::new(4., 0.)).unwrap());
    // And someone standing where that walk comes out is in sight, even though the query started in
    // a different region than the one they are in.
    let beyond = near_z(&geo, 16.0, 2.0, 3.0, 0.5);
    assert_ne!(who.region(), beyond.region());
    assert!(geo.no_geometry_between(&who, &beyond).unwrap());
}

#[test]
fn leaving_the_surface_over_a_seam_blocks_the_view() {
    let geo = u_stair().geometry;
    // On the first flight, two metres short of the landing at x = 13.
    let who = near_z(&geo, 11.0, 7.5, 0.9, 0.5);
    let is_free = |x| geo.no_geometry_along(&who, Vector::new(x, 0.)).unwrap();

    // Back down the flight: same region, no seam, and nothing in the way.
    assert!(is_free(-2.0));
    // On over the seam and onto the landing: still on the surface.
    assert!(is_free(2.5));
    // On over the landing and off its far edge at x = 14. The chord crosses the seam onto the
    // landing, so the walk decides -- and it runs off the end, although in plan the ground floor
    // lies below and the upper floor above where it comes out.
    assert!(!is_free(4.0));
}

#[test]
fn a_seam_brings_the_next_regions_walls_into_the_answer() {
    let geo = switchback_stair().geometry;
    // On the flight, a little short of x = 14 where it meets the landing and the region changes.
    // The wall along y = 0 runs straight on past that boundary, where it is the next region's --
    // and an answer that stopped at the boundary would leave the agent with half the wall he is
    // walking along.
    let who = near_z(&geo, 11.5, 1.0, 1.5, 0.5);
    let walls = geo.line_segments_in_range(&who, 4.0).unwrap();
    let reaches_across = walls
        .iter()
        .any(|w| w.p1.y == 0.0 && w.p2.y == 0.0 && w.p1.x.max(w.p2.x) > 14.0);
    assert!(reaches_across, "the answer stopped at the region boundary");
}

#[test]
fn a_wall_bordering_two_regions_is_delivered_once() {
    let geo = switchback_stair().geometry;
    // The wall along y = 8 runs across landing and upper floor, and the agent stands where both are
    // in sight. Nothing may be answered twice, however many ways lead to it.
    let who = near_z(&geo, 13.0, 7.0, 3.0, 0.5);
    let delivered = geo.line_segments_in_range(&who, 100.0).unwrap();
    for (i, wall) in delivered.iter().enumerate() {
        assert!(!delivered[i + 1..].contains(wall), "{wall} came back twice");
    }
}

#[test]
fn a_wall_of_the_storey_above_is_not_in_the_answer() {
    let geo = switchback_stair().geometry;
    // The far side at y = 8 carries two walls, one above the other: the ground floor's, which ends
    // at x = 10, and the upper floor's, which runs on to the landing at x = 18. In plan they fall
    // on the same line, so what tells them apart is how many answers come back from it -- the one
    // the agent stands under, and not the one three metres over his head.
    let who = near_z(&geo, 5.0, 6.0, 0.0, 0.5);
    let walls = geo.line_segments_in_range(&who, 2.2).unwrap();
    // its own wall, 2 m away
    assert!(sees_part_of(&walls, ((0., 8.), (10., 8.))));
    // and not the upper floor's wall as well
    assert_eq!(pieces_along(&walls, 8.0), 1);
}

#[test]
fn the_flight_above_is_not_a_wall() {
    let geo = stair_turning_on_a_landing().geometry;
    // Standing at the foot of the first flight, with the stairwell beside him: its near wall at
    // y = 2 is his own flight's, its far wall at y = 3 belongs to the flight above and stands 3 m
    // up. The radius takes in the whole stair, so the query looks on through the seam at x = 6 onto
    // the landing. The flight above lies behind a second seam on that same line x = 6, and no
    // straight sight line through the first seam comes back through the second.
    let who = near_z(&geo, 1.0, 1.0, 0.5, 0.2);
    let walls = geo.line_segments_in_range(&who, 10.0).unwrap();
    // his own flight's wall, right beside him
    assert!(pieces_along(&walls, 2.0) > 0);
    // the landing's wall, seen through the seam at x = 6
    assert!(sees_part_of(&walls, ((6., 0.), (8., 0.))));
    // repelled by a wall belonging to the flight above
    assert_eq!(pieces_along(&walls, 3.0), 0);
}

#[test]
fn a_wall_rising_from_the_agents_level_stays_in_the_answer() {
    let geo = switchback_stair().geometry;
    // The wall along y = 0 runs from the ground floor up the flight to the landing, so it starts at
    // the agent's feet and ends 3 m up. Nothing may drop it: how far a wall reaches up is not in
    // the surface, and it is right there next to him.
    let who = near_z(&geo, 5.0, 1.0, 0.0, 0.5);
    let walls = geo.line_segments_in_range(&who, 2.2).unwrap();
    assert!(sees_part_of(&walls, ((0., 0.), (18., 0.))));
}

#[test]
fn a_wall_of_the_storey_below_is_not_in_the_answer() {
    let geo = switchback_stair().geometry;
    // Upstairs, over the ground floor. Its east wall (10,4)-(10,8) stands three metres below and
    // comes within reach over the seam -- and it is what the upper floor's own floor rests on, so
    // it cannot reach up here.
    let who = near_z(&geo, 10.5, 6.0, 3.0, 0.5);
    let walls = geo.line_segments_in_range(&who, 4.0).unwrap();
    // its own storey's wall
    assert!(sees_part_of(&walls, ((0., 4.), (14., 4.))));
    // the ground floor's wall, three metres below
    assert!(!sees_part_of(&walls, ((10., 4.), (10., 8.))));
    // The ground floor's far wall lies on y = 8 just as this storey's own does.
    assert_eq!(pieces_along(&walls, 8.0), 1);
}

#[test]
fn a_wall_of_the_flight_below_is_not_in_the_answer_either() {
    let geo = stair_turning_on_a_landing().geometry;
    // At the top of the second flight, six metres up. The floor at the foot of the first flight
    // lies two metres away in plan, its end wall on the same line x = -1 as the top floor's. The
    // radius takes in the whole stair, so the query looks on through the seam at x = 6 onto the
    // landing -- but the way down from there turns back through a second seam on that same line
    // x = 6, and no straight sight line passes both.
    let who = near_z(&geo, 0.5, 4.0, 5.75, 0.5);
    let walls = geo.line_segments_in_range(&who, 10.0).unwrap();
    // the wall right in front of him
    assert!(sees_part_of(&walls, ((-1., 3.), (-1., 5.))));
    // the landing's wall, seen through the seam at x = 6
    assert!(sees_part_of(&walls, ((6., 5.), (8., 5.))));
    // the foot of the flight below
    assert!(!sees_part_of(&walls, ((-1., 0.), (-1., 2.))));
}

// -- clip_to_region --

fn area(lower_left: Xy, upper_right: Xy) -> Polygon {
    Polygon::new(&rectangle_points(lower_left, upper_right)).unwrap()
}

#[test]
fn completely_inside_surface() {
    let room = rectangle((0., 0.), (10., 10.));
    let pieces = room
        .geometry
        .clip_to_region(&area((2., 2.), (4., 4.)), room.room_id)
        .unwrap();
    assert_eq!(pieces.len(), 1);
    assert_eq!(pieces[0].region_id, room.room_id);
    let winding = ring_orientation(&pieces[0].polygon);
    assert_eq!(winding, Orientation::Counterclockwise);
    assert_near(total_area(&pieces), 4.0);
}

#[test]
fn trimmed_at_surface_border() {
    let room = rectangle((0., 0.), (10., 10.));
    let pieces = room
        .geometry
        .clip_to_region(&area((8., 2.), (12., 4.)), room.room_id);
    assert_near(total_area(&pieces.unwrap()), 2.0 * 2.0);
}

#[test]
fn clipped_at_seam() {
    // Seam between room_1 and the connector at x = 10.
    let rooms = two_rooms();
    let pieces = rooms
        .geometry
        .clip_to_region(&area((9., 2.), (12., 4.)), rooms.room_1);
    assert_near(total_area(&pieces.unwrap()), 1.0 * 2.0);
}

#[test]
fn concave_creates_several_pieces() {
    // A U open at the top. The area runs across both arms and the gap between them.
    let u = ring(&[
        (0., 0.),
        (9., 0.),
        (9., 9.),
        (6., 9.),
        (6., 3.),
        (3., 3.),
        (3., 9.),
        (0., 9.),
    ]);
    let room = from_polygon(u, Vec::new());
    let pieces = room
        .geometry
        .clip_to_region(&area((0., 6.), (9., 8.)), room.room_id)
        .unwrap();
    assert_eq!(pieces.len(), 2);
    assert_near(total_area(&pieces), 2.0 * (3.0 * 2.0));
}

#[test]
fn rejected_outside_boundary() {
    let room = rectangle((0., 0.), (10., 10.));
    let result = room
        .geometry
        .clip_to_region(&area((12., 2.), (14., 4.)), room.room_id);
    assert!(result.unwrap_err().is_simulation_error());
}

/// CGAL crashes on the former, and the latter need not terminate.
#[test]
fn looking_for_walls_rejects_what_is_not_finite() {
    let geometry = rectangle((0., 0.), (10., 10.)).geometry;
    let who = geometry
        .get_location(Point::new(5.0, 5.0), RegionId(0))
        .unwrap();
    for bad in [f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        let walls = geometry.line_segments_in_range(&who, bad);
        assert!(matches!(walls, Err(Error::InvalidValue(_))), "{bad}");
        for way in [Vector::new(bad, 0.0), Vector::new(0.0, bad)] {
            let is_clear = geometry.no_geometry_along(&who, way);
            assert!(matches!(is_clear, Err(Error::InvalidValue(_))), "{way:?}");
        }
    }
    assert_eq!(
        geometry
            .line_segments_in_range(&who, f64::INFINITY)
            .unwrap_err()
            .to_string(),
        "The distance to look for walls must be finite, got inf."
    );
}

#[test]
fn looking_for_walls_accepts_huge_values() {
    let geometry = rectangle((0., 0.), (10., 10.)).geometry;
    let who = geometry
        .get_location(Point::new(5.0, 5.0), RegionId(0))
        .unwrap();
    assert!(
        !geometry
            .no_geometry_along(&who, Vector::new(1e9, 1e9))
            .unwrap()
    );
    assert_eq!(geometry.line_segments_in_range(&who, 1e6).unwrap().len(), 4);
}

/// The C++ version sorts NaN here and loses a cell of the grid, which opens the wall for 4 m.
#[test]
fn long_walls_on_a_grid_line_have_no_gap() {
    let geometry = rectangle((0., 0.), (40., 520.)).geometry;
    for step in 1..1040 {
        let y = f64::from(step) / 2.0;
        let who = geometry
            .get_location(Point::new(1.0, y), RegionId(0))
            .unwrap();
        let way = Vector::new(-2.0, 0.0);
        assert!(!geometry.no_geometry_along(&who, way).unwrap(), "{y}");
    }
}
