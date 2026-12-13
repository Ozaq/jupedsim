// SPDX-License-Identifier: LGPL-3.0-or-later
use std::sync::Arc;

use cgal_glue::Surface;
use simulator::{
    geometry::{
        Geometry, Location, NEAR_Z_TOLERANCE,
        boundary_index::{BoundaryIndex, NaiveBoundaryIndex, PortalBoundaryIndex},
        split_into_regions,
    },
    kernel::{Point, distance},
    line_segment::LineSegment,
};

use crate::{
    geometry_fixtures::{Xy, edge},
    mesh_fixtures::{
        corridor_with_door_recesses, flat_rectangle, stacked_floors, switchback_stair,
        two_levels_with_stair,
    },
};

/// An index and the geometry it was built from, so that a test can ask it where to query from.
struct Sut<Index> {
    geo: Arc<Geometry>,
    index: Index,
}

impl<Index: BoundaryIndex> Sut<Index> {
    #[track_caller]
    fn query(&self, x: f64, y: f64, z: f64, radius: f64) -> (Location, Vec<LineSegment>) {
        let loc = self
            .geo
            .get_location_near_z(Point::new(x, y), z, NEAR_Z_TOLERANCE)
            .unwrap()
            .expect("no surface there");
        let seen = self.index.query(&loc, radius).unwrap();
        (loc, seen)
    }
}

fn naive_index() -> Sut<NaiveBoundaryIndex> {
    let geo = Geometry::new(switchback_stair(false)).unwrap();
    let split = split_into_regions(geo.mesh());
    let index = NaiveBoundaryIndex::new(geo.mesh(), &split).unwrap();
    Sut { geo, index }
}

#[test]
fn can_construct() {
    naive_index();
}

#[test]
fn neighboors1() {
    let sut = naive_index();
    // Ensure we get everything.
    assert_eq!(sut.query(2., 2., 0., 100.).1.len(), 7);
    assert_eq!(sut.query(16., 6., 3., 100.).1.len(), 7);
}

#[test]
fn neighboors2() {
    let sut = naive_index();
    // Ensure we get everything.
    assert_eq!(sut.query(2., 2., 0., 100.).1.len(), 7);
    assert_eq!(sut.query(16., 6., 3., 100.).1.len(), 7);
}

//==================================================================================================
// Portal visibility
//==================================================================================================

/// The expected coordinates below are the fixtures' own, so the answers should land on them
/// exactly; this only leaves room for the arithmetic of the clipping.
const TOLERANCE: f64 = 1e-7;

/// A piece is the same piece of geometry whichever way round it was stored.
fn same_piece(a: LineSegment, b: LineSegment) -> bool {
    let same_point = |p, q| distance(p, q) <= TOLERANCE;
    (same_point(a.p1, b.p1) && same_point(a.p2, b.p2))
        || (same_point(a.p1, b.p2) && same_point(a.p2, b.p1))
}

fn portal_index(surface: Surface) -> Sut<PortalBoundaryIndex> {
    let geo = Geometry::new(surface).unwrap();
    let index = PortalBoundaryIndex::new(geo.mesh(), geo.region_split()).unwrap();
    Sut { geo, index }
}

impl Sut<PortalBoundaryIndex> {
    /// Asks the index and checks what has to hold of any answer, whatever the geometry it came
    /// from.
    #[track_caller]
    fn ask(&self, x: f64, y: f64, z: f64, radius: f64) -> Vec<LineSegment> {
        let (loc, seen) = self.query(x, y, z, radius);
        for (i, &piece) in seen.iter().enumerate() {
            let is_repeated = seen[i + 1..].iter().any(|&other| same_piece(other, piece));
            assert!(!is_repeated, "piece reported twice: {piece}");
            // ... and nothing reaches past the radius.
            assert!(distance(loc.xy(), piece.p1) <= radius + TOLERANCE);
            assert!(distance(loc.xy(), piece.p2) <= radius + TOLERANCE);
        }
        seen
    }
}

/// Asserts the piece between `from` and `to` is among the answer.
#[track_caller]
fn assert_seen(seen: &[LineSegment], from: Xy, to: Xy) {
    let piece = edge(from, to);
    let is_seen = seen.iter().any(|&other| same_piece(other, piece));
    assert!(is_seen, "missing {piece}, answered: {seen:#?}");
}

/// Asserts the answer is exactly the pieces between the given pairs of points.
#[track_caller]
fn assert_pieces(seen: &[LineSegment], expected: &[(Xy, Xy)]) {
    for &(from, to) in expected {
        assert_seen(seen, from, to);
    }
    assert_eq!(seen.len(), expected.len(), "answered: {seen:#?}");
}

#[test]
fn every_wall_of_a_convex_room_is_seen_whole() {
    // The 10x10 rectangle, with a mid vertex splitting the two sides the profile was swept along:
    // six border segments, and from the middle of a convex room nothing hides anything, so each
    // wall comes back as itself.
    let seen = portal_index(flat_rectangle()).ask(5., 5., 0., 100.0);
    assert_pieces(
        &seen,
        &[
            ((0., 0.), (5., 0.)),
            ((5., 0.), (10., 0.)),
            ((0., 10.), (5., 10.)),
            ((5., 10.), (10., 10.)),
            ((0., 0.), (0., 10.)),
            ((10., 0.), (10., 10.)),
        ],
    );
}

#[test]
fn the_radius_cuts_back_what_is_seen_and_drops_what_it_does_not_reach() {
    // From (2, 5) the near side is 2 m away and every other wall 5 m or more, so a radius of 3
    // leaves one wall -- and of that only the piece inside the disc, y = 5 +/- sqrt(3^2 - 2^2).
    let seen = portal_index(flat_rectangle()).ask(2., 5., 0., 3.0);
    let half = 5.0_f64.sqrt();
    assert_pieces(&seen, &[((0., 5. - half), (0., 5. + half))]);
}

#[test]
fn a_door_recess_is_hidden_from_down_the_corridor() {
    // The recesses are 1 m wide and 0.3 m deep, so from far down the corridor the sight cone
    // through a mouth has swung past the recess long before it is 0.3 m deep: from (1, 1) the cone
    // through the mouth at x in [41, 42] covers x in [53, 54.3] at y = 2.3. Every back wall, and
    // every jamb on the near side of a mouth, is out of sight.
    //
    // What the cone does still catch is the bottom of the far jamb. The line from (1, 1) past the
    // near corner of a mouth at x = n - 1 climbs at 1/(n - 2) and so meets the jamb at x = n at
    // y = 1 + (n - 1)/(n - 2) -- a couple of centimetres of it for the far recesses, a quarter of a
    // metre for the nearest.
    //
    // The rest is the corridor's own outline: the near wall, the two ends, and the far wall in the
    // eight pieces the mouths cut it into, each seen whole.
    let seen = portal_index(corridor_with_door_recesses()).ask(1., 1., 0., 100.0);

    let mut expected = vec![
        ((0., 0.), (45., 0.)),
        ((45., 0.), (45., 2.)),
        ((0., 0.), (0., 2.)),
        ((42., 2.), (45., 2.)),
        ((36., 2.), (41., 2.)),
        ((30., 2.), (35., 2.)),
        ((24., 2.), (29., 2.)),
        ((18., 2.), (23., 2.)),
        ((12., 2.), (17., 2.)),
        ((6., 2.), (11., 2.)),
        ((0., 2.), (5., 2.)),
    ];
    // The recess mouths, as the fixture lays them out: [n - 1, n] for each of these.
    for n in [42., 36., 30., 24., 18., 12., 6.] {
        expected.push(((n, 2.), (n, 1. + (n - 1.) / (n - 2.))));
    }
    assert_pieces(&seen, &expected);
}

#[test]
fn a_door_recess_is_whole_from_in_front_of_it() {
    // Standing in the middle of the mouth, both corners are passed: the line from (41.5, 1) to
    // either end of the back wall crosses y = 2 at 41.5 -/+ 0.5/1.3, inside the mouth.
    let seen = portal_index(corridor_with_door_recesses()).ask(41.5, 1., 0., 3.0);
    assert_seen(&seen, (41., 2.3), (42., 2.3));
}

#[test]
fn a_door_recess_is_cut_back_by_the_corner_it_is_seen_past() {
    // From (40, 1) the near corner (41, 2) is in the way: the line past it reaches y = 2.3 at
    // x = 40 + 1.3 = 41.3, so the left third of the back wall is hidden and the rest is not. The
    // far corner cuts nothing -- past (42, 2) that line is already at x = 42.6.
    let seen = portal_index(corridor_with_door_recesses()).ask(40., 1., 0., 5.0);
    assert_seen(&seen, (41.3, 2.3), (42., 2.3));
}

#[test]
fn a_folded_level_is_not_seen_through_its_own_seam() {
    // The lower level runs x in [0, 15] and the upper folds back over x in [5, 15], so their seam
    // stands at x = 15 -- at the far end of both. A sight line reaching it is travelling away from
    // the level it crosses into and leaves that level's footprint at once. Each level therefore
    // sees its own walls whole and nothing else, however generous the radius.
    let sut = portal_index(two_levels_with_stair());

    let from_below = sut.ask(2., 2., 0., 100.0);
    assert_pieces(
        &from_below,
        &[
            ((0., 0.), (10., 0.)),
            ((10., 0.), (15., 0.)),
            ((0., 4.), (10., 4.)),
            ((10., 4.), (15., 4.)),
            ((0., 0.), (0., 4.)),
        ],
    );

    let from_above = sut.ask(12., 2., 3., 100.0);
    assert_pieces(
        &from_above,
        &[
            ((5., 0.), (15., 0.)),
            ((5., 4.), (15., 4.)),
            ((5., 0.), (5., 4.)),
        ],
    );
}

#[test]
fn no_wall_of_the_floor_overhead_is_seen_from_under_it() {
    // (5, 6) is on the ground floor with the upper floor 3 m above it. Reaching the upper floor
    // means crossing the seam at x = 14, y in [4, 8], and every line from (5, 6) towards it runs
    // into the ground floor's own wall at x = 10 first. What is seen is the ground floor, the
    // flight and -- through the opening the flight leaves at x = 10, y in [0, 4] -- the near part
    // of the landing. The line grazing the corner (10, 4) reaches x = 18 at y = 6 - 2 * 13/5 = 0.8,
    // so of the landing's end wall only the bottom 0.8 m is visible. Nothing of the upper floor's
    // walls at y = 4 and y = 8 shows up: no piece reaches past x = 10 on either line.
    let seen = portal_index(switchback_stair(false)).ask(5., 6., 0., 100.0);
    assert_pieces(
        &seen,
        &[
            ((0., 0.), (10., 0.)),
            ((0., 0.), (0., 4.)),
            ((10., 4.), (10., 8.)),
            ((0., 8.), (10., 8.)),
            ((0., 4.), (0., 8.)),
            ((10., 0.), (14., 0.)),
            ((14., 0.), (18., 0.)),
            ((18., 0.), (18., 0.8)),
        ],
    );
}

#[test]
fn walls_beyond_a_seam_are_seen_through_it() {
    // The other side of the same seam. From (16, 6) on the landing the upper floor lies straight
    // ahead through the seam at x = 14, y in [4, 8], and the sight lines crossing it sweep the
    // whole of the upper floor's three walls: the line to its far corner (0, 8) passes the seam at
    // y = 6 + 2/8 and the one to (14, 8) at the seam's own end. Down the other way, past the seam
    // rather than through it, the flight's wall at y = 0 is seen whole too. What the ground floor
    // has at y = 8 and x = 10 stays out of the answer: it is behind the fold, and no piece of the
    // y = 8 line stops at x = 10.
    let seen = portal_index(switchback_stair(false)).ask(16., 6., 3., 100.0);
    assert_pieces(
        &seen,
        &[
            ((14., 8.), (18., 8.)),
            ((18., 4.), (18., 8.)),
            ((18., 0.), (18., 4.)),
            ((14., 0.), (18., 0.)),
            ((10., 0.), (14., 0.)),
            ((0., 4.), (14., 4.)),
            ((0., 8.), (14., 8.)),
            ((0., 4.), (0., 8.)),
        ],
    );
}

#[test]
fn a_radius_that_stops_short_of_the_seam_shows_nothing_beyond_it() {
    // Same spot, 2.5 m of reach. The seam is 2 m away but everything past it is 2*sqrt(2) m off, so
    // only the two walls of the landing corner are left, each cut to its chord.
    let seen = portal_index(switchback_stair(false)).ask(16., 6., 3., 2.5);
    assert_pieces(&seen, &[((14.5, 8.), (17.5, 8.)), ((18., 4.5), (18., 7.5))]);
}

#[test]
fn standing_on_a_seam_still_answers() {
    // (14, 6) is exactly on the seam, so the seam sits at zero distance along every ray. Which of
    // the two regions the location lands in is up to the lookup, and a ray is only ever taken to
    // have crossed a seam it reaches after leaving the agent -- so what comes back depends on that.
    // It still has to be an answer: real pieces, and nothing beyond the radius.
    let seen = portal_index(switchback_stair(false)).ask(14., 6., 3., 3.0);
    assert!(
        !seen.is_empty(),
        "nothing at all was reported from the seam"
    );
}

#[test]
fn a_floor_with_nothing_leading_to_it_never_shows_up() {
    // Two 10x10 floors over the same footprint and no way between them: the second one has the same
    // four walls in plan as the first, and no seam ever opens a window into its region. The answer
    // is exactly the ground floor's four walls, seen whole. (The two floors are indistinguishable
    // in plan, so a leak of the upper floor could only ever surface as extra or differing pieces --
    // which the exact comparison rules out.)
    let sut = portal_index(stacked_floors((0., 0.), (10., 10.), 3.0));
    let seen = sut.ask(5., 5., 0., 100.0);
    assert_pieces(
        &seen,
        &[
            ((0., 0.), (10., 0.)),
            ((10., 0.), (10., 10.)),
            ((0., 10.), (10., 10.)),
            ((0., 0.), (0., 10.)),
        ],
    );
}
