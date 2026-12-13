// SPDX-License-Identifier: LGPL-3.0-or-later
use cgal_glue::Surface;
use simulator::{
    geometry::{RegionSplit, split_into_regions},
    kernel::Point,
    predicates::{Orientation, orientation},
    surface_mesh::{FaceId, SurfaceMesh},
};

use crate::mesh_fixtures::{self as fixtures, surface};

/// Flat floor (y in [0,10], z=0) joined at the seam y=10 to a ramp that folds *back* over the floor
/// (y in [5,10], z rising to `height`). Its (x,y)-footprint overlaps the floor -> not single-valued
/// -> floor and ramp must split.
fn ramp_back_over_floor(height: f64) -> Surface {
    let vertices = [
        (0., 0., 0.),
        (10., 0., 0.),
        (10., 10., 0.),    // seam
        (0., 10., 0.),     // seam
        (10., 5., height), // ramp top, back over the floor
        (0., 5., height),
    ];
    surface(&vertices, &[[0, 1, 2], [0, 2, 3], [3, 2, 4], [3, 4, 5]])
}

/// Two stacked floors joined by a ramp, all edge-welded (shared vertices form shared edges at every
/// seam). Lower floor y in [0,5] z=0; ramp y in [5,10] rising z 0->5; upper floor y in [0,10] at
/// z=5, folding back over the lower floor + ramp.
/// lower+ramp is single-valued and MUST merge; only the overlapping upper floor forces a second
/// region. Expected: 2 regions, {lower, ramp} | {upper}.
fn stacked_floors_via_ramp() -> Surface {
    let vertices = [
        (0., 0., 0.),
        (10., 0., 0.),
        (10., 5., 0.),  // seam lower<->ramp
        (0., 5., 0.),   // seam lower<->ramp
        (10., 10., 5.), // seam ramp<->upper
        (0., 10., 5.),  // seam ramp<->upper
        (10., 0., 5.),  // upper, back over the lower floor
        (0., 0., 5.),
    ];
    let faces = [
        [0, 1, 2], // lower
        [0, 2, 3],
        [3, 2, 4], // ramp (welded to lower along 2-3)
        [3, 4, 5],
        [5, 4, 6], // upper (welded to ramp along 4-5)
        [5, 6, 7],
    ];
    surface(&vertices, &faces)
}

/// Flat ring around a stairwell hole, plus a flight welded to one hole edge and rising through the
/// hole footprint: the flight's remaining border edges coincide in (x, y) with the ring's other
/// hole walls WITHOUT sharing those mesh edges -- the essence of
/// examples/geometry/multi_level_u_stair.obj.
fn ring_with_flight_in_the_stairwell() -> Surface {
    let vertices = [
        (0., 0., 0.),
        (12., 0., 0.),
        (12., 12., 0.),
        (0., 12., 0.),
        (4., 4., 0.),
        (8., 4., 0.),
        (8., 8., 0.),
        (4., 8., 0.),
        (4., 8., 2.),
        (8., 8., 2.),
    ];
    let faces = [
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
        [4, 5, 9], // flight, welded to the ring along 4-5 only
        [4, 9, 8],
    ];
    surface(&vertices, &faces)
}

/// A floor, a ramp up, an upper floor -- all welded -- and a wing whose single vertex (8, 2, 1)
/// projects onto the interior of the floor's border edge y=2: exactly one isolated (x, y)
/// coincidence between distinct surface points, shared with nothing.
fn wing_tip_over_a_floor_edge() -> Surface {
    let vertices = [
        (0., 0., 0.),
        (10., 0., 0.),
        (10., 2., 0.),
        (0., 2., 0.),
        (12., 0., 1.),
        (12., 2., 1.),
        (12., 3., 1.),
        (12., 4., 1.),
        (20., 0., 1.),
        (20., 4., 1.),
        (8., 2., 1.),
    ];
    let faces = [
        [0, 1, 2], // floor
        [0, 2, 3],
        [1, 4, 5], // ramp, welded to the floor along x=10
        [1, 5, 2],
        [4, 8, 5], // upper floor, welded to the ramp along x=12
        [5, 8, 6],
        [6, 8, 9],
        [6, 9, 7],
        [10, 6, 7], // the wing, welded to the upper floor along 6-7
    ];
    surface(&vertices, &faces)
}

fn split(surface: &Surface) -> (SurfaceMesh, RegionSplit) {
    let mesh = SurfaceMesh::new(surface).unwrap();
    let split = split_into_regions(&mesh);
    (mesh, split)
}

/// The vertices two faces may have in common in (x, y), as far as `expect_valid_split` has to tell.
#[derive(Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Contact {
    None,
    Point,
    Segment,
    Area,
}

/// How two triangles, both counterclockwise and not degenerate, touch. Exact: it only takes
/// orientations and comparisons of input coordinates.
fn contact(a: [Point; 3], b: [Point; 3]) -> Contact {
    for (one, other) in [(a, b), (b, a)] {
        for i in 0..3 {
            let (p, q) = (one[i], one[(i + 1) % 3]);
            let sides = other.map(|r| orientation(p, q, r));
            if sides.contains(&Orientation::Counterclockwise) {
                continue;
            }
            // The line through p and q separates the triangles: what they share lies on the edge pq
            // and is the overlap of two intervals on that line.
            let on_line: Vec<Point> = std::iter::zip(other, sides)
                .filter(|(_, side)| *side == Orientation::Collinear)
                .map(|(r, _)| r)
                .collect();
            let (Some(&r), Some(&s)) = (on_line.first(), on_line.last()) else {
                return Contact::None;
            };
            let sorted = |p: Point, q: Point| if p <= q { (p, q) } else { (q, p) };
            let ((p, q), (r, s)) = (sorted(p, q), sorted(r, s));
            let low = if p >= r { p } else { r };
            let high = if q <= s { q } else { s };
            return match low.partial_cmp(&high).unwrap() {
                std::cmp::Ordering::Less => Contact::Segment,
                std::cmp::Ordering::Equal => Contact::Point,
                std::cmp::Ordering::Greater => Contact::None,
            };
        }
    }
    // No edge separates them.
    Contact::Area
}

/// Independent oracle for the invariant `split_into_regions()` promises: within one region, a face
/// pair's projected intersection may not exceed the dimension of the mesh element the two faces
/// share -- a segment only across the shared edge, a point only at a shared vertex.
#[track_caller]
fn assert_valid_split(mesh: &SurfaceMesh, split: &RegionSplit) {
    let corners = |f: FaceId| mesh.face_vertices(f).map(|v| mesh.point_xy(v));
    for f in mesh.faces() {
        for g in mesh.faces().skip(f.index() + 1) {
            if split.region[f.index()] != split.region[g.index()] {
                continue;
            }
            let shared = mesh
                .face_vertices(f)
                .iter()
                .filter(|v| mesh.face_vertices(g).contains(v))
                .count();
            let allowed = match shared {
                0 => Contact::None,
                1 => Contact::Point,
                _ => Contact::Segment,
            };
            assert!(
                contact(corners(f), corners(g)) <= allowed,
                "faces {f:?} and {g:?} of region {} coincide beyond their shared mesh elements",
                split.region[f.index()]
            );
        }
    }
}

/// Asserts that the first `n` faces are one region and the others another one.
#[track_caller]
fn assert_two_regions(split: &RegionSplit, n: usize) {
    assert_eq!(split.count, 2);
    let (first, second) = split.region.split_at(n);
    assert!(first.iter().all(|region| *region == first[0]));
    assert!(second.iter().all(|region| *region == second[0]));
    assert_ne!(first[0], second[0]);
}

#[test]
fn the_oracle_tells_contacts_apart() {
    let triangle =
        |x: f64, y: f64| [(x, y), (x + 1., y), (x, y + 1.)].map(|(x, y)| Point::new(x, y));
    let contact_at = |x, y| contact(triangle(0., 0.), triangle(x, y));
    assert_eq!(contact_at(0., 0.), Contact::Area);
    assert_eq!(contact_at(0.25, 0.25), Contact::Area);
    assert_eq!(contact_at(1., 0.), Contact::Point);
    assert_eq!(contact_at(0.5, 0.5), Contact::Point);
    assert_eq!(contact_at(2., 0.), Contact::None);
    assert_eq!(contact_at(1., 1.), Contact::None);
    let below = [(0., 0.), (0., -1.), (2., 0.)].map(|(x, y)| Point::new(x, y));
    assert_eq!(contact(triangle(0., 0.), below), Contact::Segment);
    assert_eq!(contact(below, triangle(2., 0.)), Contact::Point);
}

#[test]
fn a_flight_coinciding_with_the_stairwell_walls_splits_off() {
    // No positive-area overlap anywhere: the flight fills the hole's footprint. What forces the
    // split is boundary coincidence alone -- the flight's side and top edges lie exactly over the
    // ring's hole walls without sharing those mesh edges.
    let (mesh, split) = split(&ring_with_flight_in_the_stairwell());
    assert_eq!(mesh.face_count(), 10);
    // Faces 0..7 are the ring, 8..9 the flight.
    assert_two_regions(&split, 8);
    assert_valid_split(&mesh, &split);
}

#[test]
fn a_foreign_point_contact_splits() {
    // The wing touches the floor's border edge in exactly one (x, y) point, one metre up and welded
    // to nothing there. Distinct surface points may not share a projection, so the wing cannot stay
    // in the floor's region. The wing IS coplanar with and welded to the upper floor, so it rides
    // in that region -- the cut falls at the floor/upper seam.
    let (mesh, split) = split(&wing_tip_over_a_floor_edge());
    assert_eq!(mesh.face_count(), 9);
    // Faces 0..3 are floor+ramp, 4..8 upper floor + wing.
    assert_two_regions(&split, 4);
    assert_valid_split(&mesh, &split);
}

#[test]
fn epsilon_perturbed_floor_stays_one_region() {
    // A "flat" floor as a remesher leaves it: vertices jittered a few 1e-5 out of plane. The split
    // must not fragment it -- one region, exactly like a mathematically flat one.
    let vertices: Vec<_> = (0..11)
        .flat_map(|j| {
            (0..11).map(move |i| {
                let z = f64::from((7 * i + 13 * j) % 5) * 2e-5;
                (f64::from(i), f64::from(j), z)
            })
        })
        .collect();
    let faces: Vec<_> = (0..10)
        .flat_map(|j| (0..10).map(move |i| 11 * j + i))
        .flat_map(|v| [[v, v + 1, v + 12], [v, v + 12, v + 11]])
        .collect();
    let (mesh, split) = split(&surface(&vertices, &faces));
    assert_eq!(split.count, 1);
    assert_valid_split(&mesh, &split);
}

#[test]
fn micro_fold_within_tolerance_still_splits() {
    // ramp_back_over_floor squeezed into a 5e-5 slab: the fold-back sheet sits within any
    // reasonable planarity tolerance of the floor, yet overlaps it in (x, y). The split must still
    // separate the sheets -- tolerance may cost performance, never correctness.
    let (mesh, split) = split(&ramp_back_over_floor(5e-5));
    // Faces 0..1 are the floor, 2..3 the fold-back sheet.
    assert_two_regions(&split, 2);
    assert_valid_split(&mesh, &split);
}

#[test]
fn every_fixture_splits_validly() {
    for surface in [
        fixtures::flat_square(),
        fixtures::floor_with_ramp(),
        ramp_back_over_floor(5.0),
        stacked_floors_via_ramp(),
        ring_with_flight_in_the_stairwell(),
        wing_tip_over_a_floor_edge(),
        fixtures::flat_rectangle(),
        fixtures::two_levels_with_stair(),
        fixtures::two_levels_with_wide_seam(4),
        fixtures::stacked_floors((0., 0.), (10., 10.), 3.0),
        fixtures::switchback_stair(false),
        fixtures::switchback_stair(true),
        fixtures::straight_stair_to_a_landing(),
        fixtures::stair_turning_on_a_landing(),
        fixtures::wavy_terrain(),
        fixtures::corridor_with_door_recesses(),
    ] {
        let (mesh, split) = split(&surface);
        assert_valid_split(&mesh, &split);
    }
}
