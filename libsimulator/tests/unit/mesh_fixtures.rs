// SPDX-License-Identifier: LGPL-3.0-or-later
//! Meshes the geometry tests share. They are deliberately small and named after what they are as a
//! building, so that a failing test says which situation broke.
#![allow(dead_code)]

use cgal_glue::{Surface, SurfaceBuilder, surface::Point3};
use simulator::geometry::validation::{PolygonMesh, normalise_and_validate_mesh};

use crate::geometry_fixtures::corridor_ring;

pub type Xyz = (f64, f64, f64);

/// Adds a face for each triple of corners, which has to fit.
pub fn surface(vertices: &[Xyz], faces: &[[u32; 3]]) -> Surface {
    let mut builder = SurfaceBuilder::new();
    for &(x, y, z) in vertices {
        builder.add_vertex(Point3 { x, y, z }).unwrap();
    }
    for &face in faces {
        assert!(builder.add_face(face).unwrap().is_some());
    }
    builder.build().unwrap()
}

/// Sweep a profile given in (x, z) along y, producing a strip of quads: enough for a floor, a stair
/// run, or a level folding back over another.
pub fn extrude_profile(profile: &[(f64, f64)], width: f64) -> Surface {
    let vertices: Vec<_> = profile
        .iter()
        .flat_map(|&(x, z)| [(x, 0.0, z), (x, width, z)])
        .collect();
    let faces: Vec<_> = (0..profile.len() as u32 - 1)
        .flat_map(|i| {
            let (near, far) = (2 * i, 2 * i + 1);
            [[near, near + 2, far + 2], [near, far + 2, far]]
        })
        .collect();
    surface(&vertices, &faces)
}

/// A flat 10x10 rectangle whose sides are subdivided by a collinear mid vertex.
pub fn flat_rectangle() -> Surface {
    extrude_profile(&[(0., 0.), (5., 0.), (10., 0.)], 10.0)
}

const TWO_LEVELS: [(f64, f64); 4] = [(0., 0.), (10., 0.), (15., 3.), (5., 3.)];

/// Realistic geometry: A 4 m wide corridor at z=0, a straight stair run climbing 3 m over 5 m, and
/// an upper corridor at z=3 running back so that it is above the lower one.
///
/// The overhang makes the surface two-valued over x in [5, 10], so the region overlay splits: lower
/// corridor plus stair in one region, the upper corridor in the other.
pub fn two_levels_with_stair() -> Surface {
    extrude_profile(&TWO_LEVELS, 4.0)
}

/// The two-level fold again, but meshed across the sweep as well as along it, so the seam where the
/// levels meet runs over `strips` edges instead of the single one `extrude_profile` lays across the
/// whole width.
pub fn two_levels_with_wide_seam(strips: u32) -> Surface {
    const WIDTH: f64 = 4.0;
    const ROW: u32 = TWO_LEVELS.len() as u32;
    let vertices: Vec<_> = (0..=strips)
        .flat_map(|s| {
            let y = WIDTH * f64::from(s) / f64::from(strips);
            TWO_LEVELS.map(|(x, z)| (x, y, z))
        })
        .collect();
    let mut faces = Vec::new();
    for s in 0..strips {
        for i in 0..ROW - 1 {
            let near = s * ROW + i;
            let far = near + ROW;
            faces.push([near, near + 1, far + 1]);
            faces.push([near, far + 1, far]);
        }
    }
    surface(&vertices, &faces)
}

/// Two floors sharing a footprint with nothing joining them. Non-realistic, but does not matter for
/// the testing purpose.
pub fn stacked_floors(lower_left: (f64, f64), upper_right: (f64, f64), height: f64) -> Surface {
    let vertices: Vec<_> = [0.0, height]
        .into_iter()
        .flat_map(|z| {
            [
                (lower_left.0, lower_left.1, z),
                (upper_right.0, lower_left.1, z),
                (upper_right.0, upper_right.1, z),
                (lower_left.0, upper_right.1, z),
            ]
        })
        .collect();
    surface(&vertices, &[[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])
}

/// A flat 10x10 square at z = 0, split into two triangles: the coarsest walkable surface there is,
/// with one border edge per side. `flat_rectangle` covers the same ground but carries a mid vertex,
/// so tests that count border edges need this one.
pub fn flat_square() -> Surface {
    let vertices = [(0., 0., 0.), (10., 0., 0.), (10., 10., 0.), (0., 10., 0.)];
    surface(&vertices, &[[0, 1, 2], [0, 2, 3]])
}

/// A flat floor (y in [0,10]) welded at y = 10 to a ramp rising away from it (y in [10,15], z up to
/// 5). The ramp reaches beyond the floor rather than back over it, so the surface bends without
/// folding: one region, and a seam to carry a path across.
pub fn floor_with_ramp() -> Surface {
    let vertices = [
        (0., 0., 0.),
        (10., 0., 0.),
        (10., 10., 0.),
        (0., 10., 0.),
        (10., 15., 5.),
        (0., 15., 5.),
    ];
    surface(&vertices, &[[0, 1, 2], [0, 2, 3], [3, 2, 4], [3, 4, 5]])
}

pub type Quad = [Xyz; 4];

/// Builds a mesh from quads given as corner coordinates, reusing a vertex whenever the same
/// coordinates come up again. Without that sharing, quads meeting along an edge would stay
/// topologically apart and neither the border walk nor the region flood would cross.
pub fn quad_mesh(quads: impl IntoIterator<Item = Quad>) -> Surface {
    let mut vertices: Vec<Xyz> = Vec::new();
    let mut faces = Vec::new();
    for quad in quads {
        let [a, b, c, d] = quad.map(|corner| {
            let index = vertices.iter().position(|v| *v == corner);
            index.unwrap_or_else(|| {
                vertices.push(corner);
                vertices.len() - 1
            }) as u32
        });
        faces.push([a, b, c]);
        faces.push([a, c, d]);
    }
    surface(&vertices, &faces)
}

/// A switchback stair, the ordinary kind: ground floor, a flight climbing away from it, a landing at
/// the top, and the upper floor turning back over the ground floor.
///
/// Its point is what the extruded fixtures cannot show. The pieces form the chain ground - flight -
/// landing - upper, and only the two ends overlap in (x, y) -- the flight and the landing sit beside
/// the ground floor, not over it. The landing and the upper floor are coplanar and welded, so the
/// region overlay fuses them and the cut falls at the flight/landing seam (x = 14) -- regardless of
/// the order the quads are fed in, which is what the `upper_first` flag exists to demonstrate.
///
/// The wall along y = 0 runs from x = 0 to x = 18 across ground floor, flight and landing: straight
/// in plan, and across the region boundary. The wall along y = 8 (landing + upper floor) is equally
/// straight but lies wholly inside the fused region.
pub fn switchback_stair(upper_first: bool) -> Surface {
    let mut quads: [Quad; 6] = [
        // ground floor, near half
        [(0., 0., 0.), (10., 0., 0.), (10., 4., 0.), (0., 4., 0.)],
        // ground floor, far half
        [(0., 4., 0.), (10., 4., 0.), (10., 8., 0.), (0., 8., 0.)],
        // flight, climbing 3 m over 4 m
        [(10., 0., 0.), (14., 0., 3.), (14., 4., 3.), (10., 4., 0.)],
        // landing, near half
        [(14., 0., 3.), (18., 0., 3.), (18., 4., 3.), (14., 4., 3.)],
        // landing, far half
        [(14., 4., 3.), (18., 4., 3.), (18., 8., 3.), (14., 8., 3.)],
        // upper floor, back over the ground
        [(0., 4., 3.), (14., 4., 3.), (14., 8., 3.), (0., 8., 3.)],
    ];
    if upper_first {
        quads.reverse();
    }
    quad_mesh(quads)
}

/// A stair straight up to a higher landing: ground floor, a flight climbing 3 m over 5 m across the
/// full width, and the landing carrying on at the top. Nothing lies over anything.
///
/// The plain climb, and the one a whole simulation can walk end to end: the way up is straight in
/// plan, so it passes no wall corner -- which a route that keeps no distance from walls cannot get
/// an agent around: That requires "wall clearance".
pub fn straight_stair_to_a_landing() -> Surface {
    quad_mesh([
        // ground floor
        [(0., 0., 0.), (10., 0., 0.), (10., 8., 0.), (0., 8., 0.)],
        // flight, full width
        [(10., 0., 0.), (15., 0., 3.), (15., 8., 3.), (10., 8., 0.)],
        // landing at the top
        [(15., 0., 3.), (20., 0., 3.), (20., 8., 3.), (15., 8., 3.)],
    ])
}

/// A stair that turns on a landing and climbs on: the first flight out along y in [0, 2], the
/// landing at the far end, the second flight back along y in [3, 5], ending 6 m up. Between the
/// flights the stair well, open at the near end.
///
/// The flights lie beside each other in plan and overlap nowhere, so this is a single region -- and
/// still the far wall of the well stands 3 m up and climbs to 6, one metre in plan from someone at
/// the foot of the first flight.
///
/// The landing is cut into strips matching the flights: sharing a vertex is not sharing an edge, and
/// a T-junction would leave the flights topologically apart.
pub fn stair_turning_on_a_landing() -> Surface {
    quad_mesh([
        // first flight, climbing
        [(0., 0., 0.), (6., 0., 3.), (6., 2., 3.), (0., 2., 0.)],
        // landing, beside the flight
        [(6., 0., 3.), (8., 0., 3.), (8., 2., 3.), (6., 2., 3.)],
        // landing, across the well
        [(6., 2., 3.), (8., 2., 3.), (8., 3., 3.), (6., 3., 3.)],
        // landing, beside the flight
        [(6., 3., 3.), (8., 3., 3.), (8., 5., 3.), (6., 5., 3.)],
        // second flight, climbing on
        [(0., 3., 6.), (6., 3., 3.), (6., 5., 3.), (0., 5., 6.)],
    ])
}

/// A rectangular field, 20 x 10, meshed on a 2 m grid, whose height gently undulates. The commonest
/// 3D input there is, and the one a piecewise-planar fixture cannot stand in for: its outline is
/// straight in plan but no two consecutive border edges are collinear in 3D.
pub fn wavy_terrain() -> Surface {
    let corner = |x: f64, y: f64| (x, y, 0.6 * (x * 0.5).sin() * (y * 0.4).cos());
    quad_mesh((0..10).flat_map(|i| {
        (0..5).map(move |j| {
            let (x, y) = (f64::from(i) * 2.0, f64::from(j) * 2.0);
            [
                corner(x, y),
                corner(x + 2.0, y),
                corner(x + 2.0, y + 2.0),
                corner(x, y + 2.0),
            ]
        })
    }))
}

/// A corridor 45 m long and 2 m wide with door recesses down one side, given as the single
/// polygonal face a floor plan arrives as and cut into triangles the way any polygon face is: by
/// clipping ears off it.
///
/// That is what the other fixtures cannot show. Ear clipping is not Delaunay, so the corridor ends
/// up carrying triangles that span its whole length on a couple of square metres, and locating a
/// point on one of those loses three orders of magnitude more than the coordinates themselves carry.
/// Every hand-meshed fixture here is small and well shaped, and neither is a property of real input.
pub fn corridor_with_door_recesses() -> Surface {
    let vertices: Vec<_> = corridor_ring()
        .iter()
        .map(|p| Point3 {
            x: p.x,
            y: p.y,
            z: 0.0,
        })
        .collect();
    let faces = vec![(0..vertices.len() as u32).collect()];
    normalise_and_validate_mesh(&PolygonMesh { vertices, faces }).unwrap()
}
