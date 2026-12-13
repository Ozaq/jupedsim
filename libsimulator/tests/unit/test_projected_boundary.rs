// SPDX-License-Identifier: LGPL-3.0-or-later
use cgal_glue::Surface;
use simulator::{
    geometry::projected_boundary::{is_projection_strictly_simple, region_boundary},
    surface_mesh::{HalfedgeId, SurfaceMesh},
};

use crate::mesh_fixtures::{
    flat_rectangle, flat_square, quad_mesh, surface, two_levels_with_stair,
};

/// Flat 2x2 grid of unit cells, each cell split into two triangles. Faces are added cell by cell:
/// cell (cx, cy) owns faces 2*(2*cy+cx) and 2*(2*cy+cx)+1.
fn flat_two_by_two_grid() -> Surface {
    let cells = [(0., 0.), (1., 0.), (0., 1.), (1., 1.)];
    quad_mesh(cells.map(|(x, y)| {
        [
            (x, y, 0.),
            (x + 1., y, 0.),
            (x + 1., y + 1., 0.),
            (x, y + 1., 0.),
        ]
    }))
}

/// A 4x4 square with a vertical slit cut from (2,0) up to (2,2): the slit's rim uses an unwelded
/// duplicate of the bottom vertex, so the border runs up one side of the slit and straight back
/// down the other -- a zero-angle fold.
fn slit_square() -> Surface {
    let vertices = [
        (0., 0., 0.),
        (2., 0., 0.),
        (4., 0., 0.),
        (4., 4., 0.),
        (0., 4., 0.),
        (2., 0., 0.), // unwelded duplicate of vertex 1
        (2., 2., 0.), // slit tip
    ];
    surface(
        &vertices,
        &[
            [1, 2, 6], // right of the slit
            [2, 3, 6],
            [0, 5, 6], // left of the slit
            [0, 6, 4],
            [6, 3, 4], // above the slit
        ],
    )
}

fn mesh_and_boundary(surface: &Surface) -> (SurfaceMesh, Vec<HalfedgeId>) {
    let mesh = SurfaceMesh::new(surface).unwrap();
    let boundary = region_boundary(&mesh, |_| true);
    (mesh, boundary)
}

#[test]
fn simple_square_is_strictly_simple() {
    let (mesh, boundary) = mesh_and_boundary(&flat_square());
    assert_eq!(boundary.len(), 4);
    assert!(is_projection_strictly_simple(&mesh, &boundary));
}

#[test]
fn ring_with_hole_is_strictly_simple() {
    // Two disjoint simple loops (outer square + hole) are fine.
    let (mesh, boundary) = mesh_and_boundary(&flat_rectangle());
    assert!(is_projection_strictly_simple(&mesh, &boundary));
}

#[test]
fn collinear_continuation_is_strictly_simple() {
    // flat_rectangle subdivides its long sides with a collinear mid vertex: consecutive boundary
    // segments continue in a straight line, which is NOT a violation.
    let (mesh, boundary) = mesh_and_boundary(&flat_rectangle());
    assert!(boundary.len() > 4); // the collinear subdivision is actually present
    assert!(is_projection_strictly_simple(&mesh, &boundary));
}

#[test]
fn pinch_at_shared_vertex_is_rejected() {
    // Keep only the two diagonal cells of a 2x2 grid: their union touches itself at the grid's
    // centre vertex. The boundary visits that vertex twice (degree 4) -- under the strict
    // certificate a pinch is a violation even though the vertex is genuinely shared.
    let mesh = SurfaceMesh::new(&flat_two_by_two_grid()).unwrap();
    // cells (0,0) and (1,1)
    let boundary = region_boundary(&mesh, |f| matches!(f.index() / 2, 0 | 3));
    assert!(!is_projection_strictly_simple(&mesh, &boundary));
}

#[test]
fn zero_angle_spike_is_rejected() {
    // The slit square's border folds back on itself along the slit: two consecutive boundary
    // segments meet at the slit tip at a zero angle.
    let (mesh, boundary) = mesh_and_boundary(&slit_square());
    assert!(!is_projection_strictly_simple(&mesh, &boundary));
}

#[test]
fn folded_surface_boundary_is_rejected() {
    // two_levels_with_stair folds the upper corridor back over the lower one: the projected
    // boundary of the whole surface crosses itself, so the certificate must reject it.
    let (mesh, boundary) = mesh_and_boundary(&two_levels_with_stair());
    assert!(!is_projection_strictly_simple(&mesh, &boundary));
}

#[test]
fn foreign_point_touch_is_rejected() {
    // A boundary vertex of one lobe lands in the interior of another lobe's boundary segment (a
    // T-touch with no shared mesh vertex).
    let vertices = [
        (0., 0., 0.),
        (10., 0., 0.),
        (10., 2., 0.),
        (0., 2., 0.),
        (8., 2., 1.), // over the interior of edge y=2
        (12., 3., 1.),
        (12., 4., 1.),
    ];
    let faces = [
        [0, 1, 2], // floor
        [0, 2, 3],
        [4, 5, 6], // detached wing, tip touching the floor edge in (x, y)
    ];
    let (mesh, boundary) = mesh_and_boundary(&surface(&vertices, &faces));
    assert!(!is_projection_strictly_simple(&mesh, &boundary));
}
