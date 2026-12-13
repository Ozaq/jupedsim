// SPDX-License-Identifier: LGPL-3.0-or-later
//! Contains support code to validate inputs or intermediate results.
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use cgal_glue::Surface;

use crate::{
    error::Result,
    geometry::RegionSplit,
    kernel::{Point, Point3},
    polygon::PolyWithHoles,
};

/// A mesh that did not pass [`normalise_and_validate_mesh`] yet. Its faces may have any number of
/// corners, given as indices into the vertices.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolygonMesh {
    pub vertices: Vec<Point3>,
    pub faces: Vec<Vec<u32>>,
}

/// Test if the supplied normal is inclined by 50deg or less over the X/Y plane.
/// `n` needs to be normalized; otherwise the result is not reliable.
pub fn is_walkable_normal(n: [f64; 3]) -> bool {
    todo!()
}

/// Test if a face, given by its corners, is planar.
/// Degenerate faces (2 or fewer vertices, or all vertices collinear) are not.
pub fn is_face_planar(corners: &[Point3]) -> bool {
    todo!()
}

/// Validate that the given mesh can be processed by jupedsim.
/// Ensures the mesh is a single connected component, has no degenerate faces, all faces are planar,
/// no incline exceeds 50deg, and no faces pass through each other. Non-triangular faces are
/// triangulated and if the surface normals point downwards, all face orientations are reversed.
/// Fails with a description of the issue encountered.
pub fn normalise_and_validate_mesh(mesh: &PolygonMesh) -> Result<Surface> {
    todo!()
}

/// Validate a triangle mesh whose faces all point upwards.
/// Checks that no incline exceeds 50deg, that no faces pass through each other, and that the mesh is
/// a single connected component. Messages refer to regions if `regions` is given, else to faces.
/// Fails with a description of the issue encountered.
pub fn validate_mesh(mesh: &Surface, regions: Option<&RegionSplit>) -> Result<()> {
    todo!()
}

/// A 2D or 3D point.
pub trait ClearancePoint: Copy {
    fn coordinates(self) -> impl AsRef<[f64]>;
}

impl ClearancePoint for Point {
    fn coordinates(self) -> impl AsRef<[f64]> {
        [self.x, self.y]
    }
}

impl ClearancePoint for Point3 {
    fn coordinates(self) -> impl AsRef<[f64]> {
        [self.x, self.y, self.z]
    }
}

/// Find a pair of points closer than `dist`, which must be > 0.
/// Distances are Euclidean in the dimension of the points. Runs in expected linear time.
/// Gives the first pair found that is closer than `dist`, or nothing.
/// Fails with `Error::Internal` if `dist` <= 0, or a coordinate is not finite or too large for a grid
/// with cell size `dist`.
pub fn find_clearance_violation<P: ClearancePoint>(
    points: impl IntoIterator<Item = P>,
    dist: f64,
) -> Result<Option<(P, P)>> {
    todo!()
}

/// Check all points are pairwise at least `dist` apart.
/// See [`find_clearance_violation`] for parameters and errors.
pub fn check_min_clearance<P: ClearancePoint>(
    points: impl IntoIterator<Item = P>,
    dist: f64,
) -> Result<bool> {
    Ok(find_clearance_violation(points, dist)?.is_none())
}

/// Find a vertex of `polygon` closer than `dist` to an edge it is not an end point of.
/// As the rings of a valid polygon do not cross, this also finds edges closer than `dist` to each
/// other: the distance of two disjoint segments is taken at an end point of one of them.
/// Runs in O(n log^2 n) for n vertices, plus the pairs whose bounding boxes overlap.
/// The rings of `polygon` have to be simple and may not cross each other.
/// Gives the first vertex found closer than `dist` to such an edge, or nothing.
pub fn find_edge_clearance_violation(polygon: &PolyWithHoles, dist: f64) -> Result<Option<Point>> {
    todo!()
}
