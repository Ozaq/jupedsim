// SPDX-License-Identifier: LGPL-3.0-or-later
//! Contains support code to validate inputs or intermediate results.

use std::{
    collections::HashMap,
    fmt::{self, Display, Formatter},
};

use cgal_glue::{Surface, SurfaceBuilder, edge_clearance, mesh_processing};

use super::{RegionMap, rings::polygon_as_rings, segment_grid::IntegerHashMap};
use crate::{
    error::{Error, Result},
    fmt::FmtDouble,
    kernel::{Point, Point3},
    polygon::PolyWithHoles,
    predicates::{collinear, coplanar},
    surface_mesh::SurfaceMesh,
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
    const MAX_INCLINE_DEG: f64 = 50.0;
    const MAX_INCLINE_RAD: f64 = MAX_INCLINE_DEG * std::f64::consts::PI / 180.0;
    n[2] >= MAX_INCLINE_RAD.cos()
}

/// Test if a face, given by its corners, is planar.
/// Degenerate faces (2 or fewer vertices, or the first three collinear) are not.
pub fn is_face_planar(corners: &[Point3]) -> bool {
    let &[p0, p1, p2, ..] = corners else {
        return false;
    };
    !collinear(p0, p1, p2) && corners.iter().all(|&p| coplanar(p0, p1, p2, p))
}

/// Validate that the given mesh can be processed by jupedsim.
/// Ensures the mesh is a single connected component, has no degenerate faces, all faces are planar,
/// no incline exceeds 50deg, and no faces pass through each other. Non-triangular faces are
/// triangulated and if the surface normals point downwards, all face orientations are reversed.
/// Fails with a description of the issue encountered.
pub fn normalise_and_validate_mesh(mesh: &PolygonMesh) -> Result<Surface> {
    let mut builder = SurfaceBuilder::new();
    for &p in &mesh.vertices {
        builder.add_vertex(p)?;
    }
    for face in &mesh.faces {
        if builder.add_polygon(face)?.is_none() {
            return Err(Error::InvalidValue("Mesh is not a 2-manifold.".into()));
        }
    }
    mesh_processing::triangulate_faces(&mut builder)?;
    let mut surface = builder.build()?;

    let triangles = SurfaceMesh::new(&surface)?;
    let Some(first) = triangles.faces().next() else {
        return Err(Error::Simulation("No Geometry defined.".into()));
    };
    let is_planar = |f| is_face_planar(&triangles.face_vertices(f).map(|v| triangles.point(v)));
    if !triangles.faces().all(is_planar) {
        return Err(Error::Internal("Not all faces are planar.".into()));
    }
    if !is_walkable_normal(triangles.face_normal(first)) {
        surface = mesh_processing::reversed(&surface)?;
    }

    validate_mesh(&surface, None)?;
    Ok(surface)
}

/// Validate a triangle mesh whose faces all point upwards.
/// Checks that no incline exceeds 50deg, that no faces pass through each other, and that the mesh is
/// a single connected component. Messages refer to regions if `regions` is given, else to faces.
/// Fails with a description of the issue encountered.
pub fn validate_mesh(surface: &Surface, regions: Option<&RegionMap>) -> Result<()> {
    let mesh = SurfaceMesh::new(surface)?;
    for face in mesh.faces() {
        if !is_walkable_normal(mesh.face_normal(face)) {
            return Err(Error::InvalidValue(format!(
                "Face {face} inclination exceeds 50deg."
            )));
        }
    }

    if let Some([a, b]) = mesh_processing::first_self_intersection(surface)? {
        return Err(Error::InvalidValue(match regions {
            None => "Mesh faces pass through each other.".into(),
            Some(regions) => format!(
                "Region {} and region {} pass through each other.",
                regions[a as usize], regions[b as usize]
            ),
        }));
    }

    let components = mesh_processing::connected_components(surface)?;
    if components.count > 1 {
        let Some(regions) = regions else {
            return Err(Error::InvalidValue(format!(
                "Expected exactly 1 connected component, got: {}",
                components.count
            )));
        };
        let component_of = &components.component_of;
        if let Some(face) = component_of.iter().position(|&c| c != component_of[0]) {
            return Err(Error::InvalidValue(format!(
                "Region {} is not connected to region {}.",
                regions[face], regions[0]
            )));
        }
    }
    Ok(())
}

/// A 2D or 3D point.
pub trait ClearancePoint: Copy {
    /// One axis after the other. A missing third one is 0.
    const DIMENSION: usize;
    fn coordinates(self) -> [f64; 3];
}

impl ClearancePoint for Point {
    const DIMENSION: usize = 2;

    fn coordinates(self) -> [f64; 3] {
        [self.x, self.y, 0.0]
    }
}

impl ClearancePoint for Point3 {
    const DIMENSION: usize = 3;

    fn coordinates(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
}

/// Writes a point like "(1, 2.5, 0)".
pub(super) struct DisplayPoint<P>(pub P);

impl<P: ClearancePoint> Display for DisplayPoint<P> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let mut separator = "(";
        for &c in &self.0.coordinates()[..P::DIMENSION] {
            write!(f, "{separator}{}", FmtDouble(c))?;
            separator = ", ";
        }
        f.write_str(")")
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
    // Bound on cell coordinates; leaves room for the neighbour offsets.
    const MAX_CELL: f64 = 9.0e18;

    if dist <= 0.0 {
        return Err(Error::Internal(format!(
            "find_clearance_violation needs dist > 0, got {}.",
            FmtDouble(dist)
        )));
    }

    // Grid with cell size dist: a point closer than dist to p lies in p's cell or one of its direct
    // neighbours. Each cell holds only a few points before two of them are too close.
    let points = points.into_iter();
    let mut grid: IntegerHashMap<[i64; 3], Vec<P>> = HashMap::default();
    grid.reserve(points.size_hint().0);
    let dist_sq = dist * dist;

    for p in points {
        let mut cell = [0; 3];
        for (cell, coordinate) in cell.iter_mut().zip(p.coordinates()) {
            let coordinate = (coordinate / dist).floor();
            // Also rejects NaN and infinity.
            if !(coordinate.abs() < MAX_CELL) {
                return Err(Error::Internal(format!(
                    "find_clearance_violation got the coordinate {}, which is not finite or too \
                     large for dist {}.",
                    DisplayPoint(p),
                    FmtDouble(dist)
                )));
            }
            *cell = coordinate as i64;
        }

        // 3^dimension cells: the point's own cell and all its neighbours.
        for offset in 0..3_i64.pow(P::DIMENSION as u32) {
            let mut neighbour = cell;
            let mut digits = offset;
            for cell in &mut neighbour[..P::DIMENSION] {
                *cell += digits % 3 - 1;
                digits /= 3;
            }
            for &other in grid.get(&neighbour).into_iter().flatten() {
                if squared_distance(p, other) < dist_sq {
                    return Ok(Some((other, p)));
                }
            }
        }
        grid.entry(cell).or_default().push(p);
    }
    Ok(None)
}

fn squared_distance(p: impl ClearancePoint, q: impl ClearancePoint) -> f64 {
    let ([px, py, pz], [qx, qy, qz]) = (p.coordinates(), q.coordinates());
    let [dx, dy, dz] = [px - qx, py - qy, pz - qz];
    dx * dx + dy * dy + dz * dz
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
    let violation =
        edge_clearance::find_edge_clearance_violation(&polygon_as_rings(polygon), dist)?;
    Ok(violation.map(|[x, y]| Point::new(x, y)))
}
