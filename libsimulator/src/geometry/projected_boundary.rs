// SPDX-License-Identifier: LGPL-3.0-or-later
//! Boundary extraction for face subsets and the strict simplicity certificate their X/Y-projection
//! must pass to guarantee an injective projection.

use std::collections::HashMap;

use super::segment_grid::IntegerHashMap;
use crate::{
    kernel::{Point, distance_squared},
    line_segment::LineSegment,
    mathematics::{max, min},
    predicates::{Orientation, do_intersect, orientation},
    surface_mesh::{FaceId, HalfedgeId, SurfaceMesh, VertexId},
};

#[derive(Clone, Copy)]
struct BoundarySegment {
    a: Point,
    b: Point,
    va: VertexId,
    vb: VertexId,
}

/// The two segments' shared mesh vertex. Two distinct boundary segments can share at most one
/// vertex: an edge's two halfedges are never both boundary, and the mesh has no multi-edges.
fn shared_mesh_vertex(s: &BoundarySegment, t: &BoundarySegment) -> Option<VertexId> {
    [s.va, s.vb].into_iter().find(|&v| v == t.va || v == t.vb)
}

/// Violation test for one segment pair. Segments sharing a mesh vertex may meet exactly at that
/// vertex; consecutive collinear segments folding back (zero angle) violate, straight continuation
/// does not. Segments sharing no mesh vertex may not intersect at all.
fn pair_violates(s: &BoundarySegment, t: &BoundarySegment) -> bool {
    let Some(q) = shared_mesh_vertex(s, t) else {
        return do_intersect(LineSegment::new(s.a, s.b), LineSegment::new(t.a, t.b));
    };
    let (shared, p1) = if s.va == q { (s.a, s.b) } else { (s.b, s.a) };
    let p2 = if t.va == q { t.b } else { t.a };
    // Two segments out of one point overlap beyond it only if they leave it in the same direction:
    // collinear with both other ends on the same side of it.
    orientation(shared, p1, p2) == Orientation::Collinear && (p1 < shared) == (p2 < shared)
}

/// Boundary halfedges of the face set {f : keep(f)}: halfedges h with keep(face(h)) whose opposite
/// halfedge lies on the mesh border or in a face with !keep(face(opposite(h))).
/// Deterministic order: faces ascending by index, halfedges in face-circulation order.
pub fn region_boundary(mesh: &SurfaceMesh, keep: impl Fn(FaceId) -> bool) -> Vec<HalfedgeId> {
    mesh.faces()
        .filter(|&f| keep(f))
        .flat_map(|f| mesh.halfedges_around_face(mesh.face_halfedge(f)))
        .filter(|h| !mesh.face(h.opposite()).is_some_and(&keep))
        .collect()
}

/// Strict Lipman certificate: true iff the X/Y-projection of `boundary` consists of strictly simple
/// loops. No two boundary segments may intersect, with one exception: two segments sharing a mesh
/// vertex may meet exactly at that vertex's projection. A repeated boundary vertex (a pinch), a
/// zero-angle spike, a collinear fold-back of consecutive segments, and any contact between segments
/// not sharing a mesh vertex are violations.
///
/// For a connected face set whose faces all project with positive orientation (walkable meshes:
/// every face normal has z > 0), a strictly simple projected boundary is equivalent to the
/// projection of the whole face set being injective.
pub fn is_projection_strictly_simple(mesh: &SurfaceMesh, boundary: &[HalfedgeId]) -> bool {
    if boundary.is_empty() {
        return true;
    }

    // Every boundary vertex must be entered and left exactly once: a repeated vertex is a pinch,
    // which the strict certificate rejects outright. This also guarantees that two segments sharing
    // a mesh vertex are consecutive along a loop.
    let mut degree: IntegerHashMap<VertexId, u8> = HashMap::default();
    degree.reserve(boundary.len());
    let mut segments = Vec::with_capacity(boundary.len());
    let mut total_length = 0.0;
    for &h in boundary {
        let (va, vb) = (mesh.source(h), mesh.target(h));
        let segment = BoundarySegment {
            a: mesh.point_xy(va),
            b: mesh.point_xy(vb),
            va,
            vb,
        };
        if segment.a == segment.b {
            return false; // vertical edge: cannot occur on walkable meshes
        }
        for v in [va, vb] {
            let degree = degree.entry(v).or_default();
            *degree += 1;
            if *degree > 2 {
                return false;
            }
        }
        total_length += distance_squared(segment.a, segment.b).sqrt();
        segments.push(segment);
    }

    // Uniform hash grid over the segments' projected bounding boxes; only pairs meeting in a cell
    // are tested. The certificate is an existential over pairs, so neither the order of the cells
    // nor duplicate pair visits can change the result.
    let cell_size = total_length / segments.len() as f64;
    let cell_of = |v: f64| (v / cell_size).floor() as i64;
    let mut cells: IntegerHashMap<(i64, i64), Vec<u32>> = HashMap::default();
    cells.reserve(2 * segments.len());
    for (index, s) in segments.iter().enumerate() {
        let xs = cell_of(min(s.a.x, s.b.x))..=cell_of(max(s.a.x, s.b.x));
        let ys = cell_of(min(s.a.y, s.b.y))..=cell_of(max(s.a.y, s.b.y));
        for x in xs {
            for y in ys.clone() {
                cells.entry((x, y)).or_default().push(index as u32);
            }
        }
    }

    !cells.values().any(|members| {
        members.iter().enumerate().any(|(index, &i)| {
            members[index + 1..]
                .iter()
                .any(|&j| pair_violates(&segments[i as usize], &segments[j as usize]))
        })
    })
}
