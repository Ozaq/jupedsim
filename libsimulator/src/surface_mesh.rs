// SPDX-License-Identifier: LGPL-3.0-or-later
//! The walkable surface as halfedge tables.

use std::fmt::{self, Display, Formatter};

use cgal_glue::{
    Surface,
    surface::{HalfedgeTables, NONE},
};

use crate::{
    error::Result,
    kernel::{Point, Point3, onto_xy},
};

macro_rules! mesh_index {
    ($(#[$attribute:meta])* $name:ident) => {
        $(#[$attribute])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub u32);

        impl $name {
            /// For indexing tables with one entry per element.
            pub fn index(self) -> usize {
                self.0 as usize
            }
        }

        impl Display for $name {
            fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
                Display::fmt(&self.0, f)
            }
        }
    };
}

mesh_index!(VertexId);
mesh_index!(HalfedgeId);
mesh_index!(EdgeId);
mesh_index!(FaceId);

impl EdgeId {
    /// One of the two halfedges of the edge: `side` is 0 or 1.
    pub fn halfedge(self, side: u32) -> HalfedgeId {
        debug_assert!(side < 2);
        HalfedgeId(2 * self.0 + side)
    }
}

impl HalfedgeId {
    pub fn edge(self) -> EdgeId {
        EdgeId(self.0 / 2)
    }

    /// The other halfedge of the edge. It runs the other way.
    pub fn opposite(self) -> Self {
        Self(self.0 ^ 1)
    }
}

/// A triangle mesh as flat tables.
///
/// Elements have the same indices as in the `CGAL::Surface_mesh` the tables come from, and the
/// iterators run in the same order as CGAL's.
#[derive(Clone, Debug)]
pub struct SurfaceMesh {
    tables: HalfedgeTables,
}

impl SurfaceMesh {
    pub fn new(surface: &Surface) -> Result<Self> {
        Ok(Self {
            tables: surface.halfedge_tables()?,
        })
    }

    pub fn vertex_count(&self) -> usize {
        self.tables.points.len()
    }

    pub fn halfedge_count(&self) -> usize {
        self.tables.halfedge_target.len()
    }

    pub fn edge_count(&self) -> usize {
        self.halfedge_count() / 2
    }

    pub fn face_count(&self) -> usize {
        self.tables.face_halfedge.len()
    }

    pub fn vertices(&self) -> impl ExactSizeIterator<Item = VertexId> + use<> {
        (0..self.tables.points.len() as u32).map(VertexId)
    }

    pub fn halfedges(&self) -> impl ExactSizeIterator<Item = HalfedgeId> + use<> {
        (0..self.halfedge_count() as u32).map(HalfedgeId)
    }

    pub fn edges(&self) -> impl ExactSizeIterator<Item = EdgeId> + use<> {
        (0..self.edge_count() as u32).map(EdgeId)
    }

    pub fn faces(&self) -> impl ExactSizeIterator<Item = FaceId> + use<> {
        (0..self.face_count() as u32).map(FaceId)
    }

    pub fn point(&self, v: VertexId) -> Point3 {
        self.tables.points[v.index()]
    }

    /// The positions of all vertices.
    pub fn points(&self) -> &[Point3] {
        &self.tables.points
    }

    /// The position of `v`, projected onto the XY plane.
    pub fn point_xy(&self, v: VertexId) -> Point {
        onto_xy(self.point(v))
    }

    /// The vertex `h` points to.
    pub fn target(&self, h: HalfedgeId) -> VertexId {
        VertexId(self.tables.halfedge_target[h.index()])
    }

    /// The vertex `h` starts from.
    pub fn source(&self, h: HalfedgeId) -> VertexId {
        self.target(h.opposite())
    }

    /// The next halfedge around the face of `h`, or around the hole for a border halfedge.
    pub fn next(&self, h: HalfedgeId) -> HalfedgeId {
        HalfedgeId(self.tables.halfedge_next[h.index()])
    }

    /// The previous halfedge around the face of `h`, or around the hole for a border halfedge.
    pub fn prev(&self, h: HalfedgeId) -> HalfedgeId {
        HalfedgeId(self.tables.halfedge_prev[h.index()])
    }

    /// The face to the left of `h`, `None` for a border halfedge.
    pub fn face(&self, h: HalfedgeId) -> Option<FaceId> {
        let face = self.tables.halfedge_face[h.index()];
        (face != NONE).then_some(FaceId(face))
    }

    /// The halfedge circulations around `f` start from.
    pub fn face_halfedge(&self, f: FaceId) -> HalfedgeId {
        HalfedgeId(self.tables.face_halfedge[f.index()])
    }

    /// The halfedge with target `v` that circulations around `v` start from, a border halfedge if
    /// there is any. `None` for an isolated vertex.
    pub fn vertex_halfedge(&self, v: VertexId) -> Option<HalfedgeId> {
        let halfedge = self.tables.vertex_halfedge[v.index()];
        (halfedge != NONE).then_some(HalfedgeId(halfedge))
    }

    /// Whether there is no face to the left of `h`.
    pub fn is_border(&self, h: HalfedgeId) -> bool {
        self.face(h).is_none()
    }

    /// Whether there is a face on one side of `e` at most.
    pub fn is_border_edge(&self, e: EdgeId) -> bool {
        self.is_border(e.halfedge(0)) || self.is_border(e.halfedge(1))
    }

    /// The halfedges around the face (or hole) of `start`, from `start` on.
    pub fn halfedges_around_face(&self, start: HalfedgeId) -> impl Iterator<Item = HalfedgeId> {
        circulate(start, |h| self.next(h))
    }

    /// The halfedges pointing to the target of `start`, from `start` on, clockwise.
    pub fn halfedges_around_target(&self, start: HalfedgeId) -> impl Iterator<Item = HalfedgeId> {
        circulate(start, |h| self.next(h).opposite())
    }

    /// The faces around the target of `start`, from the one of `start` on, clockwise. `None` where
    /// there is no face.
    pub fn faces_around_target(&self, start: HalfedgeId) -> impl Iterator<Item = Option<FaceId>> {
        self.halfedges_around_target(start).map(|h| self.face(h))
    }

    /// The corners of `f`: the targets of its halfedges, in the order of
    /// [`Self::halfedges_around_face`] from [`Self::face_halfedge`] on. Counterclockwise seen from
    /// above.
    pub fn face_vertices(&self, f: FaceId) -> [VertexId; 3] {
        let first = self.face_halfedge(f);
        let second = self.next(first);
        [first, second, self.next(second)].map(|h| self.target(h))
    }

    /// The upward unit normal of `f` (for a walkable mesh), zero if the face is degenerate.
    ///
    /// `CGAL::Polygon_mesh_processing::compute_face_normal`, down to the order of the operations.
    pub fn face_normal(&self, f: FaceId) -> [f64; 3] {
        // CGAL starts from the source of the halfedge, i.e. the last corner.
        let [p1, p2, p0] = self.face_vertices(f).map(|v| self.point(v));
        let v = [p2.x - p1.x, p2.y - p1.y, p2.z - p1.z];
        let w = [p0.x - p1.x, p0.y - p1.y, p0.z - p1.z];
        let cross = [
            v[1] * w[2] - v[2] * w[1],
            v[2] * w[0] - v[0] * w[2],
            v[0] * w[1] - v[1] * w[0],
        ];
        // CGAL sums up the triangles of the face, so that there is no -0.
        let [x, y, z] = cross.map(|c| 0.0 + 0.5 * c);
        let norm = (x * x + y * y + z * z).sqrt();
        if norm == 0.0 {
            return [x, y, z];
        }
        [x / norm, y / norm, z / norm]
    }
}

/// `start` and its successors until the cycle closes.
fn circulate(
    start: HalfedgeId,
    successor: impl Fn(HalfedgeId) -> HalfedgeId,
) -> impl Iterator<Item = HalfedgeId> {
    std::iter::successors(Some(start), move |&h| {
        Some(successor(h)).filter(|&h| h != start)
    })
}
