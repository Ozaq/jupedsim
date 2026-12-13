// SPDX-License-Identifier: LGPL-3.0-or-later
//! The walkable surface as a CGAL mesh with an AABB tree over its faces.

use cxx::{SharedPtr, UniquePtr};

use crate::Result;

#[cxx::bridge(namespace = "jupedsim::cgal_glue")]
pub(crate) mod ffi {
    /// A point in space.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct Point3 {
        x: f64,
        y: f64,
        z: f64,
    }

    /// Where a vertical line or ray meets a face.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct FaceHit {
        face: u32,
        point: Point3,
    }

    /// The combinatorics of a `CGAL::Surface_mesh`, with its indices.
    ///
    /// Halfedges come in pairs: `h ^ 1` is the opposite of `h` and `h / 2` its edge, so halfedge
    /// `i` of edge `e` is `2 * e + i`. Iterating vertices, halfedges, edges or faces in CGAL runs
    /// through the indices in ascending order.
    #[derive(Clone, Debug, Default, PartialEq)]
    struct HalfedgeTables {
        /// Per vertex.
        points: Vec<Point3>,
        /// Per vertex: an incoming halfedge, a border one if there is any; [`NONE`] if isolated.
        vertex_halfedge: Vec<u32>,
        /// Per halfedge: the vertex it points to.
        halfedge_target: Vec<u32>,
        /// Per halfedge: the next one around its face or around the hole it borders.
        halfedge_next: Vec<u32>,
        /// Per halfedge: the previous one around its face or around the hole it borders.
        halfedge_prev: Vec<u32>,
        /// Per halfedge: the face to its left, [`NONE`] for a border halfedge.
        halfedge_face: Vec<u32>,
        /// Per face: one of its halfedges, the one circulations start from.
        face_halfedge: Vec<u32>,
    }

    unsafe extern "C++" {
        include!("cgal-glue/src/surface.hpp");

        type SurfaceBuilder;
        fn new_surface_builder() -> UniquePtr<SurfaceBuilder>;
        fn add_vertex(self: Pin<&mut SurfaceBuilder>, point: Point3) -> Result<u32>;
        fn add_face(self: Pin<&mut SurfaceBuilder>, vertices: &[u32]) -> Result<u32>;
        fn build(builder: UniquePtr<SurfaceBuilder>) -> Result<SharedPtr<Surface>>;

        type Surface;
        fn halfedge_tables(self: &Surface) -> Result<HalfedgeTables>;
        fn first_hit_below(self: &Surface, source: Point3, hit: &mut FaceHit) -> Result<bool>;
        fn faces_on_vertical_line(self: &Surface, x: f64, y: f64) -> Result<Vec<FaceHit>>;
    }
}

pub use ffi::{FaceHit, HalfedgeTables, Point3};

/// Stands for "no such element" in [`HalfedgeTables`] (the null index of `CGAL::Surface_mesh`).
pub const NONE: u32 = u32::MAX;

// SAFETY: the builder is a plain C++ value owned through a unique pointer; nothing in it is bound
// to a thread.
unsafe impl Send for ffi::SurfaceBuilder {}

// SAFETY: a `Surface` is immutable: the C++ class has only const member functions, and its AABB
// tree is built in the constructor. What CGAL still builds on first use (the search tree for
// distance queries) is guarded by a mutex in CGAL. Nothing in it is bound to a thread.
unsafe impl Send for ffi::Surface {}
// SAFETY: see `Send`.
unsafe impl Sync for ffi::Surface {}

/// Assembles a [`Surface`] one face at a time.
///
/// Indices are given out in ascending order, starting from 0.
pub struct SurfaceBuilder(pub(crate) UniquePtr<ffi::SurfaceBuilder>);

impl SurfaceBuilder {
    pub fn new() -> Self {
        Self(ffi::new_surface_builder())
    }

    /// Adds a vertex, not yet part of any face. Returns its index.
    pub fn add_vertex(&mut self, point: Point3) -> Result<u32> {
        Ok(self.0.pin_mut().add_vertex(point)?)
    }

    /// Adds the triangle of three vertices. Returns its index.
    ///
    /// `None` if the triangle does not fit: an edge would belong to more than two faces, two
    /// neighbouring faces would wind differently or a vertex would not be manifold. The surface
    /// is then unchanged.
    ///
    /// Fails for an unknown vertex.
    pub fn add_face(&mut self, vertices: [u32; 3]) -> Result<Option<u32>> {
        self.add_polygon(&vertices)
    }

    /// Like [`Self::add_face`], for a face with any number of corners. Fails for less than three.
    ///
    /// Faces with more than three have to be split before building, see
    /// [`triangulate_faces`](crate::mesh_processing::triangulate_faces).
    pub fn add_polygon(&mut self, vertices: &[u32]) -> Result<Option<u32>> {
        let face = self.0.pin_mut().add_face(vertices)?;
        Ok((face != NONE).then_some(face))
    }

    /// Fails if there is a face that is not a triangle.
    pub fn build(self) -> Result<Surface> {
        Ok(Surface(ffi::build(self.0)?))
    }
}

impl Default for SurfaceBuilder {
    fn default() -> Self {
        Self::new()
    }
}

/// A triangle mesh (`CGAL::Surface_mesh`) with an AABB tree over its faces. Immutable; clones share
/// the mesh.
#[derive(Clone)]
pub struct Surface(pub(crate) SharedPtr<ffi::Surface>);

impl Surface {
    /// The mesh as flat tables.
    pub fn halfedge_tables(&self) -> Result<HalfedgeTables> {
        Ok(self.0.halfedge_tables()?)
    }

    /// The first face met from `source` straight down, `source` included, and the point on it.
    ///
    /// Fails if a vertical face is hit.
    pub fn first_hit_below(&self, source: Point3) -> Result<Option<FaceHit>> {
        let mut hit = FaceHit {
            face: NONE,
            point: source,
        };
        let found = self.0.first_hit_below(source, &mut hit)?;
        Ok(found.then_some(hit))
    }

    /// All faces above and below (`x`, `y`), in the order of the AABB tree, which is not specified.
    ///
    /// Fails if a vertical face is hit.
    pub fn faces_on_vertical_line(&self, x: f64, y: f64) -> Result<Vec<FaceHit>> {
        Ok(self.0.faces_on_vertical_line(x, y)?)
    }
}

impl std::fmt::Debug for Surface {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Surface").finish_non_exhaustive()
    }
}
