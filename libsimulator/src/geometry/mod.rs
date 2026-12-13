// SPDX-License-Identifier: LGPL-3.0-or-later
//! The walkable surface.
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::sync::Arc;

use cgal_glue::Surface;

use crate::{
    error::Result,
    kernel::{Point, Point3, Vector},
    line_segment::LineSegment,
    polygon::{PolyWithHoles, Polygon},
    surface_mesh::{FaceId, SurfaceMesh},
};

mod area_piece;
pub mod boundary_index;
mod clearance_field;
mod geometry_builder;
mod location;
pub mod projected_boundary;
mod region_split;
pub mod segment_grid;
pub mod validation;

use boundary_index::{BoundaryIndex, RegionGraph};

pub use area_piece::AreaPiece;
pub use clearance_field::ClearanceField;
pub use geometry_builder::GeometryBuilder;
pub use location::{Location, Walk};
pub use region_split::{RegionMap, RegionSplit, split_into_regions};

/// Default tolerance of [`Geometry::get_location_near_z`]: how far the surface may lie from the
/// given z.
pub const NEAR_Z_TOLERANCE: f64 = 0.1;

/// Height difference above which two people cannot touch each other. This is used as a quick
/// pre-filter.
pub const INTERACTION_HEIGHT: f64 = 2.0;

crate::unique_id! {
    /// Identifies a [`Geometry`], so that a [`Location`] knows which one it lies on.
    pub struct GeometryId;
}

/// Result of projecting a query point onto the surface along -z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceLocation {
    pub face: FaceId,
    pub point: Point3,
}

/// Seam as edge:
/// - ring 0 is boundary, ring k is hole k-1.
/// - edge goes from vertex index to successor.
/// - source region is always left of seam.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SeamEdge {
    pub ring: usize,
    pub index: usize,
}

/// One region of a [`RegionGraph2d`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region2d {
    pub polygon: PolyWithHoles,
    /// The seams of the region, each with the id of the region behind it, in the order they were
    /// added.
    ///
    /// Note: There is always at most 1 connection between 2 regions as regions are connected via
    /// connectors which add a region of their own.
    pub seams: Vec<(usize, SeamEdge)>,
}

/// The regions, by id.
pub type RegionGraph2d = Vec<Region2d>;

/// The walkable surface. Immutable, and usually shared.
#[derive(Debug)]
pub struct Geometry {
    id: GeometryId,
    /// The mesh as CGAL knows it, with its AABB tree.
    surface: Surface,
    mesh: SurfaceMesh,
    boundary_index: Box<dyn BoundaryIndex>,
    region_graph: RegionGraph,
    region_graph_2d: Option<RegionGraph2d>,
    clearance: ClearanceField,
    region_split: RegionSplit,
    region_names: Vec<String>,
}

impl Geometry {
    /// 3D mesh. Performs auto-split into regions.
    pub fn new(surface: Surface) -> Result<Arc<Self>> {
        todo!()
    }

    /// Special constructor for [`GeometryBuilder`], which ensures consistency of parameters.
    fn from_parts(
        surface: Surface,
        region_split: RegionSplit,
        region_graph_2d: Option<RegionGraph2d>,
        region_names: Vec<String>,
    ) -> Result<Arc<Self>> {
        todo!()
    }

    pub fn id(&self) -> GeometryId {
        self.id
    }

    pub fn mesh(&self) -> &SurfaceMesh {
        &self.mesh
    }

    /// The mesh as CGAL knows it, for what only CGAL can do with it.
    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The 2D polygon of the specified region. Fails for an unknown region, and if the geometry
    /// is built from a mesh.
    pub fn polygon(&self, region_id: usize) -> Result<&PolyWithHoles> {
        todo!()
    }

    /// The exact 2D footprint of every region and the seams between them, as authored. `None`
    /// unless the geometry was built by [`GeometryBuilder`].
    pub fn region_graph_2d(&self) -> Option<&RegionGraph2d> {
        self.region_graph_2d.as_ref()
    }

    /// Face and on-surface point hit by the -z ray through `p`, or `None` if the ray misses the
    /// walkable surface.
    pub fn face_below(&self, p: Point3) -> Result<Option<FaceLocation>> {
        todo!()
    }

    /// Locate `xy` within region `region_id`: the face of that region whose (x,y)-projection
    /// contains `xy`, and the on-surface point (its z on that face's plane). `None` if `xy` is
    /// outside the region's footprint.
    pub fn locate_in_region(&self, region_id: usize, xy: Point) -> Result<Option<FaceLocation>> {
        todo!()
    }

    /// Locate `xy` on the mesh face whose surface z is nearest to `z`: among all faces stacked
    /// over `xy` pick the one whose on-surface z deviates least from the provided z. `None` if no
    /// mesh face comes within `tolerance`.
    pub fn locate_near_z(&self, xy: Point, z: f64, tolerance: f64) -> Result<Option<FaceLocation>> {
        todo!()
    }

    /// The place at `xy` in region `region_id`.
    /// Fails if `region_id` does not exist or `xy` is not in it.
    pub fn get_location(&self, xy: Point, region_id: usize) -> Result<Location> {
        todo!()
    }

    /// The place at `xy` on the surface closest to height `z`, if one comes within
    /// `tolerance`, usually [`NEAR_Z_TOLERANCE`].
    pub fn get_location_near_z(
        &self,
        xy: Point,
        z: f64,
        tolerance: f64,
    ) -> Result<Option<Location>> {
        todo!()
    }

    /// True iff `p` projects (along -z) onto the walkable surface.
    pub fn is_valid_location(&self, p: Point3) -> Result<bool> {
        Ok(self.face_below(p)?.is_some())
    }

    // -- `EnvironmentQuery` API ------------------------------------------------------------------

    /// The wall segments within `distance` of `who` that `who` can see, each clipped to that
    /// distance. Sight lines cross region seams.
    pub fn line_segments_in_range(
        &self,
        who: &Location,
        distance: f64,
    ) -> Result<Vec<LineSegment>> {
        todo!()
    }

    /// True iff the straight horizontal step `direction`, taken from `who`, crosses no wall and
    /// does not run off the surface.
    pub fn no_geometry_along(&self, who: &Location, direction: Vector) -> Result<bool> {
        todo!()
    }

    /// True iff `who` can see `other`: the way there has to be clear, and it has to lead to the
    /// mesh face `other` is standing on.
    pub fn no_geometry_between(&self, who: &Location, other: &Location) -> Result<bool> {
        todo!()
    }

    /// Lower bound on the distance from `who` to the nearest wall or seam of its region. Whatever
    /// lies closer than this to `who` is free of geometry.
    pub fn clearance(&self, who: &Location) -> Result<f64> {
        self.clearance.clearance(who.region(), who.xy())
    }

    // -- region related API -----------------------------------------------------------------------

    pub fn region_count(&self) -> usize {
        self.region_split.count
    }

    /// Name of region `region_id`, which has to exist; empty if it has none.
    pub fn region_name(&self, region_id: usize) -> &str {
        &self.region_names[region_id]
    }

    /// Region id (0-based) of a single face, as assigned by the region overlay.
    pub fn region_of(&self, face: FaceId) -> usize {
        self.region_split.region[face.index()]
    }

    pub fn region_split(&self) -> &RegionSplit {
        &self.region_split
    }

    // -- Stage System API ------------------------------------------------------------------------

    /// The part of `p` inside the footprint of region `region_id`, as one or more pieces.
    /// Fails if `p` does not intersect that region.
    pub fn clip_to_region(&self, p: &Polygon, region_id: usize) -> Result<Vec<AreaPiece>> {
        todo!()
    }

    // -- Viewer API ------------------------------------------------------------------------------

    /// Vertex coordinates (x, y, z), indexable 0..n-1.
    pub fn vertices(&self) -> &[Point3] {
        self.mesh.points()
    }

    /// Triangles as vertex-index triples, matching the order of the region map in
    /// [`Self::region_split`].
    pub fn triangles(&self) -> Vec<[usize; 3]> {
        todo!()
    }
}
