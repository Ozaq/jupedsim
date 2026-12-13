// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::fmt::Debug;

use crate::{
    error::Result,
    geometry::{Location, RegionSplit, segment_grid::SegmentGrid},
    line_segment::LineSegment,
    surface_mesh::{EdgeId, FaceId, HalfedgeId, SurfaceMesh},
};

/// Spatial index over boundary line segments.
pub trait BoundaryIndex: Debug + Send + Sync {
    /// The boundary segments `loc` has to be told about, within `maximum_distance` of it.
    ///
    /// [`PortalBoundaryIndex`] answers with sight taken into account: a segment belongs to the
    /// answer iff a straight sight line in the (x, y) frame runs from `loc.xy()` to some point of
    /// it, crossing no wall on the way and staying strictly shorter than `maximum_distance`. Sight
    /// lines leave the region the agent stands in through seams -- the portals between regions --
    /// so what comes back is what can be seen across the surface and not merely what happens to lie
    /// nearby in plan: a floor folded back overhead is centimetres away in projection and out of
    /// sight. What is returned are the visible pieces themselves, each a maximal stretch of a wall
    /// the sight lines reach, clipped to the radius; a wall hidden in the middle comes back as two
    /// pieces, a wall no sight line reaches not at all, and no piece appears twice. A wall reachable
    /// only through a zero-width slit -- a sight line grazing a corner, where the seen piece has
    /// zero length -- may be omitted: such walls are a set of measure zero, and there is nothing
    /// there to keep an agent away from.
    ///
    /// [`NaiveBoundaryIndex`] keeps its naive semantics instead: all walls of the agent's own region
    /// within range, whole and unoccluded.
    ///
    /// Every region of the split has to project injectively onto (x, y), so that the segments of one
    /// region meet only at their endpoints. `split_into_regions()` guarantees this; a region map
    /// produced by any other means must satisfy it too, or what is answered at coincident geometry
    /// is best effort.
    fn query(&self, loc: &Location, maximum_distance: f64) -> Result<Vec<LineSegment>>;
}

/// Most naive implementation:
/// - Returns only line segments from current region
/// - Does not remove occluded line segments
#[derive(Clone, Debug)]
pub struct NaiveBoundaryIndex {
    regions: Vec<SegmentGrid>,
}

impl NaiveBoundaryIndex {
    /// `mesh` has to be split into `region_split`.
    pub fn new(mesh: &SurfaceMesh, region_split: &RegionSplit) -> Result<Self> {
        Ok(Self {
            regions: create_per_region_segment_grids(mesh, region_split)?,
        })
    }
}

impl BoundaryIndex for NaiveBoundaryIndex {
    fn query(&self, loc: &Location, maximum_distance: f64) -> Result<Vec<LineSegment>> {
        todo!()
    }
}

/// One region of a [`RegionGraph`].
#[derive(Clone, Debug)]
pub struct RegionNode {
    pub walls: SegmentGrid,
    /// The seams of the region, each with the id of the region it leads into. Seams are stored once
    /// per direction.
    pub seams: Vec<(usize, LineSegment)>,
}

/// The regions of the surface, by id, and how they hang together.
pub type RegionGraph = Vec<RegionNode>;

/// Portal visibility computed by recursion over (region, window) pairs, with CGAL's exact 2D
/// visibility machinery doing the seeing inside each region.
///
/// The agent's own region is asked first: an arrangement of its walls and seams, all opaque, and the
/// visibility region of the agent's point in it. Pieces of that region's boundary lying on walls are
/// answer; pieces lying on seams are windows -- the exact stretch of the seam the agent can see --
/// and each window recurses into the region behind it, with the window cut out of the seam so that
/// sight passes where sight was shown to pass and nowhere else. Windows only ever open away from the
/// agent, so the query radius bounds the recursion.
#[derive(Clone, Debug)]
pub struct PortalBoundaryIndex {
    graph: RegionGraph,
}

impl PortalBoundaryIndex {
    /// `mesh` has to be split into `region_split`.
    pub fn new(mesh: &SurfaceMesh, region_split: &RegionSplit) -> Result<Self> {
        Ok(Self {
            graph: create_region_graph(mesh, region_split)?,
        })
    }
}

impl BoundaryIndex for PortalBoundaryIndex {
    fn query(&self, loc: &Location, maximum_distance: f64) -> Result<Vec<LineSegment>> {
        todo!()
    }
}

/// A face at the edge `e` and its halfedge there.
pub fn incident_face_and_halfedge(mesh: &SurfaceMesh, e: EdgeId) -> Result<(FaceId, HalfedgeId)> {
    todo!()
}

pub fn create_per_region_segment_grids(
    mesh: &SurfaceMesh,
    region_split: &RegionSplit,
) -> Result<Vec<SegmentGrid>> {
    todo!()
}

pub fn create_region_graph(mesh: &SurfaceMesh, region_split: &RegionSplit) -> Result<RegionGraph> {
    todo!()
}
