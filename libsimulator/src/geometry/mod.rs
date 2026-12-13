// SPDX-License-Identifier: LGPL-3.0-or-later
//! The walkable surface.

use std::sync::Arc;

use cgal_glue::{Surface, polygon::clip, surface::FaceHit};

use crate::{
    error::{Error, Result},
    fmt::FmtDouble,
    geometric_functions::intersects,
    id_and_name::id_and_name,
    kernel::{Point, Point3, Vector, distance},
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
mod rings;
pub mod segment_grid;
pub mod validation;

use boundary_index::{BoundaryIndex, PortalBoundaryIndex, RegionGraph, create_region_graph};
use rings::{as_rings, polygon_as_rings, ring_as_rings};

pub use area_piece::AreaPiece;
pub use clearance_field::ClearanceField;
pub use floorfield::{RegionId, RingEdge};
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

/// One region of a [`RegionGraph2d`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region2d {
    pub polygon: PolyWithHoles,
    /// The seams of the region, each with the id of the region behind it, in the order they were
    /// added. The region itself lies to the left of its seams.
    ///
    /// Note: There is always at most 1 connection between 2 regions as regions are connected via
    /// connectors which add a region of their own.
    pub seams: Vec<(RegionId, RingEdge)>,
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

/// What can be seen from a location, with the clearance there, which answers most questions.
#[derive(Clone, Copy)]
pub struct Sight<'a> {
    pub geometry: &'a Geometry,
    pub from: &'a Location,
    /// [`Geometry::clearance`] of the location.
    pub clearance: f64,
}

impl Sight<'_> {
    /// [`Geometry::no_geometry_along`] from the location.
    pub fn is_free_along(&self, direction: Vector) -> Result<bool> {
        // The step stays within the clear disc: it crosses neither a wall nor a seam.
        if self.clearance > direction.norm() {
            return Ok(true);
        }
        Ok(self
            .geometry
            .region_reached(self.from, direction)?
            .is_some())
    }

    /// [`Geometry::no_geometry_between`] the location and `other`.
    pub fn can_see(&self, other: &Location) -> Result<bool> {
        // The way there crosses neither a wall nor a seam, so it never leaves the region.
        if self.clearance > distance(self.from.xy(), other.xy()) {
            return Ok(self.from.region() == other.region());
        }
        let way = other.xy() - self.from.xy();
        let arrival = self.geometry.region_reached(self.from, way)?;
        Ok(arrival == Some(other.region()))
    }
}

impl Geometry {
    /// 3D mesh. Performs auto-split into regions.
    pub fn new(surface: Surface) -> Result<Arc<Self>> {
        let region_split = split_into_regions(&SurfaceMesh::new(&surface)?);
        Self::from_parts(surface, region_split, None, Vec::new())
    }

    /// Special constructor for [`GeometryBuilder`], which ensures consistency of parameters.
    fn from_parts(
        surface: Surface,
        region_split: RegionSplit,
        region_graph_2d: Option<RegionGraph2d>,
        mut region_names: Vec<String>,
    ) -> Result<Arc<Self>> {
        let mesh = SurfaceMesh::new(&surface)?;
        region_names.resize(region_split.count, String::new());
        let boundary_index = Box::new(PortalBoundaryIndex::new(&mesh, &region_split)?);
        let region_graph = create_region_graph(&mesh, &region_split)?;
        let boundaries: Vec<Vec<LineSegment>> = region_graph
            .iter()
            .map(|region| {
                let seams = region.seams.iter().map(|&(_, seam)| seam);
                region
                    .walls
                    .segments()
                    .iter()
                    .copied()
                    .chain(seams)
                    .collect()
            })
            .collect();
        let clearance = ClearanceField::new(
            &boundaries,
            ClearanceField::DEFAULT_CELL_SIZE,
            ClearanceField::DEFAULT_MAX_CLEARANCE,
        )?;
        Ok(Arc::new(Self {
            id: GeometryId::unique(),
            surface,
            mesh,
            boundary_index,
            region_graph,
            region_graph_2d,
            clearance,
            region_split,
            region_names,
        }))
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
    pub fn polygon(&self, region_id: RegionId) -> Result<&PolyWithHoles> {
        let Some(graph) = &self.region_graph_2d else {
            return Err(Error::Internal(
                "Geometry is built from mesh and has no 2D polygons".into(),
            ));
        };
        graph
            .get(region_id.0)
            .map(|region| &region.polygon)
            .ok_or_else(|| unknown_region(region_id))
    }

    /// The exact 2D footprint of every region and the seams between them, as authored. `None`
    /// unless the geometry was built by [`GeometryBuilder`].
    pub fn region_graph_2d(&self) -> Option<&RegionGraph2d> {
        self.region_graph_2d.as_ref()
    }

    /// Face and on-surface point hit by the -z ray through `p`, or `None` if the ray misses the
    /// walkable surface.
    pub fn face_below(&self, p: Point3) -> Result<Option<FaceLocation>> {
        // first_hit_below returns the hit nearest to the source, i.e. the face directly below the
        // query point. The ray starts a hair above p: a query point sitting exactly on the surface
        // may round minimally below its face's plane, and the strictly-downward ray would miss it.
        const ON_SURFACE_TOLERANCE: f64 = 1e-9;
        let source = Point3 {
            z: p.z + ON_SURFACE_TOLERANCE,
            ..p
        };
        Ok(self.surface.first_hit_below(source)?.map(Into::into))
    }

    /// Locate `xy` within region `region_id`: the face of that region whose (x,y)-projection
    /// contains `xy`, and the on-surface point (its z on that face's plane). `None` if `xy` is
    /// outside the region's footprint.
    pub fn locate_in_region(&self, region_id: RegionId, xy: Point) -> Result<Option<FaceLocation>> {
        Ok(self
            .faces_at(xy)?
            .into_iter()
            .find(|location| self.region_of(location.face) == region_id))
    }

    /// Locate `xy` on the mesh face whose surface z is nearest to `z`: among all faces stacked
    /// over `xy` pick the one whose on-surface z deviates least from the provided z. `None` if no
    /// mesh face comes within `tolerance`.
    pub fn locate_near_z(&self, xy: Point, z: f64, tolerance: f64) -> Result<Option<FaceLocation>> {
        let mut best = None;
        let mut best_deviation = tolerance;
        for location in self.faces_at(xy)? {
            let deviation = (location.point.z - z).abs();
            if deviation < best_deviation {
                best_deviation = deviation;
                best = Some(location);
            }
        }
        Ok(best)
    }

    /// All faces stacked over `xy` and the points on them, by region and face.
    fn faces_at(&self, xy: Point) -> Result<Vec<FaceLocation>> {
        let mut faces: Vec<FaceLocation> = self
            .surface
            .faces_on_vertical_line(xy.x, xy.y)?
            .into_iter()
            .map(Into::into)
            .collect();
        faces.sort_unstable_by_key(|location| (self.region_of(location.face), location.face));
        Ok(faces)
    }

    fn location_at(&self, xy: Point, location: FaceLocation) -> Location {
        let region_id = self.region_of(location.face);
        Location::new(self.id, xy, region_id, location.face, location.point.z)
    }

    /// The place at `xy` in region `region_id`.
    /// Fails if `region_id` does not exist or `xy` is not in it.
    pub fn get_location(&self, xy: Point, region_id: RegionId) -> Result<Location> {
        if region_id.0 >= self.region_count() {
            return Err(unknown_region(region_id));
        }
        match self.locate_in_region(region_id, xy)? {
            Some(location) => Ok(self.location_at(xy, location)),
            None => Err(Error::InvalidValue(format!(
                "Point {xy} is not in region {}",
                id_and_name(region_id, self.region_name(region_id))
            ))),
        }
    }

    /// The place at `xy` on the surface closest to height `z`, if one comes within
    /// `tolerance`, usually [`NEAR_Z_TOLERANCE`].
    pub fn get_location_near_z(
        &self,
        xy: Point,
        z: f64,
        tolerance: f64,
    ) -> Result<Option<Location>> {
        Ok(self
            .locate_near_z(xy, z, tolerance)?
            .map(|location| self.location_at(xy, location)))
    }

    /// True iff `p` projects (along -z) onto the walkable surface.
    pub fn is_valid_location(&self, p: Point3) -> Result<bool> {
        Ok(self.face_below(p)?.is_some())
    }

    // -- `EnvironmentQuery` API ------------------------------------------------------------------

    /// The wall segments within `distance` of `who` that `who` can see, each clipped to that
    /// distance. Sight lines cross region seams.
    /// Fails if `distance` is not finite: CGAL does not survive that.
    pub fn line_segments_in_range(
        &self,
        who: &Location,
        distance: f64,
    ) -> Result<Vec<LineSegment>> {
        if !distance.is_finite() {
            return Err(Error::InvalidValue(format!(
                "The distance to look for walls must be finite, got {}.",
                FmtDouble(distance)
            )));
        }
        // No wall of the region within reach, and no seam that could open a view onto others.
        if self.clearance(who)? > distance {
            return Ok(Vec::new());
        }
        self.boundary_index.query(who, distance)
    }

    /// True iff the straight horizontal step `direction`, taken from `who`, crosses no wall and
    /// does not run off the surface.
    pub fn no_geometry_along(&self, who: &Location, direction: Vector) -> Result<bool> {
        self.sight_from(who)?.is_free_along(direction)
    }

    /// True iff `who` can see `other`: the way there has to be clear, and it has to lead to the
    /// mesh face `other` is standing on.
    pub fn no_geometry_between(&self, who: &Location, other: &Location) -> Result<bool> {
        self.sight_from(who)?.can_see(other)
    }

    fn sight_from<'a>(&'a self, who: &'a Location) -> Result<Sight<'a>> {
        Ok(Sight {
            geometry: self,
            from: who,
            clearance: self.clearance(who)?,
        })
    }

    /// The region the straight step `direction`, taken from `who`, leads to. `None` if it hits a
    /// wall.
    fn region_reached(&self, who: &Location, direction: Vector) -> Result<Option<RegionId>> {
        if !(direction.x.is_finite() && direction.y.is_finite()) {
            return Err(Error::InvalidValue(format!(
                "The way to look for walls must be finite, got ({}, {}).",
                FmtDouble(direction.x),
                FmtDouble(direction.y)
            )));
        }
        let chord = LineSegment::new(who.xy(), who.xy() + direction);
        let region = &self.region_graph[who.region().0];
        let crosses_seam = region
            .seams
            .iter()
            .any(|&(_, seam)| intersects(chord, seam));
        if !crosses_seam {
            // Direct line stays within this region: the region's own walls settle it.
            let is_clear = !region.walls.intersects_any(chord);
            return Ok(is_clear.then_some(who.region()));
        }
        // Crosses regions: doing the expensive "move on surface".
        let arrival = who.try_move_on_surface(self, direction)?;
        Ok(arrival.map(|location| location.region()))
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

    /// All regions, in ascending order.
    pub fn region_ids(&self) -> impl Iterator<Item = RegionId> + use<> {
        (0..self.region_count()).map(RegionId)
    }

    /// Name of region `region_id`, which has to exist; empty if it has none.
    pub fn region_name(&self, region_id: RegionId) -> &str {
        &self.region_names[region_id.0]
    }

    /// Region id (0-based) of a single face, as assigned by the region overlay.
    pub fn region_of(&self, face: FaceId) -> RegionId {
        self.region_split.region[face.index()]
    }

    pub fn region_split(&self) -> &RegionSplit {
        &self.region_split
    }

    // -- Stage System API ------------------------------------------------------------------------

    /// The part of `p` inside the footprint of region `region_id`, as one or more pieces.
    /// Fails if `p` does not intersect that region.
    pub fn clip_to_region(&self, p: &Polygon, region_id: RegionId) -> Result<Vec<AreaPiece>> {
        // Only the outer boundary is needed as agents never stand in a hole.
        let region = polygon_as_rings(self.polygon(region_id)?);
        let pieces: Vec<AreaPiece> = as_rings(&clip(&region, &ring_as_rings(p.ring()))?)
            .map(|polygon| AreaPiece { polygon, region_id })
            .collect();
        if pieces.is_empty() {
            return Err(Error::InvalidValue(format!(
                "Area does not intersect region {}",
                id_and_name(region_id, self.region_name(region_id))
            )));
        }
        Ok(pieces)
    }

    // -- Viewer API ------------------------------------------------------------------------------

    /// Vertex coordinates (x, y, z), indexable 0..n-1.
    pub fn vertices(&self) -> &[Point3] {
        self.mesh.points()
    }

    /// Triangles as vertex-index triples, matching the order of the region map in
    /// [`Self::region_split`].
    pub fn triangles(&self) -> Vec<[usize; 3]> {
        self.mesh
            .faces()
            .map(|f| self.mesh.face_vertices(f).map(|v| v.index()))
            .collect()
    }
}

impl From<FaceHit> for FaceLocation {
    fn from(hit: FaceHit) -> Self {
        Self {
            face: FaceId(hit.face),
            point: hit.point,
        }
    }
}

fn unknown_region(region_id: RegionId) -> Error {
    Error::NotFound(format!("Unknown region ID {region_id}"))
}
