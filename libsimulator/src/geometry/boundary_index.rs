// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{cmp::Ordering, fmt::Debug};

use cgal_glue::visibility::{Scene, Seam, Segment, WallPart, visible_wall_parts};

use crate::{
    error::{Error, Result},
    geometry::{Location, RegionId, RegionSplit, segment_grid::SegmentGrid},
    kernel::Point,
    line_segment::LineSegment,
    mathematics::{max, min},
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
        Ok(self.regions[loc.region().0]
            .line_segments_in_distance_to(maximum_distance, loc.xy())
            .collect())
    }
}

/// One region of a [`RegionGraph`].
#[derive(Clone, Debug)]
pub struct RegionNode {
    pub walls: SegmentGrid,
    /// The seams of the region, each with the id of the region it leads into. Seams are stored once
    /// per direction.
    pub seams: Vec<(RegionId, LineSegment)>,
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
        let p = loc.xy();
        let scene = collect_candidates(&self.graph, p, maximum_distance);
        // The answer only ever holds pieces of candidate walls; seams alone open onto nothing that
        // could be reported. With no wall in the disc the visibility work has nothing to find.
        if scene.walls.is_empty() {
            return Ok(Vec::new());
        }
        let parts = visible_wall_parts(&scene, [p.x, p.y], loc.region().0, maximum_distance)?;

        // One stretch of wall can arrive here in several pieces that touch -- split where the box
        // happened to cross the wall, or seen through two windows whose views meet on it -- so the
        // assembly fuses them before clipping.
        Ok(assemble_answer(&scene, p, maximum_distance, parts))
    }
}

/// Shorter than this a clipped piece is an artefact of the clip, not something an agent can see, let
/// alone be pushed away from.
const MIN_PART_LENGTH: f64 = 1e-9;

/// How close to an end of a wall, as a fraction of its length, a cut has to land to count as being
/// that end. On anything of a building's size this is well under a micrometre.
const SNAP_EPS: f64 = 1e-9;

/// Collects the walls and seams `radius` around `p`, region by region.
///
/// Walls are pooled into one flat vector so that an index into it identifies a wall for the rest of
/// the query. Identity is per region and not per segment value: where a surface folds, two regions
/// can carry walls that fall on the exact same (x, y) segment, and the two are still different walls
/// with different things in front of them.
///
/// The pruning is exact and not a first cut that something later has to make up for: every point the
/// answer may contain lies within `radius` of `p`, and whether such a point is seen is settled by
/// what the straight line from `p` to it crosses -- a line that never leaves the disc. Geometry with
/// no point in the disc can therefore neither be reported nor hide anything that is.
fn collect_candidates(graph: &RegionGraph, p: Point, radius: f64) -> Scene {
    let as_segment = |s: LineSegment| Segment {
        x1: s.p1.x,
        y1: s.p1.y,
        x2: s.p2.x,
        y2: s.p2.y,
    };
    let mut scene = Scene::default();
    scene.wall_ends.reserve(graph.len());
    scene.seam_ends.reserve(graph.len());
    for region in graph {
        let walls = region.walls.line_segments_in_distance_to(radius, p);
        scene.walls.extend(walls.map(as_segment));
        scene.wall_ends.push(scene.walls.len());

        let seams = region.seams.iter().filter(|(_, s)| s.dist_to(p) <= radius);
        scene.seams.extend(seams.map(|&(neighbor, s)| Seam {
            segment: as_segment(s),
            neighbor: neighbor.0,
        }));
        scene.seam_ends.push(scene.seams.len());
    }
    scene
}

/// A parameter within rounding distance of an end of a segment, snapped to that end.
///
/// A cut that close was made by geometry running through the segment's own endpoint, and re-deriving
/// that endpoint from an angle, or from a disc, must not be allowed to move it.
fn snap_to_end(s: f64) -> f64 {
    if s < SNAP_EPS {
        0.0
    } else if s > 1.0 - SNAP_EPS {
        1.0
    } else {
        s
    }
}

/// Where `x` sits along `ls`, as the parameter of its projection onto it.
fn parameter_along(ls: LineSegment, x: Point) -> f64 {
    let along = ls.p2 - ls.p1;
    (x - ls.p1).scalar_product(along) / along.scalar_product(along)
}

/// The part of `ls` between the two parameters, or nothing when that is empty or too short to mean
/// anything.
fn sub_segment(ls: LineSegment, from: f64, to: f64) -> Option<LineSegment> {
    let along = ls.p2 - ls.p1;
    if to <= from || (to - from) * along.norm() < MIN_PART_LENGTH {
        return None;
    }
    // An untouched end stays the endpoint it was, rather than an arithmetic re-derivation of it: a
    // wall seen whole should come back as itself.
    let at = |s: f64| {
        if s <= 0.0 {
            ls.p1
        } else if s >= 1.0 {
            ls.p2
        } else {
            ls.p1 + along * s
        }
    };
    Some(LineSegment::new(at(from), at(to)))
}

/// The part of `ls` inside the closed disc, or nothing if it does not reach into it.
fn clip_to_disc(ls: LineSegment, center: Point, radius: f64) -> Option<LineSegment> {
    let along = ls.p2 - ls.p1;
    let to_start = ls.p1 - center;
    let a = along.scalar_product(along);
    if a <= 0.0 {
        return None;
    }
    let b = 2.0 * to_start.scalar_product(along);
    let c = to_start.scalar_product(to_start) - radius * radius;
    let discriminant = b * b - 4.0 * a * c;
    if discriminant < 0.0 {
        // The supporting line misses the circle, so no point of the segment is inside it either:
        // anything reaching in would have to cross the circle to get there.
        return None;
    }
    let root = discriminant.sqrt();
    sub_segment(
        ls,
        max(0.0, (-b - root) / (2.0 * a)),
        min(1.0, (-b + root) / (2.0 * a)),
    )
}

/// Turns what the portal recursion found -- the stretches of the walls that were seen, as parameters
/// along the wall -- into the answer `query()` promises: the visible pieces themselves.
///
/// One stretch of wall can arrive in several pieces that touch: split where the recursion's own
/// bookkeeping happened to cut the wall, or seen through two windows whose views meet on it. Touching
/// intervals are fused before clipping, so each piece that leaves here is maximal. A cut within
/// rounding distance of an end of the wall is that end: re-deriving an endpoint from the recursion's
/// arithmetic must not move it.
fn assemble_answer(
    scene: &Scene,
    p: Point,
    maximum_distance: f64,
    mut parts: Vec<WallPart>,
) -> Vec<LineSegment> {
    let order = |a: f64, b: f64| a.partial_cmp(&b).unwrap_or(Ordering::Equal);
    parts.sort_unstable_by(|a, b| {
        a.wall
            .cmp(&b.wall)
            .then(order(a.from, b.from))
            .then(order(a.to, b.to))
    });

    let mut result: Vec<LineSegment> = Vec::new();
    for intervals in parts.chunk_by(|a, b| a.wall == b.wall) {
        let Segment { x1, y1, x2, y2 } = scene.walls[intervals[0].wall];
        let wall = LineSegment::new(Point::new(x1, y1), Point::new(x2, y2));
        // The disc is cut against the WHOLE wall, not against each piece: where the disc only grazes
        // a wall the cut is decided by the last bits of a discriminant, and feeding it re-derived
        // piece endpoints turns the same tangency into an answer a few nanometres long.
        let Some(within_disc) = clip_to_disc(wall, p, maximum_distance) else {
            continue;
        };
        let disc_from = parameter_along(wall, within_disc.p1);
        let disc_to = parameter_along(wall, within_disc.p2);
        let mut intervals = intervals.iter().peekable();
        while let Some(&WallPart { from, mut to, .. }) = intervals.next() {
            while let Some(touching) = intervals.next_if(|next| next.from <= to + SNAP_EPS) {
                to = max(to, touching.to);
            }
            let part = sub_segment(
                wall,
                snap_to_end(max(from, disc_from)),
                snap_to_end(min(to, disc_to)),
            );
            // Where the surface folds, two regions can carry walls on the same (x, y) segment, and
            // nothing says the mesh stored them the same way round: two candidates, one answer.
            let is_new = |part: &LineSegment| {
                let reversed = LineSegment::new(part.p2, part.p1);
                !result.contains(part) && !result.contains(&reversed)
            };
            if let Some(part) = part.filter(is_new) {
                result.push(part);
            }
        }
    }
    result
}

/// A face at the edge `e` and its halfedge there.
pub fn incident_face_and_halfedge(mesh: &SurfaceMesh, e: EdgeId) -> Result<(FaceId, HalfedgeId)> {
    [e.halfedge(0), e.halfedge(1)]
        .into_iter()
        .find_map(|h| Some((mesh.face(h)?, h)))
        .ok_or_else(|| Error::Internal("Input mesh contains edges without incident faces.".into()))
}

pub fn create_per_region_segment_grids(
    mesh: &SurfaceMesh,
    region_split: &RegionSplit,
) -> Result<Vec<SegmentGrid>> {
    let mut walls = vec![Vec::new(); region_split.count];
    for edge in mesh.edges().filter(|&e| mesh.is_border_edge(e)) {
        let (face, halfedge) = incident_face_and_halfedge(mesh, edge)?;
        walls[region_split.region[face.index()].0].push(segment_xy(mesh, halfedge));
    }
    Ok(walls.into_iter().map(SegmentGrid::new).collect())
}

pub fn create_region_graph(mesh: &SurfaceMesh, region_split: &RegionSplit) -> Result<RegionGraph> {
    let mut graph: RegionGraph = create_per_region_segment_grids(mesh, region_split)?
        .into_iter()
        .map(|walls| RegionNode {
            walls,
            seams: Vec::new(),
        })
        .collect();

    let region_of = |h| mesh.face(h).map(|f| region_split.region[f.index()]);
    for edge in mesh.edges() {
        let halfedge = edge.halfedge(0);
        let (Some(left), Some(right)) = (region_of(halfedge), region_of(halfedge.opposite()))
        else {
            continue; // a wall
        };
        if left != right {
            let seam = segment_xy(mesh, halfedge);
            graph[left.0].seams.push((right, seam));
            graph[right.0]
                .seams
                .push((left, LineSegment::new(seam.p2, seam.p1)));
        }
    }
    Ok(graph)
}

/// The halfedge projected onto the XY plane.
fn segment_xy(mesh: &SurfaceMesh, h: HalfedgeId) -> LineSegment {
    LineSegment::new(mesh.point_xy(mesh.source(h)), mesh.point_xy(mesh.target(h)))
}
