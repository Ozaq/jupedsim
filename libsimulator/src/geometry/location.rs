// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{
    error::{Error, Result},
    fmt::FmtDouble,
    geometry::{FaceLocation, Geometry, GeometryId},
    kernel::{Point, Point3, Vector},
    line_segment::LineSegment,
    predicates::{Orientation, orientation},
    surface_mesh::{FaceId, SurfaceMesh, VertexId},
};

/// A point on the walkable surface: its (x, y) and the region it lies in. z is derived from these
/// and cached.
///
/// Only a [`Geometry`] makes locations, and only for itself. The methods that need it take the same
/// one again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Location {
    geometry_id: GeometryId,
    xy: Point,
    region_id: usize,
    /// Cache; always valid.
    face: FaceId,
    /// Cache.
    z: f64,
}

/// Where a straight walk on the surface ends, see [`Location::walk_on_surface`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Walk {
    Arrived(Location),
    /// The wall in the way.
    Blocked(LineSegment),
}

impl Location {
    pub(super) fn new(
        geometry_id: GeometryId,
        xy: Point,
        region_id: usize,
        face: FaceId,
        z: f64,
    ) -> Self {
        Self {
            geometry_id,
            xy,
            region_id,
            face,
            z,
        }
    }

    /// Horizontal position.
    pub fn xy(&self) -> Point {
        self.xy
    }

    pub fn region(&self) -> usize {
        self.region_id
    }

    pub fn z(&self) -> f64 {
        self.z
    }

    pub fn position_3d(&self) -> Point3 {
        Point3 {
            x: self.xy.x,
            y: self.xy.y,
            z: self.z,
        }
    }

    /// Move on surface along the provided horizontal `xy_direction`.
    /// Fails if the path hits a wall. Then the location is left unchanged.
    pub fn move_on_surface(&mut self, geometry: &Geometry, xy_direction: Vector) -> Result<()> {
        *self = self
            .try_move_on_surface(geometry, xy_direction)?
            .ok_or_else(|| Error::Simulation("move_on_surface(): path hit a wall".to_owned()))?;
        Ok(())
    }

    /// Walk straight along `xy_direction`: the location reached, or the first wall (in xy) the
    /// path crosses. Where the path leaves the walkable area exactly through a corner, that corner
    /// is returned as zero-length segment.
    pub fn walk_on_surface(&self, geometry: &Geometry, xy_direction: Vector) -> Result<Walk> {
        let walk = straight_walk(geometry.mesh(), self.face, self.xy, xy_direction)?;
        Ok(match walk {
            StraightWalk::Arrived(arrival) => Walk::Arrived(Self {
                geometry_id: self.geometry_id,
                xy: self.xy + xy_direction,
                region_id: geometry.region_of(arrival.face),
                face: arrival.face,
                z: arrival.point.z,
            }),
            StraightWalk::Blocked(wall) => Walk::Blocked(wall),
        })
    }

    /// The wall of [`Self::walk_on_surface`], if the path crosses one.
    pub fn wall_along(
        &self,
        geometry: &Geometry,
        xy_direction: Vector,
    ) -> Result<Option<LineSegment>> {
        Ok(match self.walk_on_surface(geometry, xy_direction)? {
            Walk::Arrived(_) => None,
            Walk::Blocked(wall) => Some(wall),
        })
    }

    /// Feasibility variant of [`Self::move_on_surface`]: walk along `xy_direction` and return the
    /// resulting location, or `None` if the straight path leaves the walkable area.
    pub fn try_move_on_surface(
        &self,
        geometry: &Geometry,
        xy_direction: Vector,
    ) -> Result<Option<Self>> {
        Ok(match self.walk_on_surface(geometry, xy_direction)? {
            Walk::Arrived(location) => Some(location),
            Walk::Blocked(_) => None,
        })
    }

    /// Whether walking straight from here arrives where `other` stands.
    pub fn can_walk_straight_to(&self, geometry: &Geometry, other: &Self) -> Result<bool> {
        geometry.no_geometry_between(self, other)
    }

    /// Whether this location was created by `geometry`.
    pub fn belongs_to(&self, geometry: &Geometry) -> bool {
        self.geometry_id == geometry.id()
    }
}

impl Display for Location {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "({}, {}, {}, region={})",
            FmtDouble(self.xy.x),
            FmtDouble(self.xy.y),
            FmtDouble(self.z),
            self.region_id,
        )
    }
}

/// The on-surface 3D point of face `f` at (x,y) `q`. `q` is assumed inside f's (x,y) projection. z is
/// the barycentric blend of the vertices' heights: find q's weights in the projected triangle, then
/// interpolate z.
fn point_on_face(mesh: &SurfaceMesh, f: FaceId, q: Point) -> Point3 {
    let v = mesh.face_vertices(f).map(|v| mesh.point(v));
    let e1x = v[1].x - v[0].x;
    let e1y = v[1].y - v[0].y;
    let e2x = v[2].x - v[0].x;
    let e2y = v[2].y - v[0].y;
    let qx = q.x - v[0].x;
    let qy = q.y - v[0].y;
    let denom = e1x * e2y - e2x * e1y; // 2*signed area; != 0 unless f is vertical
    debug_assert!(denom != 0.0, "FATAL: vertical face in point_on_face()");
    let b1 = (qx * e2y - e2x * qy) / denom;
    let b2 = (e1x * qy - qx * e1y) / denom;
    let z = (1.0 - b1 - b2) * v[0].z + b1 * v[1].z + b2 * v[2].z;
    Point3 { x: q.x, y: q.y, z }
}

/// The face incident to `v` whose xy angular sector contains `direction`. This is needed when
/// walking on the surface crosses a vertex. Ties (direction exactly along an edge) resolve to the
/// first match. `None` when no incident face's sector contains `direction`, i.e. the walkable area is
/// left crossing the vertex `v`.
fn fan_face(mesh: &SurfaceMesh, v: VertexId, direction: Vector) -> Option<FaceId> {
    let vp = mesh.point_xy(v);
    let x = vp + direction; // a point along the direction starting at v
    mesh.halfedges_around_target(mesh.vertex_halfedge(v)?)
        .filter_map(|into_v| Some((into_v, mesh.face(into_v)?)))
        .find(|&(into_v, _)| {
            // For CCW triangle: The face is the one we need if `x` is left (or equal) to the edges
            // touching vertex v.
            let p_prev = mesh.point_xy(mesh.source(into_v));
            let p_next = mesh.point_xy(mesh.target(mesh.next(into_v)));
            orientation(vp, p_next, x) != Orientation::Clockwise
                && orientation(p_prev, vp, x) != Orientation::Clockwise
        })
        .map(|(_, f)| f)
}

/// Where [`straight_walk`] ends.
enum StraightWalk {
    Arrived(FaceLocation),
    /// The wall through which the walkable area is left. Leaving through a mesh vertex reports that
    /// vertex as a zero-length wall.
    Blocked(LineSegment),
}

/// Exact straight walk from `from` along `direction` across `mesh` to the target `from + direction`
/// starting in `start_face`. Advances face by face through the xy-projected triangulation. Steps may
/// be arbitrarily long (cost O(crossed faces)). Requires that faces are CCW in the xy projection.
fn straight_walk(
    mesh: &SurfaceMesh,
    start_face: FaceId,
    from: Point,
    direction: Vector,
) -> Result<StraightWalk> {
    let to = from + direction; // the fixed target, formed once

    let mut f = start_face;

    // A straight segment visits each face at most once, plus one possible non-advancing iteration
    // when starting on a vertex (fanning back to the start face); exceeding that means a
    // predicate/topology inconsistency. This is just a safeguard and should never happen.
    let max_steps = mesh.face_count() + 2;
    // Store last vertex if face is entered by vertex. This vertex has to be excluded from the next
    // "hits vertex" test to avoid a potential infinite loop.
    // Note: We never need to reset this as the vertex is bound to the current triangle so that we
    //       never skip a "vertex of interest".
    let mut last_crossed_vertex = None;
    for _ in 0..max_steps {
        // The halfedges of the face, each with its source and target.
        let halfedges = {
            let first = mesh.face_halfedge(f);
            let second = mesh.next(first);
            [first, second, mesh.next(second)]
        };
        let vertices = halfedges.map(|h| mesh.target(h));
        let [p0, p1, p2] = vertices.map(|v| mesh.point_xy(v));
        let edges = [(p2, p0), (p0, p1), (p1, p2)];

        // 'to' is covered by face f (interior or on its boundary) iff it is not strictly to the
        // RIGHT of any of f's CCW directed edges.
        if edges
            .iter()
            .all(|&(a, b)| orientation(a, b, to) != Orientation::Clockwise)
        {
            // Done: target is inside the triangle
            return Ok(StraightWalk::Arrived(FaceLocation {
                face: f,
                point: point_on_face(mesh, f, to),
            }));
        }

        // 'to' lies outside f -> find the forward exit across f's boundary.
        // (1) Hits Vertex: the ray passes exactly through current triangle's vertex.
        //     `>0` means that the vertex is "in front" of us, not behind.
        //     With `>= 0` it also catches a start exactly on a vertex.
        let sides = [p0, p1, p2].map(|p| orientation(from, to, p));
        let hit = (0..3).find(|&i| {
            Some(vertices[i]) != last_crossed_vertex
                && sides[i] == Orientation::Collinear
                && (edges[i].1 - from).scalar_product(direction) >= 0.0
        });
        if let Some(i) = hit {
            let Some(next) = fan_face(mesh, vertices[i], direction) else {
                // Left the walkable area crossing this vertex.
                let corner = edges[i].1;
                return Ok(StraightWalk::Blocked(LineSegment::new(corner, corner)));
            };
            last_crossed_vertex = Some(vertices[i]);
            f = next;
            continue;
        }

        // (2) Edge crossing: the forward exit edge has its source strictly RIGHT and its target
        //     strictly LEFT of the directed line from->to.
        let exit = (0..3).find(|&i| {
            sides[(i + 2) % 3] == Orientation::Clockwise
                && sides[i] == Orientation::Counterclockwise
        });
        let Some(exit) = exit else {
            // Purely defensive safeguard - should not be possible by mesh construction/validation.
            return Err(Error::Internal(
                "straight_walk(): no forward exit found (mesh/predicate inconsistency)".into(),
            ));
        };
        let Some(neighbor) = mesh.face(halfedges[exit].opposite()) else {
            // Exit edge is a border edge: the path leaves the walkable area.
            let (a, b) = edges[exit];
            return Ok(StraightWalk::Blocked(LineSegment::new(a, b)));
        };
        f = neighbor;
    }
    Err(Error::Internal(
        "straight_walk(): did not converge (mesh/predicate inconsistency)".into(),
    ))
}
