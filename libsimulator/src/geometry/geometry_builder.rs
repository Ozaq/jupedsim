// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use cgal_glue::{
    SurfaceBuilder,
    polygon::{PolygonContact, Rings, RingsCheck, contact, make_valid},
    triangulation::triangulate,
};

use super::{
    Region2d, RegionGraph2d, RegionId, RegionSplit, RingEdge,
    rings::{as_polygon, polygon_as_rings},
    validation::{
        DisplayPoint, find_clearance_violation, find_edge_clearance_violation, is_walkable_normal,
        validate_mesh,
    },
};
use crate::{
    aabb::Aabb,
    error::{Error, Result},
    fmt::FmtDouble,
    geometry::Geometry,
    id_and_name::id_and_name,
    kernel::{Point, Point3, onto_xy},
    line_segment::LineSegment,
    polygon::{PolyWithHoles, is_simple, reverse_orientation, ring_orientation},
    predicates::Orientation,
    surface_mesh::SurfaceMesh,
};

/// Assembles the walkable area of a simulation and creates the [`Geometry`] from it.
///
/// Flat regions (floors) are added with [`Self::add_region`] and joined by inclined connectors
/// (stairs, ramps) with [`Self::connect_regions`]. Each call validates its own input right away;
/// [`Self::build`] validates what needs all regions at once and creates the geometry. After a
/// successful `build()`, the builder cannot be used any more. Regions cannot be removed.
///
/// Every stored vertex is an input double; the builder never constructs a point, and connectors
/// reuse the vertices of the regions they join. Predicates on them are exact. Algorithms that
/// construct new points and test them again (Boolean set operations, sweeps, arrangements) run with
/// CGAL's exact constructions, as inexact ones may crash or give wrong answers there.
#[derive(Clone, Debug, Default)]
pub struct GeometryBuilder {
    global_vertices: Vec<Point3>,
    regions: Vec<Region>,
    built: bool,
}

#[derive(Clone, Debug)]
struct Region {
    /// Boundary (index 0) + holes as indices into the global vertices.
    polygons: Vec<Vec<usize>>,
    /// `None` for connectors, which are inclined instead of flat.
    height: Option<f64>,
    /// Polygons projected to x/y.
    poly_with_holes: PolyWithHoles,
    /// Empty if the region has no name.
    name: String,
    /// The regions connected to this one, in the order they were, each with the global vertex ids
    /// of the shared edge.
    seams: Vec<(RegionId, [usize; 2])>,
}

impl Region {
    /// Connectors may not be connected again.
    fn is_connectable(&self) -> bool {
        self.height.is_some()
    }
}

/// Minimum distance in meters between the walls of a region or connector, and between any two
/// vertices of the geometry in 3D.
const MIN_CLEARANCE: f64 = 0.025;
/// Largest absolute coordinate or height in meters, to avoid a loss in precision.
const MAX_COORDINATE: f64 = 1e5;
/// Sine of the largest angle between the seams of a connector between two heights
/// (about 0.01 degrees, i.e. 1.7 mm over 10 m).
const MAX_SEAM_ANGLE_SINE: f64 = 1.75e-4;
/// Heights closer than this in meters count as the same height, so that float noise like
/// 0.1 + 0.2 != 0.3 neither lets floors overlap nor tilts a flat connector.
const HEIGHT_TOLERANCE: f64 = 1e-6;
/// Smallest height difference in meters between floors above each other.
const MIN_HEADROOM: f64 = 1.5;

impl GeometryBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a flat region and returns its id. The rings of `polygon` may wind either way.
    /// `name` is unique among the regions and connectors of the geometry, unless empty, which means
    /// no name.
    pub fn add_region(
        &mut self,
        polygon: &PolyWithHoles,
        height: f64,
        name: &str,
    ) -> Result<RegionId> {
        self.fail_if_built()?;
        self.fail_if_name_used(name)?;
        if !height.is_finite() || height.abs() > MAX_COORDINATE {
            return Err(Error::InvalidValue(format!(
                "Region height must be finite and at most {} m in magnitude",
                FmtDouble(MAX_COORDINATE)
            )));
        }
        // Checked up front: CGAL's predicates are not guarded against non-finite or huge values, and
        // some of them crash instead of failing.
        let is_valid_coordinate = |c: f64| c.is_finite() && c.abs() <= MAX_COORDINATE;
        if !polygon
            .vertices()
            .all(|p| is_valid_coordinate(p.x) && is_valid_coordinate(p.y))
        {
            return Err(Error::InvalidValue(format!(
                "Region coordinates must be finite and at most {} m in magnitude",
                FmtDouble(MAX_COORDINATE)
            )));
        }

        // The coordinates are checked above; this only makes any remaining CGAL error a problem with
        // the input.
        let poly_with_holes = self
            .checked_floor(polygon, height)
            .map_err(|error| match error {
                Error::External(error) => Error::InvalidValue(error.to_string()),
                error => error,
            })?;

        let mut polygons = Vec::with_capacity(poly_with_holes.holes.len() + 1);
        for ring in poly_with_holes.rings() {
            let first = self.global_vertices.len();
            self.global_vertices
                .extend(
                    ring.iter()
                        .map(|&Point { x, y }| Point3 { x, y, z: height }),
                );
            polygons.push((first..self.global_vertices.len()).collect());
        }
        self.regions.push(Region {
            polygons,
            height: Some(height),
            poly_with_holes,
            name: name.to_owned(),
            seams: Vec::new(),
        });
        Ok(RegionId(self.regions.len() - 1))
    }

    /// Adds a connector from an edge of one region to an edge of another and returns its id. For
    /// `name` see [`Self::add_region`].
    pub fn connect_regions(
        &mut self,
        from_region: RegionId,
        from: LineSegment,
        to_region: RegionId,
        to: LineSegment,
        name: &str,
    ) -> Result<RegionId> {
        self.fail_if_built()?;
        self.fail_if_name_used(name)?;
        self.check_connectable(from_region, "fromRegion")?;
        self.check_connectable(to_region, "toRegion")?;
        if from_region == to_region {
            return Err(Error::InvalidValue(
                "fromRegion and toRegion may not be the same region.".into(),
            ));
        }

        // Seams in ring order, i.e. with their region to the left. The connector lies to the right
        // of both, so a valid connector is counterclockwise as {b, a, d, c}.
        let [a, b] = self.find_edge(from_region, from)?;
        let [c, d] = self.find_edge(to_region, to)?;
        // A seam carries one connector at most: a second one would make the mesh non-manifold.
        for (_, seam) in self.regions.iter().flat_map(|region| &region.seams) {
            let is_same_seam = |u, v| *seam == [u, v] || *seam == [v, u];
            for (edge, region, is_connected) in [
                (from, from_region, is_same_seam(a, b)),
                (to, to_region, is_same_seam(c, d)),
            ] {
                if is_connected {
                    return Err(Error::InvalidValue(format!(
                        "{edge} of region {} is already connected.",
                        self.region_id_and_name(region)
                    )));
                }
            }
        }

        let connector_polygon = [b, a, d, c];
        let poly_with_holes =
            checked_connector(connector_polygon.map(|id| self.global_vertices[id]))?;

        let connector_region = RegionId(self.regions.len());
        self.regions.push(Region {
            polygons: vec![connector_polygon.to_vec()],
            height: None,
            poly_with_holes,
            name: name.to_owned(),
            seams: vec![(to_region, [c, d])],
        });
        self.regions[from_region.0]
            .seams
            .push((connector_region, [a, b]));
        Ok(connector_region)
    }

    /// Creates the geometry from the regions and connections added so far. After success, the
    /// builder cannot be used any more; after an error, it is left unchanged.
    /// Validates what needs the whole input: all vertices need a clearance of `MIN_CLEARANCE`, and
    /// the resulting surface must be walkable, free of faces passing through each other and
    /// connected.
    /// Fails if the input does not form a valid geometry.
    pub fn build(&mut self) -> Result<Arc<Geometry>> {
        self.fail_if_built()?;
        if self.regions.is_empty() {
            return Err(Error::Simulation("No Geometry defined.".into()));
        }

        if let Some((p, q)) =
            find_clearance_violation(self.global_vertices.iter().copied(), MIN_CLEARANCE)?
        {
            return Err(Error::InvalidValue(format!(
                "Vertices {} and {} are closer than {clearance} m: all vertices of the geometry \
                 need a clearance of {clearance} m.",
                DisplayPoint(p),
                DisplayPoint(q),
                clearance = FmtDouble(MIN_CLEARANCE),
            )));
        }

        let mut builder = SurfaceBuilder::new();
        let mut face_regions = Vec::new();
        // Per global vertex. Vertices are added in the order the triangles need them.
        let mut mesh_vertices = vec![None; self.global_vertices.len()];
        for (region_id, region) in self.regions_by_id() {
            // Already checked within add_region and connect_regions - but kept for safety.
            let triangles = self.triangulated(region)?.ok_or_else(|| {
                Error::Internal(format!(
                    "Region {} has self-intersecting boundaries.",
                    self.region_id_and_name(region_id)
                ))
            })?;
            for triangle in triangles {
                let mut corners = [0; 3];
                for (corner, id) in corners.iter_mut().zip(triangle) {
                    *corner = match mesh_vertices[id] {
                        Some(vertex) => vertex,
                        None => {
                            let vertex = builder.add_vertex(self.global_vertices[id])?;
                            *mesh_vertices[id].insert(vertex)
                        }
                    };
                }
                let Some(face) = builder.add_face(corners)? else {
                    return Err(Error::InvalidValue(format!(
                        "Region {} does not fit to a walkable surface, check its connectors.",
                        self.region_id_and_name(region_id)
                    )));
                };
                if face_regions.len() != face as usize {
                    return Err(Error::Internal(format!(
                        "Added face id {face} does not match expected id {}",
                        face_regions.len()
                    )));
                }
                face_regions.push(region_id);
            }
        }
        let surface = builder.build()?;

        // Regions and connectors are counterclockwise, so every face points upwards in exact
        // arithmetic. A face whose double normal does not is degenerate, e.g. a corner within
        // rounding distance of the opposite edge. The clearance checks rule this out for the input;
        // this checks what the triangulation made of it.
        let mesh = SurfaceMesh::new(&surface)?;
        for face in mesh.faces() {
            let [_, _, z] = mesh.face_normal(face);
            if z <= 0.0 {
                return Err(Error::InvalidValue(format!(
                    "Region {} has a vertex (almost) on one of its edges; move it at least {} m \
                     away.",
                    self.region_id_and_name(face_regions[face.index()]),
                    FmtDouble(MIN_CLEARANCE)
                )));
            }
        }
        validate_mesh(&surface, Some(&face_regions))?;

        let geometry = Geometry::from_parts(
            surface,
            RegionSplit {
                region: face_regions,
                count: self.regions.len(),
            },
            Some(self.region_graph_2d()?),
            self.regions.iter().map(|r| r.name.clone()).collect(),
        )?;
        self.built = true;
        Ok(geometry)
    }

    /// Checks a new floor. Gives its polygon with the rings in the right direction.
    fn checked_floor(&self, polygon: &PolyWithHoles, height: f64) -> Result<PolyWithHoles> {
        let mut rings = polygon_as_rings(polygon);
        match make_valid(&mut rings)? {
            RingsCheck::Valid => {}
            RingsCheck::RingNotSimple => {
                return Err(Error::InvalidValue(
                    "Invalid polygon provided to add_region: every ring needs at least 3 vertices \
                     and must not intersect itself."
                        .into(),
                ));
            }
            _ => {
                return Err(Error::InvalidValue(
                    "Holes must lie strictly inside the boundary and must neither overlap nor \
                     touch each other."
                        .into(),
                ));
            }
        }
        let poly_with_holes = as_polygon(&rings);
        if let Some(too_close) = find_edge_clearance_violation(&poly_with_holes, MIN_CLEARANCE)? {
            return Err(Error::InvalidValue(format!(
                "Walls of the region come closer than {} m to each other at {too_close}.",
                FmtDouble(MIN_CLEARANCE)
            )));
        }
        self.check_against_floors(&poly_with_holes, &rings, height)?;
        Ok(poly_with_holes)
    }

    /// Fails if the new floor, given as polygon and as `rings`, overlaps or touches one at the same
    /// height, or lies less than [`MIN_HEADROOM`] above or below one.
    fn check_against_floors(
        &self,
        poly_with_holes: &PolyWithHoles,
        rings: &Rings,
        height: f64,
    ) -> Result<()> {
        let bounds = Aabb::from_points(poly_with_holes.outer.iter().copied())?;
        for (region_id, region) in self.regions_by_id() {
            let Some(region_height) = region.height else {
                continue;
            };
            let height_difference = (region_height - height).abs();
            if height_difference >= MIN_HEADROOM {
                continue;
            }
            let region_bounds = Aabb::from_points(region.poly_with_holes.outer.iter().copied())?;
            if !bounds.overlap(&region_bounds) {
                continue;
            }
            let contact = contact(&polygon_as_rings(&region.poly_with_holes), rings)?;
            let region = || self.region_id_and_name(region_id);
            let is_same_height = height_difference <= HEIGHT_TOLERANCE;
            let problem = match contact {
                PolygonContact::Overlapping if is_same_height => {
                    format!("New region overlaps with region {}.", region())
                }
                PolygonContact::Touching if is_same_height => {
                    format!("New region touches region {}.", region())
                }
                PolygonContact::Overlapping => format!(
                    "New region overlaps region {} with only {} m between them; regions above each \
                     other need a headroom of {} m.",
                    region(),
                    FmtDouble(height_difference),
                    FmtDouble(MIN_HEADROOM)
                ),
                PolygonContact::Touching | PolygonContact::Apart => continue,
            };
            return Err(Error::InvalidValue(problem));
        }
        Ok(())
    }

    fn regions_by_id(&self) -> impl Iterator<Item = (RegionId, &Region)> {
        (0..).map(RegionId).zip(&self.regions)
    }

    fn fail_if_built(&self) -> Result<()> {
        if self.built {
            return Err(Error::Simulation(
                "Geometry was already built; create a new GeometryBuilder.".into(),
            ));
        }
        Ok(())
    }

    fn fail_if_name_used(&self, name: &str) -> Result<()> {
        if !name.is_empty() && self.regions.iter().any(|region| region.name == name) {
            return Err(Error::InvalidValue(format!(
                "The region name '{name}' is already used."
            )));
        }
        Ok(())
    }

    fn region_id_and_name(&self, region_id: RegionId) -> String {
        id_and_name(region_id, &self.regions[region_id.0].name)
    }

    fn check_connectable(&self, region_id: RegionId, argument: &str) -> Result<()> {
        let Some(region) = self.regions.get(region_id.0) else {
            return Err(Error::NotFound(format!(
                "Unknown region id used for {argument}: {region_id}"
            )));
        };
        if !region.is_connectable() {
            return Err(Error::InvalidValue(format!(
                "{argument} {} is not connectable",
                self.region_id_and_name(region_id)
            )));
        }
        Ok(())
    }

    /// The global vertex ids of an edge of a region, in ring order.
    fn find_edge(&self, region_id: RegionId, edge: LineSegment) -> Result<[usize; 2]> {
        // No need to compare z as regions by design cannot overlap in xy within a single region.
        let matches = |vertex_id: usize, p: Point| {
            (onto_xy(self.global_vertices[vertex_id]) - p).is_zero_length()
        };
        self.regions[region_id.0]
            .polygons
            .iter()
            .flat_map(|ring| successive_pairs(ring))
            // Ring order, whichever way round the edge was given: the region lies to its left.
            .find(|&[current, next]| {
                (matches(current, edge.p1) && matches(next, edge.p2))
                    || (matches(current, edge.p2) && matches(next, edge.p1))
            })
            .ok_or_else(|| {
                Error::InvalidValue(format!(
                    "{edge} is not an edge of region {}.",
                    self.region_id_and_name(region_id)
                ))
            })
    }

    /// The triangles of one region (boundary + holes) as triples of global vertex ids, or nothing
    /// when its rings intersect each other.
    ///
    /// They are counterclockwise in 2D, so there is no need to check the order of the points of
    /// connectors.
    fn triangulated(&self, region: &Region) -> Result<Option<Vec<[usize; 3]>>> {
        let rings: Rings = region
            .polygons
            .iter()
            .map(|ring| {
                ring.iter().map(|&id| {
                    let p = self.global_vertices[id];
                    [p.x, p.y]
                })
            })
            .collect();
        let ids = region.polygons.concat();
        let triangles = triangulate(&rings)?;
        Ok(triangles.map(|triangles| {
            triangles
                .into_iter()
                .map(|corners| corners.map(|corner| ids[corner as usize]))
                .collect()
        }))
    }

    fn region_graph_2d(&self) -> Result<RegionGraph2d> {
        let mut graph: RegionGraph2d = self
            .regions
            .iter()
            .map(|region| Region2d {
                polygon: region.poly_with_holes.clone(),
                seams: Vec::new(),
            })
            .collect();
        for (from, region) in self.regions_by_id() {
            for &(to, seam) in &region.seams {
                let [a, b] = seam.map(|id| onto_xy(self.global_vertices[id]));
                for (region, neighbor) in [(from, to), (to, from)] {
                    let edge = find_seam_edge(&graph[region.0].polygon, a, b)?;
                    graph[region.0].seams.push((neighbor, edge));
                }
            }
        }
        Ok(graph)
    }
}

/// Every element with its successor, the last one with the first one.
fn successive_pairs<T: Copy>(ring: &[T]) -> impl Iterator<Item = [T; 2]> {
    ring.iter()
        .zip(ring.iter().cycle().skip(1))
        .map(|(&current, &next)| [current, next])
}

/// Checks a connector, given by its corners: those of the seam it starts from, against the direction
/// of its region, then those of the one it leads to. Gives its polygon in 2D.
fn checked_connector(corners: [Point3; 4]) -> Result<PolyWithHoles> {
    let corners_2d = corners.map(onto_xy);
    if !is_simple(&corners_2d)? {
        return Err(Error::InvalidValue(
            "Connector is no simple polygon in 2D.".into(),
        ));
    }
    let mut outer = corners_2d.to_vec();
    if ring_orientation(&outer) != Orientation::Counterclockwise {
        reverse_orientation(&mut outer);
    }
    let poly_with_holes = PolyWithHoles {
        outer,
        holes: Vec::new(),
    };
    if let Some(too_close) = find_edge_clearance_violation(&poly_with_holes, MIN_CLEARANCE)? {
        return Err(Error::InvalidValue(format!(
            "Walls of the connector come closer than {} m to each other at {too_close}.",
            FmtDouble(MIN_CLEARANCE)
        )));
    }

    // Both seams are horizontal. On one height (up to HEIGHT_TOLERANCE) the connector is flat;
    // between two heights it is planar only if the seams are parallel, which is checked up to a
    // small angle.
    if (corners[0].z - corners[2].z).abs() > HEIGHT_TOLERANCE {
        let from_direction = corners_2d[1] - corners_2d[0];
        let to_direction = corners_2d[3] - corners_2d[2];
        let sine = from_direction.determinant(to_direction).abs()
            / (from_direction.norm_square() * to_direction.norm_square()).sqrt();
        if sine > MAX_SEAM_ANGLE_SINE {
            return Err(Error::InvalidValue(
                "Connector is not planar: the seams are not parallel.".into(),
            ));
        }
    }

    // Newell's normal over all corners: needs no special case for three collinear corners, which a
    // flat connector may have. Its z component is twice the signed area in 2D, so it is negative
    // exactly when the connector lies on the inner side of both seams.
    let mut normal = [0.0; 3];
    for [p, q] in successive_pairs(&corners) {
        normal[0] += (p.y - q.y) * (p.z + q.z);
        normal[1] += (p.z - q.z) * (p.x + q.x);
        normal[2] += (p.x - q.x) * (p.y + q.y);
    }
    let [x, y, z] = normal;
    if z < 0.0 {
        return Err(Error::InvalidValue(
            "Connector does not lie outside of both regions.".into(),
        ));
    }
    let norm = (x * x + y * y + z * z).sqrt();
    if !is_walkable_normal(normal.map(|c| c / norm)) {
        return Err(Error::InvalidValue("Connector is too steep.".into()));
    }
    Ok(poly_with_holes)
}

fn find_seam_edge(polygon: &PolyWithHoles, a: Point, b: Point) -> Result<RingEdge> {
    polygon
        .rings()
        .enumerate()
        .find_map(|(ring, points)| {
            let index = successive_pairs(points).position(|edge| edge == [a, b] || edge == [b, a]);
            Some(RingEdge {
                ring,
                index: index?,
            })
        })
        .ok_or_else(|| Error::Internal("Seam is not an edge of the region.".into()))
}
