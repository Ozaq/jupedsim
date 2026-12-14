// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    collections::{BTreeMap, btree_map::Entry},
    sync::{Arc, Mutex, PoisonError},
};

use cgal_glue::{
    ShortestPathTree,
    shortest_path::{PathPoint, Simplex},
};

use crate::{
    error::{Error, Result},
    fmt::FmtDouble,
    geometry::{Geometry, Location},
    kernel::{Point3, Vector, onto_xy},
    mathematics::{clamp, min},
    surface_mesh::{HalfedgeId, SurfaceMesh, VertexId},
};

/// Point-to-point shortest paths along the surface.
///
/// The sequence trees of the targets are kept: building one takes 20 times as long as finding a path
/// with it in a room with a few pillars, and thousands of times as long in a large building. Whoever
/// asks for paths again and again calls [`Self::forget_unused_targets`] in between.
pub struct SurfaceMeshShortestPathRoutingEngine {
    geometry: Arc<Geometry>,
    wall_clearance: f64,
    /// By the coordinates of the target, as bits. Never locked: a tree may not be used by several
    /// threads at once, and the mutex lets the compiler see that it is not.
    trees: Mutex<BTreeMap<[u64; 3], KnownTree>>,
}

struct KnownTree {
    tree: ShortestPathTree,
    /// Since [`SurfaceMeshShortestPathRoutingEngine::forget_unused_targets`] was called.
    used: bool,
}

/// Without the trees, which cannot be copied. They only save time.
impl Clone for SurfaceMeshShortestPathRoutingEngine {
    fn clone(&self) -> Self {
        Self {
            geometry: Arc::clone(&self.geometry),
            wall_clearance: self.wall_clearance,
            trees: Mutex::default(),
        }
    }
}

/// A point of a path.
#[derive(Clone, Copy, Debug)]
struct Step {
    point: Point3,
    /// Unit vector off a wall corner, zero where there is no corner.
    into_the_open: Vector,
}

impl SurfaceMeshShortestPathRoutingEngine {
    pub const DEFAULT_WALL_CLEARANCE: f64 = 0.2;

    /// How many faces the meshes of all trees that are kept may have together. With 2 to 6 kB per face,
    /// the trees take 300 MB at most. If there are too many, all are built again.
    const MAX_FACES_IN_TREES: usize = 50_000;

    /// `wall_clearance`: how far a route is held off the wall corners it turns on.
    pub fn new(geometry: Arc<Geometry>, wall_clearance: f64) -> Result<Self> {
        if wall_clearance < 0.0 {
            return Err(Error::InvalidValue(format!(
                "Wall clearance cannot be negative, got {}.",
                FmtDouble(wall_clearance)
            )));
        }
        Ok(Self {
            geometry,
            wall_clearance,
            trees: Mutex::default(),
        })
    }

    /// True iff `location` projects onto the walkable surface.
    pub fn is_valid_location(&self, location: Point3) -> Result<bool> {
        self.geometry.is_valid_location(location)
    }

    /// Compute the shortest path from `source` to `target`, held off wall corners by the engine's
    /// wall clearance. Includes `source` as first and `target` as last element.
    pub fn get_shortest_path(&mut self, source: Point3, target: Point3) -> Result<Vec<Point3>> {
        self.trace(source, target)?
            .into_iter()
            .map(|step| self.held_off_the_wall(step))
            .collect()
    }

    /// Unit vector from `from` along the route to `to`, projected to x/y. Zero once `from` has
    /// reached `to`.
    pub fn get_orientation(&mut self, from: &Location, to: &Location) -> Result<Vector> {
        let here = onto_xy(from.position_3d());
        // CGAL sets a point wherever the way crosses a triangle edge: head for the first one "far
        // enough" away.
        for step in self.trace(from.position_3d(), to.position_3d())? {
            let towards = onto_xy(self.held_off_the_wall(step)?) - here;
            if !towards.is_zero_length() {
                return Ok(towards.normalized());
            }
        }
        // The way heads for where it already is: nowhere left to go.
        Ok(Vector::ZERO)
    }

    pub fn wall_clearance(&self) -> f64 {
        self.wall_clearance
    }

    /// Frees the memory for targets nobody asked for since the last call.
    pub fn forget_unused_targets(&mut self) {
        let trees = self.trees.get_mut();
        let trees = trees.unwrap_or_else(PoisonError::into_inner);
        trees.retain(|_, known| std::mem::take(&mut known.used));
    }

    fn trace(&mut self, source: Point3, target: Point3) -> Result<Vec<Step>> {
        let source = on_surface(&self.geometry, source, "source")?;
        let key = [target.x, target.y, target.z].map(f64::to_bits);
        let trees = self.trees.get_mut();
        let trees = trees.unwrap_or_else(PoisonError::into_inner);
        let faces = (trees.len() + 1) * self.geometry.mesh().face_count();
        if faces > Self::MAX_FACES_IN_TREES && !trees.contains_key(&key) {
            trees.clear();
        }
        let KnownTree { tree, used } = match trees.entry(key) {
            Entry::Occupied(known) => known.into_mut(),
            Entry::Vacant(unknown) => {
                let below = on_surface(&self.geometry, target, "target")?;
                let tree = ShortestPathTree::new(self.geometry.surface(), below)?;
                unknown.insert(KnownTree { tree, used: true })
            }
        };
        *used = true;

        let mesh = self.geometry.mesh();
        let path = tree.trace(source)?;
        path.into_iter()
            .map(
                |PathPoint {
                     on,
                     index,
                     t,
                     point,
                 }| {
                    Ok(match on {
                        Simplex::Halfedge => {
                            let t =
                                held_off_the_walls(mesh, HalfedgeId(index), t, self.wall_clearance);
                            Step {
                                point: tree.point_on_halfedge(index, t)?,
                                into_the_open: Vector::ZERO,
                            }
                        }
                        Simplex::Vertex => Step {
                            point,
                            into_the_open: out_of_the_corner(mesh, VertexId(index)),
                        },
                        _ => Step {
                            point,
                            into_the_open: Vector::ZERO,
                        },
                    })
                },
            )
            .collect()
    }

    /// A corner moved into the open by the wall clearance, put back onto the surface. Other points
    /// stay where they are.
    fn held_off_the_wall(&self, step: Step) -> Result<Point3> {
        // Back onto the surface: beside a corner the floor may climb, and the route has to stay on
        // the storey the corner belongs to. Half a metre is far more than the clearance can climb
        // and far less than one storey.
        const SAME_STOREY: f64 = 0.5;
        let corner = step.point;
        if step.into_the_open.is_zero_length() {
            return Ok(corner);
        }
        let moved = onto_xy(corner) + step.into_the_open * self.wall_clearance;
        let located = self
            .geometry
            .get_location_near_z(moved, corner.z, SAME_STOREY)?;
        Ok(located.map_or(
            Point3 {
                x: moved.x,
                y: moved.y,
                z: corner.z,
            },
            |location| location.position_3d(),
        ))
    }
}

/// Where `p` sits on the surface. Fails naming `what` if it sits nowhere.
fn on_surface(geometry: &Geometry, p: Point3, what: &str) -> Result<Point3> {
    match geometry.face_below(p)? {
        Some(below) => Ok(below.point),
        None => Err(Error::InvalidValue(format!(
            "GetShortestPath(): {what} does not project onto the walkable surface."
        ))),
    }
}

/// The border halfedge that points to `v`, if there is a wall at `v`.
fn border_at(mesh: &SurfaceMesh, v: VertexId) -> Option<HalfedgeId> {
    mesh.halfedges_around_target(mesh.vertex_halfedge(v)?)
        .find(|&h| mesh.is_border(h))
}

/// Where the open lies at a corner: opposite the two walls that meet there.
///
/// Both walls end at the corner, so a point on their bisector is that far from either. Which of the
/// two directions is the open one needs no test: a geodesic only turns around a corner the walkable
/// area bends away from, so the free side is always the wider one. Judged in plan, like everything a
/// model is told.
fn out_of_the_corner(mesh: &SurfaceMesh, v: VertexId) -> Vector {
    let Some(border) = border_at(mesh, v) else {
        // An interior vertex: the way bends over a fold, there is no wall to avoid.
        return Vector::ZERO;
    };
    let here = mesh.point_xy(v);
    let along = (mesh.point_xy(mesh.source(border)) - here).normalized();
    let onwards = (mesh.point_xy(mesh.target(mesh.next(border))) - here).normalized();
    // A straight wall running through has no corner to step around.
    (along + onwards).normalized() * -1.0
}

/// The crossing of `e` at `t`, held off whichever of its ends is a wall. `t` runs from 0 at the
/// source of `e` to 1 at its target.
fn held_off_the_walls(mesh: &SurfaceMesh, e: HalfedgeId, t: f64, wall_clearance: f64) -> f64 {
    let (source, target) = (mesh.source(e), mesh.target(e));
    let length = (mesh.point_xy(target) - mesh.point_xy(source)).norm();
    let margin = min(wall_clearance / length, 0.5);
    let is_wall = |v| border_at(mesh, v).is_some();
    let low = if is_wall(source) { margin } else { 0.0 };
    let high = if is_wall(target) { 1.0 - margin } else { 1.0 };
    clamp(t, low, high)
}
