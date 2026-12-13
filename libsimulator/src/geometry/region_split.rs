// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{cmp::Ordering, collections::HashMap};

use super::{RegionId, projected_boundary::is_projection_strictly_simple};
use crate::{
    kernel::Point3,
    mathematics::min,
    predicates::coplanar,
    surface_mesh::{FaceId, HalfedgeId, SurfaceMesh},
};

/// The region of every face, indexed by the face index.
pub type RegionMap = Vec<RegionId>;

/// Result of a region split: the per-face region ids plus the region count.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RegionSplit {
    pub region: RegionMap,
    /// Number of regions produced.
    pub count: usize,
}

/// Partition the faces of `mesh` into regions that are closed-injective under orthogonal projection
/// onto the x/y-plane: two faces of one region share an (x, y) point only where they share mesh
/// elements -- a shared mesh edge may coincide along that edge, a shared mesh vertex at that vertex.
/// Any other coincidence starts a new region: a positive-area overlap (the surface folds back over
/// its own footprint), a collinear segment overlap not backed by a shared edge (e.g. a stair edge
/// over a wall of the floor it climbs from), or an isolated point contact between distinct surface
/// points.
///
/// Equivalently (slopes are <= 50deg and faces consistently oriented, so projection is
/// orientation-preserving per face): each region's projected boundary -- walls and seams together
/// -- forms strictly simple loops. The boundary of a region may not even touch itself: two lobes
/// meeting at a genuinely shared vertex stay separate regions.
///
/// The split criterion is coincidence, NOT slope: a straight ramp or a stair run stays one region
/// even though it is tilted. Grown planar-first and merged bottom-up by height, the result is
/// deterministic: it depends only on the mesh's vertex/face order, never on growth order or
/// platform.
///
/// Expects a "well-behaved" triangulated 2-manifold (clean, consistently oriented, walkable faces
/// only, no garbage). Note that unwelded duplicate vertices (identical coordinates, distinct vertex
/// indices) count as distinct surface points: contacts across them split, and since the faces are
/// not mesh-adjacent no seam will connect the parts -- weld the mesh first.
pub fn split_into_regions(mesh: &SurfaceMesh) -> RegionSplit {
    let (patch_of, patches) = grow_planar_patches(mesh);
    let region_of_patch = merge_to_fixpoint(mesh, &patch_of, patches);

    // Compact region ids in first-seen-face order.
    let mut compact = vec![None; region_of_patch.len()];
    let mut count = 0;
    let region = patch_of
        .iter()
        .map(|&patch| {
            *compact[region_of_patch[patch]].get_or_insert_with(|| {
                count += 1;
                RegionId(count - 1)
            })
        })
        .collect();
    RegionSplit { region, count }
}

// Tolerances of the planar floodfill. Membership is always tested against the SEED face's plane
// (never a drifting average), so they bound a patch's total slab thickness and keep the result
// independent of growth order. The values sit orders of magnitude between the two things they must
// separate: remeshing/relaxation jitter (isotropic_remeshing moves vertices via inexact closest-point
// constructions, ~1e-10 m and ~1e-9 rad at building scale) far below, real geometry (>= ~2 m layer
// separation, slope changes of degrees) far above. Mis-tuning costs performance only -- the
// certificate below catches any patch the tolerance would break, never an invalid region.
const PLANE_DISTANCE_TOLERANCE: f64 = 1e-4; // metres
const PLANE_NORMAL_MIN_COS: f64 = 0.99996192306417; // cos(0.5 deg), fixed literal

type Vector3 = [f64; 3];

fn dot([ax, ay, az]: Vector3, [bx, by, bz]: Vector3) -> f64 {
    ax * bx + ay * by + az * bz
}

struct SeedPlane {
    unit_normal: Vector3,
    base: Point3,
}

impl SeedPlane {
    fn fits(&self, mesh: &SurfaceMesh, f: FaceId, face_normal: Vector3) -> bool {
        if dot(face_normal, self.unit_normal) < PLANE_NORMAL_MIN_COS {
            return false;
        }
        mesh.face_vertices(f).into_iter().all(|v| {
            let p = mesh.point(v);
            let offset = [p.x - self.base.x, p.y - self.base.y, p.z - self.base.z];
            // Also lets NaN pass, as the C++.
            !(dot(offset, self.unit_normal).abs() > PLANE_DISTANCE_TOLERANCE)
        })
    }
}

/// One planar patch (phase 1), later a merged region (phase 2). Only the data of union-find roots
/// counts; that of an absorbed patch is never read again.
#[derive(Debug)]
struct Patch {
    /// Smallest face index, total tie-break of the height key.
    seed: FaceId,
    min_z: f64,
    boundary: Vec<HalfedgeId>,
    /// Patch ids, possibly stale; re-rooted on use.
    neighbors: Vec<usize>,
    /// Bumped on every absorb, keys the failed-pair cache.
    version: u64,
}

impl Patch {
    /// The patch of `faces`, which were collected from `seed` and have the id `id` in `patch_of`.
    fn new(
        mesh: &SurfaceMesh,
        seed: FaceId,
        faces: &[FaceId],
        patch_of: &[Option<usize>],
        id: usize,
    ) -> Self {
        let min_z = faces
            .iter()
            .flat_map(|&f| mesh.face_vertices(f))
            .fold(f64::INFINITY, |z, v| min(z, mesh.point(v).z));
        let boundary = faces
            .iter()
            .flat_map(|&f| mesh.halfedges_around_face(mesh.face_halfedge(f)))
            .filter(|h| {
                mesh.face(h.opposite())
                    .is_none_or(|f| patch_of[f.index()] != Some(id))
            })
            .collect();
        Self {
            seed: faces.iter().copied().fold(seed, Ord::min),
            min_z,
            boundary,
            neighbors: Vec::new(),
            version: 0,
        }
    }

    /// By ascending (min_z, seed) -- the bottom-up processing order of phase 2.
    fn compare_key(&self, other: &Self) -> Ordering {
        self.min_z
            .partial_cmp(&other.min_z)
            .unwrap_or(Ordering::Equal)
            .then(self.seed.cmp(&other.seed))
    }
}

/// Collects in `patch_faces` the faces connected to `seed` that `joins` lets in, breadth first, and
/// gives them the id `id` in `patch_of`. Takes only faces that have none yet.
fn flood_fill(
    mesh: &SurfaceMesh,
    seed: FaceId,
    id: usize,
    patch_of: &mut [Option<usize>],
    patch_faces: &mut Vec<FaceId>,
    joins: impl Fn(FaceId) -> bool,
) {
    patch_faces.clear();
    patch_of[seed.index()] = Some(id);
    patch_faces.push(seed);
    let mut next = 0;
    while let Some(&face) = patch_faces.get(next) {
        next += 1;
        for h in mesh.halfedges_around_face(mesh.face_halfedge(face)) {
            let Some(neighbor) = mesh.face(h.opposite()) else {
                continue;
            };
            if patch_of[neighbor.index()].is_none() && joins(neighbor) {
                patch_of[neighbor.index()] = Some(id);
                patch_faces.push(neighbor);
            }
        }
    }
}

/// Fallback when an epsilon-tolerant patch fails its certificate (a fold-back within the tolerance
/// slab): re-split exactly. An exactly coplanar connected patch with upward normals projects by the
/// restriction of an affine bijection, hence injectively -- the result needs no certificate and the
/// recursion needs no further fallback.
fn resplit_exactly_coplanar(
    mesh: &SurfaceMesh,
    faces_to_split: &[FaceId],
    patch_of: &mut [Option<usize>],
    patches: &mut Vec<Patch>,
) {
    let mut in_set = vec![false; mesh.face_count()];
    for f in faces_to_split {
        patch_of[f.index()] = None;
        in_set[f.index()] = true;
    }
    let mut patch_faces = Vec::new();
    for &seed in faces_to_split {
        if patch_of[seed.index()].is_some() {
            continue;
        }
        let id = patches.len();
        let [p0, p1, p2] = mesh.face_vertices(seed).map(|v| mesh.point(v));
        flood_fill(mesh, seed, id, patch_of, &mut patch_faces, |f| {
            in_set[f.index()]
                && mesh
                    .face_vertices(f)
                    .into_iter()
                    .all(|v| coplanar(p0, p1, p2, mesh.point(v)))
        });
        patches.push(Patch::new(mesh, seed, &patch_faces, patch_of, id));
    }
}

/// Phase 1: epsilon-tolerant planar floodfill. Seeds in ascending face-index order; a neighbor joins
/// while it fits the seed's plane. Every patch is certified; failures are re-split exactly.
///
/// Gives the patch id per face and the patches.
fn grow_planar_patches(mesh: &SurfaceMesh) -> (Vec<usize>, Vec<Patch>) {
    let mut patches = Vec::new();
    let mut patch_of = vec![None; mesh.face_count()];
    let normal_of: Vec<Vector3> = mesh.faces().map(|f| mesh.face_normal(f)).collect();

    let mut patch_faces = Vec::new();
    for seed in mesh.faces() {
        if patch_of[seed.index()].is_some() {
            continue;
        }
        let id = patches.len();
        let plane = SeedPlane {
            unit_normal: normal_of[seed.index()],
            base: mesh.point(mesh.face_vertices(seed)[0]),
        };
        flood_fill(mesh, seed, id, &mut patch_of, &mut patch_faces, |f| {
            plane.fits(mesh, f, normal_of[f.index()])
        });
        let patch = Patch::new(mesh, seed, &patch_faces, &patch_of, id);
        if is_projection_strictly_simple(mesh, &patch.boundary) {
            patches.push(patch);
        } else {
            resplit_exactly_coplanar(mesh, &patch_faces, &mut patch_of, &mut patches);
        }
    }
    let patch_of: Vec<usize> = patch_of.into_iter().flatten().collect();
    // A face without a patch became the seed of one.
    debug_assert_eq!(patch_of.len(), mesh.face_count());
    (patch_of, patches)
}

/// Path-compressing union-find over patch ids.
fn find_root(parent: &mut [usize], mut id: usize) -> usize {
    while parent[id] != id {
        parent[id] = parent[parent[id]];
        id = parent[id];
    }
    id
}

/// The boundary a merge of roots `a` and `b` would have: both boundaries minus their shared seam.
fn merged_boundary(
    mesh: &SurfaceMesh,
    patches: &[Patch],
    patch_of: &[usize],
    parent: &mut [usize],
    a: usize,
    b: usize,
) -> Vec<HalfedgeId> {
    let boundaries = [a, b].map(|root| &patches[root].boundary);
    let mut result = Vec::with_capacity(boundaries.iter().map(|b| b.len()).sum());
    result.extend(boundaries.into_iter().flatten().copied().filter(|h| {
        mesh.face(h.opposite()).is_none_or(|f| {
            let root = find_root(parent, patch_of[f.index()]);
            root != a && root != b
        })
    }));
    result
}

/// Phase 2: bottom-up greedy merging. Regions in ascending (min_z, seed) order absorb adjacent
/// regions whenever the merged projected boundary stays strictly simple. Repeats until a full sweep
/// merges nothing.
///
/// Gives the root patch of the merged region per patch.
fn merge_to_fixpoint(
    mesh: &SurfaceMesh,
    patch_of: &[usize],
    mut patches: Vec<Patch>,
) -> Vec<usize> {
    // Region adjacency from one sweep over the interior edges.
    for e in mesh.edges() {
        let (Some(f), Some(g)) = (mesh.face(e.halfedge(0)), mesh.face(e.halfedge(1))) else {
            continue;
        };
        let (a, b) = (patch_of[f.index()], patch_of[g.index()]);
        if a != b {
            patches[a].neighbors.push(b);
            patches[b].neighbors.push(a);
        }
    }
    for patch in &mut patches {
        patch.neighbors.sort_unstable();
        patch.neighbors.dedup();
    }

    let mut parent: Vec<usize> = (0..patches.len()).collect();
    // (smaller root, larger root) -> versions at the last failed attempt; unchanged versions mean
    // the attempt would fail again. Purely an optimization, results are identical without it.
    let mut failed: HashMap<(usize, usize), (u64, u64)> = HashMap::new();

    let mut merged_any = true;
    while merged_any {
        merged_any = false;
        let mut order: Vec<usize> = (0..patches.len()).filter(|&i| parent[i] == i).collect();
        order.sort_unstable_by(|&x, &y| patches[x].compare_key(&patches[y]));
        for a in order {
            if parent[a] != a {
                continue; // absorbed earlier in this sweep
            }
            while absorb_neighbor(mesh, patch_of, &mut patches, &mut parent, &mut failed, a) {
                merged_any = true;
            }
        }
    }

    (0..parent.len())
        .map(|id| find_root(&mut parent, id))
        .collect()
}

/// Merges the first neighbor possible into `a`, by ascending (min_z, seed). Returns whether there is
/// one.
fn absorb_neighbor(
    mesh: &SurfaceMesh,
    patch_of: &[usize],
    patches: &mut [Patch],
    parent: &mut [usize],
    failed: &mut HashMap<(usize, usize), (u64, u64)>,
    a: usize,
) -> bool {
    let mut neighbors: Vec<usize> = patches[a]
        .neighbors
        .iter()
        .map(|&neighbor| find_root(parent, neighbor))
        .filter(|&root| root != a)
        .collect();
    neighbors.sort_unstable_by(|&x, &y| patches[x].compare_key(&patches[y]));
    neighbors.dedup();

    for b in neighbors {
        let key = (a.min(b), a.max(b));
        let versions = (patches[a].version, patches[b].version);
        if failed.get(&key) == Some(&versions) {
            continue;
        }
        let boundary = merged_boundary(mesh, patches, patch_of, parent, a, b);
        if !is_projection_strictly_simple(mesh, &boundary) {
            failed.insert(key, versions);
            continue;
        }
        patches[b].boundary = Vec::new();
        let (seed, min_z) = (patches[b].seed, patches[b].min_z);
        let neighbors = std::mem::take(&mut patches[b].neighbors);
        let absorbing = &mut patches[a];
        absorbing.boundary = boundary;
        absorbing.min_z = min(absorbing.min_z, min_z);
        absorbing.seed = absorbing.seed.min(seed);
        absorbing.neighbors.extend(neighbors);
        absorbing.version += 1;
        parent[b] = a;
        return true;
    }
    false
}
