// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::fmt::{self, Display, Formatter};

use crate::{
    error::{Error, Result},
    fmt::FmtDouble,
    geometry::{Geometry, GeometryId},
    kernel::{Point, Point3, Vector},
    line_segment::LineSegment,
    surface_mesh::FaceId,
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

    /// The face of the mesh the location lies on.
    pub(super) fn face(&self) -> FaceId {
        self.face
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
        todo!()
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
