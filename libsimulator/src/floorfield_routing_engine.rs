// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use floorfield::multi_region::MultiRegionFloorfield;

use crate::{
    destination::Destination,
    error::Result,
    geometry::{AreaPiece, Geometry, Location},
    kernel::{Point, Vector},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FloorfieldOptions {
    /// In m.
    pub cell_size: f64,
    /// The speed field value is linearly decreased from this influence radius (in meter) to the
    /// boundary. Reducing the speed field near walls has the effect that agents are not routed
    /// unphysically close to the wall.
    pub wall_influence_radius: f64,
}

impl Default for FloorfieldOptions {
    fn default() -> Self {
        Self {
            cell_size: 0.2,
            wall_influence_radius: 0.3,
        }
    }
}

/// Placement of one region's floor field grid. All regions share one lattice, so grids of
/// neighbouring regions line up cell for cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridInfo {
    /// Lower-left corner of cell (0, 0); cell (col, row) is centred at
    /// origin + ((col + 0.5), (row + 0.5)) * cell_size.
    pub origin: Point,
    pub width: u32,
    pub height: u32,
    pub cell_size: f64,
}

impl GridInfo {
    pub fn cell_count(&self) -> usize {
        self.width as usize * self.height as usize
    }
}

/// Travel times and walking directions to one destination over one region's floor field grid. All
/// regions share one lattice, so grids of neighbouring regions line up cell for cell.
#[derive(Clone, Debug)]
pub struct TravelTimeGrid {
    pub info: GridInfo,
    /// Row-major, height * width values in seconds: zero inside the destination, infinite where
    /// the cell is not walkable.
    pub values: Vec<f64>,
    /// Row-major, height * width unit vectors: the direction an agent at the cell's centre is sent
    /// along. Zero inside the destination, NaN where the cell is not walkable.
    pub directions: Vec<Vector>,
}

/// Walking speeds in m/s over one region's floor field grid, the same grid as
/// [`TravelTimeGrid`]'s.
#[derive(Clone, Debug)]
pub struct SpeedGrid {
    pub info: GridInfo,
    /// Row-major, height * width values: positive where the cell is walkable, 0 elsewhere. Which
    /// cells are walkable is fixed by the geometry.
    pub values: Vec<f64>,
}

/// Routes to registered areas along floor fields over the region graph. Every region has a default
/// speed field, and every destination can override it per region.
///
/// Destinations are solved when they are first asked for, which is why some queries need exclusive
/// access.
pub struct FloorfieldRoutingEngine {
    field: MultiRegionFloorfield,
}

impl FloorfieldRoutingEngine {
    /// Fails if `geometry` has no region graph, i.e. was built from a raw mesh. The engine keeps no
    /// reference to `geometry`.
    pub fn new(geometry: &Geometry, options: FloorfieldOptions) -> Result<Self> {
        todo!()
    }

    /// Registers `pieces` as one destination. Routing heads for whichever piece is nearest in
    /// travel time.
    pub fn register_destination(&mut self, pieces: &[AreaPiece]) -> Result<Destination> {
        todo!()
    }

    /// Whether an agent can be routed from `location`: a walkable cell of its region's grid lies
    /// within two cells of it. [`Self::contains`], [`Self::travel_time`] and
    /// [`Self::get_orientation`] fail for a location where this is false, and for no other.
    pub fn can_route_from(&self, location: &Location) -> bool {
        todo!()
    }

    pub fn contains(&mut self, location: &Location, id: usize) -> Result<bool> {
        Ok(self.travel_time(location, id)? == 0.0)
    }

    /// Travel time in seconds from `from` to destination `id`: the value of the grid cell nearest
    /// to it, zero inside the destination, infinite if it cannot be reached from there.
    pub fn travel_time(&mut self, from: &Location, id: usize) -> Result<f64> {
        todo!()
    }

    pub fn get_orientation(&mut self, from: &Location, id: usize) -> Result<Vector> {
        todo!()
    }

    /// Travel times and directions to destination `id` over the grid of `region`. Solves the
    /// destination on first use.
    pub fn travel_times(&mut self, region: usize, id: usize) -> Result<TravelTimeGrid> {
        todo!()
    }

    /// Placement of the grid of `region`, which its travel times and speed fields lie on.
    pub fn grid_info(&self, region: usize) -> Result<GridInfo> {
        todo!()
    }

    /// The speed field of `region` used by every destination without an override there.
    pub fn default_speed(&self, region: usize) -> Result<SpeedGrid> {
        todo!()
    }

    /// Replaces the default speed field of `region`: one value per cell of its grid, row-major,
    /// finite and at least 0.01 m/s on walkable cells; values on other cells are ignored.
    /// Destinations using it are solved again on their next query.
    pub fn set_default_speed(&mut self, region: usize, values: &[f64]) -> Result<()> {
        todo!()
    }

    /// The speed field destination `id` is routed with in `region`: its override there, else the
    /// default.
    pub fn speed(&self, region: usize, id: usize) -> Result<SpeedGrid> {
        todo!()
    }

    pub fn has_speed_override(&self, region: usize, id: usize) -> Result<bool> {
        todo!()
    }

    /// Routes destination `id` with `values` in `region` instead of the default; same rules for
    /// `values` as [`Self::set_default_speed`]. Other destinations are not affected.
    pub fn set_speed_override(&mut self, region: usize, id: usize, values: &[f64]) -> Result<()> {
        todo!()
    }

    /// Routes destination `id` with the default speed field of `region` again.
    pub fn clear_speed_override(&mut self, region: usize, id: usize) -> Result<()> {
        todo!()
    }
}
