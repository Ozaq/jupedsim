// SPDX-License-Identifier: LGPL-3.0-or-later

use floorfield::{
    Point2d, Region, RegionGraph, Seam,
    multi_region::{FieldSettings, MultiRegionError, MultiRegionFloorfield},
};

use crate::{
    error::{Error, Result},
    geometry::{AreaPiece, Geometry, Location, RegionId},
    kernel::{Point, Vector},
};

pub use floorfield::DestinationId;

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

fn floorfield_error(error: MultiRegionError) -> Error {
    Error::Simulation(format!("Floor field: {error}"))
}

fn to_ring(ring: &[Point]) -> floorfield::Ring {
    floorfield::Ring {
        points: ring.iter().copied().map(to_point).collect(),
    }
}

fn to_point(p: Point) -> Point2d {
    Point2d { x: p.x, y: p.y }
}

/// The region graph of `geometry` in the layout of the floor field: regions with their rings, and
/// every directed edge as a seam through ring edge (ring, index) of its source. The floor field
/// checks it; this only copies.
fn to_floorfield(geometry: &Geometry) -> Result<RegionGraph> {
    let Some(graph) = geometry.region_graph_2d() else {
        return Err(Error::Internal(
            "Routing needs a geometry built from regions, not a raw mesh.".to_owned(),
        ));
    };
    Ok(RegionGraph {
        regions: graph
            .iter()
            .map(|region| Region {
                outer: to_ring(&region.polygon.outer),
                holes: region
                    .polygon
                    .holes
                    .iter()
                    .map(|hole| to_ring(hole))
                    .collect(),
            })
            .collect(),
        seams: (0..)
            .map(RegionId)
            .zip(graph)
            .flat_map(|(from, region)| {
                region
                    .seams
                    .iter()
                    .map(move |&(to, edge)| Seam { from, to, edge })
            })
            .collect(),
    })
}

impl From<floorfield::GridInfo> for GridInfo {
    fn from(grid: floorfield::GridInfo) -> Self {
        Self {
            origin: Point::new(grid.origin_x, grid.origin_y),
            width: grid.width,
            height: grid.height,
            cell_size: grid.cell_size,
        }
    }
}

/// Routes to registered areas along floor fields over the region graph. Every region has a default
/// speed field, and every destination can override it per region.
///
/// Destinations are solved when they are first asked for. Clones share the solved ones, so cloning is
/// cheap; they do not affect each other.
#[derive(Clone)]
pub struct FloorfieldRoutingEngine {
    field: MultiRegionFloorfield,
}

impl FloorfieldRoutingEngine {
    /// Fails if `geometry` has no region graph, i.e. was built from a raw mesh. The engine keeps no
    /// reference to `geometry`.
    pub fn new(geometry: &Geometry, options: FloorfieldOptions) -> Result<Self> {
        let settings = FieldSettings {
            cell_size: options.cell_size,
            wall_influence_radius: options.wall_influence_radius,
        };
        let field = MultiRegionFloorfield::new(&to_floorfield(geometry)?, &settings)
            .map_err(floorfield_error)?;
        Ok(Self { field })
    }

    /// Registers `pieces` as one destination. Routing heads for whichever piece is nearest in
    /// travel time.
    pub fn register_destination(&mut self, pieces: &[AreaPiece]) -> Result<DestinationId> {
        let pieces: Vec<floorfield::AreaPiece> = pieces
            .iter()
            .map(|piece| floorfield::AreaPiece {
                region: piece.region_id,
                outer: to_ring(&piece.polygon),
            })
            .collect();
        self.field
            .add_area_destination(&pieces)
            .map_err(floorfield_error)
    }

    /// Solves `destination` now rather than when it is first asked for. If that fails, so do all
    /// queries about it.
    pub fn solve(&self, destination: DestinationId) -> Result<()> {
        self.field
            .solve_destination(destination)
            .map_err(floorfield_error)
    }

    pub fn is_solved(&self, destination: DestinationId) -> bool {
        self.field.is_solved(destination)
    }

    /// Whether an agent can be routed from `location`: a walkable cell of its region's grid lies
    /// within two cells of it. [`Self::contains`], [`Self::travel_time`] and
    /// [`Self::get_orientation`] fail for a location where this is false, and for no other.
    pub fn can_route_from(&self, location: &Location) -> bool {
        self.field
            .region_can_route_from(location.region(), to_point(location.xy()))
    }

    /// Whether `location` lies in `destination`, to the engine's resolution.
    pub fn contains(&self, location: &Location, destination: DestinationId) -> Result<bool> {
        Ok(self.travel_time(location, destination)? == 0.0)
    }

    /// Travel time in seconds from `from` to `destination`: the value of the grid cell nearest to
    /// `from`, zero inside the destination, infinite if it cannot be reached from there.
    pub fn travel_time(&self, from: &Location, destination: DestinationId) -> Result<f64> {
        self.field
            .region_travel_time(from.region(), to_point(from.xy()), destination)
            .map_err(floorfield_error)
    }

    /// Unit vector from `from` along the route to `destination`. Zero once inside it.
    pub fn get_orientation(&self, from: &Location, destination: DestinationId) -> Result<Vector> {
        let direction = self
            .field
            .region_direction(from.region(), to_point(from.xy()), destination)
            .map_err(floorfield_error)?;
        Ok(Vector::new(direction.x, direction.y))
    }

    /// Travel times and directions to `destination` over the grid of `region`. Solves the destination
    /// on first use.
    pub fn travel_times(
        &self,
        region: RegionId,
        destination: DestinationId,
    ) -> Result<TravelTimeGrid> {
        let info = self.grid_info(region)?;
        let values = self
            .field
            .region_travel_times(region, destination)
            .map_err(floorfield_error)?;
        let directions = self
            .field
            .region_directions(region, destination)
            .map_err(floorfield_error)?;
        Ok(TravelTimeGrid {
            info,
            values,
            directions: directions
                .into_iter()
                .map(|direction| Vector::new(direction.x, direction.y))
                .collect(),
        })
    }

    /// Placement of the grid of `region`, which its travel times and speed fields lie on.
    pub fn grid_info(&self, region: RegionId) -> Result<GridInfo> {
        let grid = self.field.region_grid(region).map_err(floorfield_error)?;
        Ok(grid.into())
    }

    /// The speed field of `region` used by every destination without an override there.
    pub fn default_speed(&self, region: RegionId) -> Result<SpeedGrid> {
        Ok(SpeedGrid {
            info: self.grid_info(region)?,
            values: self
                .field
                .region_default_speed(region)
                .map_err(floorfield_error)?,
        })
    }

    /// Replaces the default speed field of `region`: one value per cell of its grid, row-major,
    /// finite and at least 0.01 m/s on walkable cells; values on other cells are ignored.
    /// Destinations using it are solved again on their next query.
    pub fn set_default_speed(&mut self, region: RegionId, values: &[f64]) -> Result<()> {
        self.field
            .set_region_default_speed(region, values)
            .map_err(floorfield_error)
    }

    /// The speed field `destination` is routed with in `region`: its override there, else the
    /// default.
    pub fn speed(&self, region: RegionId, destination: DestinationId) -> Result<SpeedGrid> {
        Ok(SpeedGrid {
            info: self.grid_info(region)?,
            values: self
                .field
                .region_speed(region, destination)
                .map_err(floorfield_error)?,
        })
    }

    pub fn has_speed_override(&self, region: RegionId, destination: DestinationId) -> Result<bool> {
        self.field
            .region_has_speed_override(region, destination)
            .map_err(floorfield_error)
    }

    /// Routes `destination` with `values` in `region` instead of the default; same rules for
    /// `values` as [`Self::set_default_speed`]. Other destinations are not affected.
    pub fn set_speed_override(
        &mut self,
        region: RegionId,
        destination: DestinationId,
        values: &[f64],
    ) -> Result<()> {
        self.field
            .set_region_speed_override(region, destination, values)
            .map_err(floorfield_error)
    }

    /// Routes `destination` with the default speed field of `region` again.
    pub fn clear_speed_override(
        &mut self,
        region: RegionId,
        destination: DestinationId,
    ) -> Result<()> {
        self.field
            .clear_region_speed_override(region, destination)
            .map_err(floorfield_error)
    }
}
