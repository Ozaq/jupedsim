// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Arc;

use crate::{
    destination::Destination,
    error::Result,
    floorfield_routing_engine::{FloorfieldOptions, FloorfieldRoutingEngine, GridInfo, SpeedGrid},
    geometry::{AreaPiece, Geometry, Location},
    kernel::Vector,
    routing_target::RoutingTarget,
    surface_mesh_shortest_path_routing_engine::SurfaceMeshShortestPathRoutingEngine,
};

/// Routes to registered destinations along floor fields, and to single locations along the shortest
/// path on the surface.
pub struct RoutingEngine {
    /// What the methods of a [`Destination`] need.
    pub floorfield: FloorfieldRoutingEngine,
    shortest_path: SurfaceMeshShortestPathRoutingEngine,
}

impl RoutingEngine {
    pub fn new(geometry: Arc<Geometry>, options: FloorfieldOptions) -> Result<Self> {
        Ok(Self {
            floorfield: FloorfieldRoutingEngine::new(&geometry, options)?,
            shortest_path: SurfaceMeshShortestPathRoutingEngine::new(
                geometry,
                SurfaceMeshShortestPathRoutingEngine::DEFAULT_WALL_CLEARANCE,
            )?,
        })
    }

    /// Registers `pieces` as one destination. Routing heads for whichever piece is nearest in
    /// travel time.
    pub fn register_destination(&mut self, pieces: &[AreaPiece]) -> Result<Destination> {
        self.floorfield.register_destination(pieces)
    }

    /// Whether an agent can be routed from `location`, see
    /// [`FloorfieldRoutingEngine::can_route_from`]. Routing to a destination fails for a location
    /// where this is false.
    pub fn can_route_from(&self, location: &Location) -> bool {
        self.floorfield.can_route_from(location)
    }

    /// Unit vector from `from` along the route to `to`, projected to x/y. Zero once `from` has
    /// reached `to`.
    pub fn get_orientation(&mut self, from: &Location, to: &RoutingTarget) -> Result<Vector> {
        match to {
            RoutingTarget::Location(location) => self.shortest_path.get_orientation(from, location),
            RoutingTarget::Stage { destination, .. } => {
                destination.orientation(&mut self.floorfield, from)
            }
        }
    }

    /// Placement of the floor field grid of `region`, see
    /// [`FloorfieldRoutingEngine::grid_info`].
    pub fn grid_info(&self, region: usize) -> Result<GridInfo> {
        self.floorfield.grid_info(region)
    }

    /// The default speed field of `region`, see [`FloorfieldRoutingEngine::default_speed`].
    pub fn default_speed(&self, region: usize) -> Result<SpeedGrid> {
        self.floorfield.default_speed(region)
    }

    /// Replaces the default speed field of `region`, see
    /// [`FloorfieldRoutingEngine::set_default_speed`].
    pub fn set_default_speed(&mut self, region: usize, values: &[f64]) -> Result<()> {
        self.floorfield.set_default_speed(region, values)
    }
}
