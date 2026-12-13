// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{
    error::Result,
    floorfield_routing_engine::{FloorfieldRoutingEngine, SpeedGrid, TravelTimeGrid},
    geometry::Location,
    kernel::Vector,
};

/// An area agents are routed to. Its methods take the engine that registered it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Destination {
    id: usize,
}

impl Destination {
    #[expect(
        dead_code,
        reason = "for FloorfieldRoutingEngine::register_destination"
    )]
    pub(crate) fn new(id: usize) -> Self {
        Self { id }
    }

    /// Whether `location` lies in the destination, to the engine's resolution.
    pub fn contains(
        self,
        engine: &mut FloorfieldRoutingEngine,
        location: &Location,
    ) -> Result<bool> {
        engine.contains(location, self.id)
    }

    /// Travel time in seconds from `from` to the destination, see
    /// [`FloorfieldRoutingEngine::travel_time`].
    pub fn travel_time(self, engine: &mut FloorfieldRoutingEngine, from: &Location) -> Result<f64> {
        engine.travel_time(from, self.id)
    }

    /// Unit vector from `from` along the route to the destination. Zero once inside it.
    pub fn orientation(
        self,
        engine: &mut FloorfieldRoutingEngine,
        from: &Location,
    ) -> Result<Vector> {
        engine.get_orientation(from, self.id)
    }

    /// Travel times to the destination over the grid of `region`.
    pub fn travel_times(
        self,
        engine: &mut FloorfieldRoutingEngine,
        region: usize,
    ) -> Result<TravelTimeGrid> {
        engine.travel_times(region, self.id)
    }

    /// The speed field the destination is routed with in `region`: its override there, else the
    /// region's default.
    pub fn speed(self, engine: &FloorfieldRoutingEngine, region: usize) -> Result<SpeedGrid> {
        engine.speed(region, self.id)
    }

    pub fn has_speed_override(
        self,
        engine: &FloorfieldRoutingEngine,
        region: usize,
    ) -> Result<bool> {
        engine.has_speed_override(region, self.id)
    }

    /// Routes to the destination with `values` in `region` instead of the default, see
    /// [`FloorfieldRoutingEngine::set_speed_override`].
    pub fn set_speed_override(
        self,
        engine: &mut FloorfieldRoutingEngine,
        region: usize,
        values: &[f64],
    ) -> Result<()> {
        engine.set_speed_override(region, self.id, values)
    }

    /// Routes to the destination with the default speed field of `region` again.
    pub fn clear_speed_override(
        self,
        engine: &mut FloorfieldRoutingEngine,
        region: usize,
    ) -> Result<()> {
        engine.clear_speed_override(region, self.id)
    }
}

impl Display for Destination {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "destination {}", self.id)
    }
}
