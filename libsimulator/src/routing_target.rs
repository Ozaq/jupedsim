// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{
    floorfield_routing_engine::DestinationId, geometry::Location, kernel::distance_squared,
    line_segment::LineSegment, route::RouteId, stage::StageId,
};

/// Where an agent goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RoutingTarget {
    /// A stage of the route the agent follows.
    Stage {
        route_id: RouteId,
        stage_id: StageId,
        /// The area of the stage.
        destination: DestinationId,
    },
    /// A location the agent is steered to, on no route.
    Location(Location),
}

impl Display for RoutingTarget {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Stage { destination, .. } => write!(f, "destination {destination}"),
            Self::Location(location) => Display::fmt(location, f),
        }
    }
}

/// How close an agent must come to a location it is steered to, to have reached it, in m.
/// Reaching it does not change how the agent moves: it keeps steering to the location.
pub const STEERING_ARRIVAL_TOLERANCE: f64 = 0.05;
const STEERING_ARRIVAL_TOLERANCE_SQUARED: f64 =
    STEERING_ARRIVAL_TOLERANCE * STEERING_ARRIVAL_TOLERANCE;

/// Whether an agent that walked straight from `from` to `to` came within
/// [`STEERING_ARRIVAL_TOLERANCE`] of `target`. `from` or `to` must be in the region of `target`.
pub fn came_close_to_target(from: &Location, to: &Location, target: &Location) -> bool {
    if from.region() != target.region() && to.region() != target.region() {
        return false;
    }
    let closest = LineSegment::new(from.xy(), to.xy()).shortest_point(target.xy());
    distance_squared(closest, target.xy()) <= STEERING_ARRIVAL_TOLERANCE_SQUARED
}
