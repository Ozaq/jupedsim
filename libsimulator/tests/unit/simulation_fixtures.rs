// SPDX-License-Identifier: LGPL-3.0-or-later
//! What the tests of whole simulations share.

use simulator::{
    Error, Result,
    floorfield_routing_engine::FloorfieldOptions,
    generic_agent::AgentId,
    geometry::{Location, RegionId},
    kernel::Point,
    operational_models::{CollisionFreeSpeedModelTordeux2016, OperationalModel},
    polygon::Polygon,
    route::{RouteId, RouteTransitionDescription, TransitionDescription},
    simulation::Simulation,
    stage::{StageId, StageKind},
    stage_description::{StageArea, StageDescription},
};

use crate::geometry_fixtures::{SingleRoom, Xy, rectangle, rectangle_points, ring};

pub type State = simulator::operational_models::CollisionFreeSpeedModelTordeux2016State;

pub fn model() -> CollisionFreeSpeedModelTordeux2016 {
    CollisionFreeSpeedModelTordeux2016::new(8.0, 0.1, 5.0, 0.02)
}

pub fn simulation_on(
    geometry: &std::sync::Arc<simulator::geometry::Geometry>,
    model: impl OperationalModel + 'static,
) -> Simulation {
    let geometry = std::sync::Arc::clone(geometry);
    Simulation::new(
        Box::new(model),
        geometry,
        0.01,
        FloorfieldOptions::default(),
    )
    .unwrap()
}

/// A simulation in a single room.
pub struct InARoom {
    pub sim: Simulation,
    pub room_id: RegionId,
}

impl InARoom {
    pub fn new(room: &SingleRoom, model: impl OperationalModel + 'static) -> Self {
        Self {
            sim: simulation_on(&room.geometry, model),
            room_id: room.room_id,
        }
    }

    /// A simulation on a flat 20 x 20 room.
    pub fn flat() -> Self {
        Self::new(&rectangle((0., 0.), (20., 20.)), model())
    }

    pub fn at(&self, xy: Xy) -> Location {
        at(&self.sim, xy, self.room_id)
    }

    /// The stage over a polygon.
    pub fn stage(&self, kind: StageKind, outline: &[Xy]) -> StageId {
        let area = area(outline, self.room_id);
        let areas = vec![area];
        let description = StageDescription { kind, areas };
        self.sim.add_stage(&description, String::new()).unwrap()
    }

    pub fn route_to(&self, position: Xy) -> (RouteId, StageId) {
        route_to(&self.sim, position, self.room_id).unwrap()
    }

    /// Adds an agent without a name and lets the route choose its first stage.
    pub fn add_agent(&self, xy: Xy, route: RouteId) -> Result<AgentId> {
        self.add_agent_with(xy, route, None, State::default(), "")
    }

    pub fn add_agent_with(
        &self,
        xy: Xy,
        route: RouteId,
        first_stage: Option<StageId>,
        state: State,
        name: &str,
    ) -> Result<AgentId> {
        let name = name.to_owned();
        self.sim
            .add_agent(&self.at(xy), route, first_stage, state.into(), name)
    }
}

pub fn at(sim: &Simulation, (x, y): Xy, region_id: RegionId) -> Location {
    sim.get_location(Point::new(x, y), region_id).unwrap()
}

pub fn area(outline: &[Xy], region_id: RegionId) -> StageArea {
    StageArea {
        polygon: Polygon::new(&ring(outline)).unwrap(),
        region_id,
    }
}

/// A 1 x 1 square around `center`.
pub fn square((x, y): Xy, region_id: RegionId) -> StageArea {
    let corners = rectangle_points((x - 0.5, y - 0.5), (x + 0.5, y + 0.5));
    StageArea {
        polygon: Polygon::new(&corners).unwrap(),
        region_id,
    }
}

/// `next` follows on `source`.
pub fn fixed(source: Option<StageId>, next: StageId) -> RouteTransitionDescription {
    RouteTransitionDescription {
        source,
        transition: TransitionDescription::fixed(next).unwrap(),
    }
}

/// A route to one waypoint, so that agents have somewhere to be routed to.
pub fn route_to(sim: &Simulation, position: Xy, region_id: RegionId) -> Result<(RouteId, StageId)> {
    let description = StageDescription {
        kind: StageKind::Waypoint,
        areas: vec![square(position, region_id)],
    };
    let stage = sim.add_stage(&description, String::new())?;
    let route = sim.add_route(&[fixed(None, stage)], String::new())?;
    Ok((route, stage))
}

/// Expects an error whose text contains `text`.
#[track_caller]
pub fn fails_with<T>(result: Result<T>, text: &str) -> Error {
    let Err(error) = result else {
        panic!("expected an error with '{text}'");
    };
    let message = error.to_string();
    assert!(message.contains(text), "'{message}' lacks '{text}'");
    error
}
