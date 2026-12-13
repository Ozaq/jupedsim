// SPDX-License-Identifier: LGPL-3.0-or-later
use std::sync::Arc;

use simulator::{
    destination::Destination,
    floorfield_routing_engine::{FloorfieldOptions, FloorfieldRoutingEngine},
    generic_agent::GenericAgent,
    geometry::Geometry,
    kernel::Point,
    operational_models::CollisionFreeSpeedModelTordeux2016State,
    polygon::Polygon,
    stage::{Stage, StageKind},
};

use crate::geometry_fixtures::{Xy, rectangle, rectangle_points, stacked_floors_with_ramp};

struct World {
    geometry: Arc<Geometry>,
    engine: FloorfieldRoutingEngine,
}

impl World {
    fn on(geometry: &Arc<Geometry>) -> Self {
        Self {
            geometry: Arc::clone(geometry),
            engine: FloorfieldRoutingEngine::new(geometry, FloorfieldOptions::default()).unwrap(),
        }
    }

    fn destination(&mut self, lower: Xy, upper: Xy, region: usize) -> Destination {
        let area = Polygon::new(&rectangle_points(lower, upper)).unwrap();
        let pieces = self.geometry.clip_to_region(&area, region).unwrap();
        self.engine.register_destination(&pieces).unwrap()
    }

    /// Whether an agent at this place has reached `stage`.
    fn is_reached(&mut self, stage: &Stage, (x, y): Xy, region: usize) -> bool {
        let location = self.geometry.get_location(Point::new(x, y), region);
        let mut agent = GenericAgent::new(
            location.unwrap(),
            CollisionFreeSpeedModelTordeux2016State::default(),
        );
        agent.stage_id = stage.id;
        stage.is_reached_by(&mut self.engine, &agent).unwrap()
    }
}

#[test]
fn waypoint_is_reached_within_its_area() {
    let room = rectangle((-10., -10.), (10., 10.));
    let mut world = World::on(&room.geometry);
    let area = world.destination((-1., -1.), (1., 1.), room.room_id);
    let waypoint = Stage::new(StageKind::Waypoint, area, String::new());

    assert!(world.is_reached(&waypoint, (0.9, 0.), room.room_id));
    assert!(!world.is_reached(&waypoint, (1.1, 0.), room.room_id));
}

// Two floors over the same footprint: (x, y) alone no longer says where a stage is.

#[test]
fn waypoint_is_reached_only_from_its_own_floor() {
    let rooms = stacked_floors_with_ramp(3.0);
    let mut world = World::on(&rooms.geometry);
    // Reaches further than the height between the floors.
    let area = world.destination((-0.1, -0.1), (6.1, 6.1), rooms.room_2);
    let waypoint = Stage::new(StageKind::Waypoint, area, String::new());

    assert!(!world.is_reached(&waypoint, (3., 3.), rooms.room_1));
    assert!(world.is_reached(&waypoint, (3., 3.), rooms.room_2));
}

#[test]
fn passing_over_or_under_an_exit_does_not_take_it() {
    let rooms = stacked_floors_with_ramp(3.0);
    let mut world = World::on(&rooms.geometry);
    let area = world.destination((2., 2.), (4., 4.), rooms.room_1);
    let lower = Stage::new(StageKind::Exit, area, String::new());
    let area = world.destination((2., 2.), (4., 4.), rooms.room_2);
    let upper = Stage::new(StageKind::Exit, area, String::new());

    assert!(!world.is_reached(&lower, (3., 3.), rooms.room_2));
    assert!(!world.is_reached(&upper, (3., 3.), rooms.room_1));

    assert!(world.is_reached(&lower, (3., 3.), rooms.room_1));
    assert!(world.is_reached(&upper, (3., 3.), rooms.room_2));
}
