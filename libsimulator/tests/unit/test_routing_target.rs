// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    geometry::{Geometry, Location, RegionId},
    kernel::Point,
    routing_target::came_close_to_target,
};

use crate::geometry_fixtures::{Xy, stacked_floors_with_ramp, two_rooms};

fn location(geometry: &Geometry, (x, y): Xy, region: RegionId) -> Location {
    geometry.get_location(Point::new(x, y), region).unwrap()
}

#[test]
fn target_on_the_way_or_beside_it() {
    let rooms = two_rooms();
    let at = |p: Xy| location(&rooms.geometry, p, rooms.room_1);
    let from = at((2., 5.));
    let to = at((4., 5.));

    assert!(came_close_to_target(&from, &to, &at((3., 5.))));
    assert!(came_close_to_target(&from, &to, &at((3., 5.04))));
    assert!(!came_close_to_target(&from, &to, &at((3., 5.06))));
    assert!(came_close_to_target(&from, &to, &at((4.04, 5.))));
    assert!(!came_close_to_target(&from, &to, &at((4.06, 5.))));
}

#[test]
fn agent_that_did_not_move() {
    let rooms = two_rooms();
    let at = |p: Xy| location(&rooms.geometry, p, rooms.room_1);
    let position = at((2., 5.));
    assert!(came_close_to_target(&position, &position, &at((2.04, 5.))));
    assert!(!came_close_to_target(&position, &position, &at((2.06, 5.))));
}

#[test]
fn target_near_a_seam() {
    let rooms = two_rooms();
    let at = |p: Xy, region: RegionId| location(&rooms.geometry, p, region);
    let before_seam = at((9.9, 5.), rooms.room_1);
    let between_seams = at((10.5, 5.), rooms.connector);
    let behind_seam = at((11.1, 5.), rooms.room_2);
    let from = at((9.5, 5.), rooms.room_1);
    let to = at((11.5, 5.), rooms.room_2);

    assert!(came_close_to_target(&from, &to, &before_seam));
    assert!(came_close_to_target(&from, &to, &behind_seam));

    // A target in a region the agent neither started nor ended the step in is not reached.
    assert!(!came_close_to_target(&from, &to, &between_seams));
    let along_seam_from = at((9.99, 4.), rooms.room_1);
    let along_seam_to = at((9.99, 6.), rooms.room_1);
    let behind = at((10.02, 5.), rooms.connector);
    assert!(!came_close_to_target(
        &along_seam_from,
        &along_seam_to,
        &behind
    ));
}

#[test]
fn target_on_another_floor() {
    let floors = stacked_floors_with_ramp(3.0);
    let at = |p: Xy, region: RegionId| location(&floors.geometry, p, region);
    let from = at((2., 2.), floors.room_2);
    let to = at((4., 2.), floors.room_2);

    assert!(!came_close_to_target(
        &from,
        &to,
        &at((3., 2.), floors.room_1)
    ));
    assert!(came_close_to_target(
        &from,
        &to,
        &at((3., 2.), floors.room_2)
    ));
}
