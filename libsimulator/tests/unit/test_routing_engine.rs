// SPDX-License-Identifier: LGPL-3.0-or-later
use std::sync::Arc;

use simulator::{
    Error,
    floorfield_routing_engine::FloorfieldOptions,
    geometry::{AreaPiece, Geometry, RegionId},
    kernel::Point,
    route::RouteId,
    routing_engine::RoutingEngine,
    routing_target::RoutingTarget,
    stage::StageId,
};

use crate::{
    geometry_fixtures::{Xy, rectangle, rectangle_points},
    mesh_fixtures,
};

fn engine_on(geometry: &Arc<Geometry>) -> RoutingEngine {
    RoutingEngine::new(Arc::clone(geometry), FloorfieldOptions::default()).unwrap()
}

fn piece(lower: Xy, upper: Xy, region_id: RegionId) -> AreaPiece {
    AreaPiece {
        polygon: rectangle_points(lower, upper),
        region_id,
    }
}

#[test]
fn leads_to_the_nearest_area_of_a_destination() {
    let room = rectangle((0., 0.), (10., 2.));
    let mut engine = engine_on(&room.geometry);

    let exits = [
        piece((0.5, 0.5), (1.5, 1.5), room.room_id),
        piece((8.5, 0.5), (9.5, 1.5), room.room_id),
    ];
    let destination = RoutingTarget::Stage {
        route_id: RouteId::unique(),
        stage_id: StageId::unique(),
        destination: engine.register_destination(&exits).unwrap(),
    };

    let at = |x: f64| {
        let xy = Point::new(x, 1.0);
        room.geometry.get_location(xy, room.room_id).unwrap()
    };
    assert!(engine.get_orientation(&at(7.0), &destination).unwrap().x > 0.0);
    assert!(engine.get_orientation(&at(3.0), &destination).unwrap().x < 0.0);
}

#[test]
fn a_destination_needs_an_area_inside_its_region() {
    let room = rectangle((0., 0.), (10., 2.));
    let mut engine = engine_on(&room.geometry);

    assert!(matches!(
        engine.register_destination(&[]),
        Err(Error::Simulation(_))
    ));
    let outside = [piece((20., 0.), (21., 1.), room.room_id)];
    assert!(matches!(
        engine.register_destination(&outside),
        Err(Error::Simulation(_))
    ));
}

/// Not in the C++ suite: the texts that came through the bridge.
#[test]
fn errors_of_the_floor_field_keep_their_text() {
    let room = rectangle((0., 0.), (10., 2.));
    let text = |error: Error| {
        assert!(matches!(error, Error::Simulation(_)), "{error:?}");
        error.to_string()
    };
    let options = FloorfieldOptions {
        cell_size: 0.0,
        ..FloorfieldOptions::default()
    };
    let error = RoutingEngine::new(Arc::clone(&room.geometry), options).err();
    assert_eq!(
        text(error.unwrap()),
        "Floor field: invalid input: cell_size must be positive and finite"
    );
    let engine = engine_on(&room.geometry);
    assert_eq!(
        text(engine.grid_info(RegionId(7)).unwrap_err()),
        "Floor field: unknown region 7"
    );
    let mesh = Geometry::new(mesh_fixtures::switchback_stair(false)).unwrap();
    let error = RoutingEngine::new(mesh, FloorfieldOptions::default()).err();
    assert!(matches!(error, Some(Error::Internal(text))
        if text == "Routing needs a geometry built from regions, not a raw mesh."));
}
