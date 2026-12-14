// SPDX-License-Identifier: LGPL-3.0-or-later
use std::{cell::Cell, rc::Rc};

use simulator::{
    Error, Result,
    floorfield_routing_engine::{FloorfieldOptions, GridInfo, SpeedGrid, TravelTimeGrid},
    generic_agent::AgentId,
    geometry::{Geometry, RegionId},
    kernel::{Point, Vector},
    operational_models::{
        AgentState, AnticipationVelocityModel, AnticipationVelocityModelState,
        agent_rng::AgentRngSeeder,
    },
    polygon::Polygon,
    route::{RouteId, RouteTransitionDescription, TransitionDescription},
    simulation::Simulation,
    stage::{StageId, StageKind},
    stage_description::StageDescription,
};

use crate::{
    geometry_fixtures::{
        SingleRoom, TwoConnectedRegionsWithLanding, Xy, from_polygon, rectangle, rectangle_points,
        rectangle_with_hole, ring, two_rooms, u_stair,
    },
    hooked_model::{Hook, HookedModel, clear_hooks, set_hook},
    mesh_fixtures,
    simulation_fixtures::{
        InARoom, State, area, at, fails_with, fixed, model, route_to, simulation_on,
    },
};

/// Not in the C++ suite. A simulation may be handed to another thread.
#[test]
fn a_simulation_is_send() {
    fn check<T: Send>() {}
    check::<Simulation>();
}

/// Both floors of the U-stair carry this (x, y).
const STACKED_POINT: Xy = (2., 10.);

fn on_the_u_stair() -> (Simulation, TwoConnectedRegionsWithLanding) {
    let stair = u_stair();
    (simulation_on(&stair.geometry, model()), stair)
}

fn add_agent(sim: &Simulation, xy: Xy, region_id: RegionId, route: RouteId) -> AgentId {
    let location = at(sim, xy, region_id);
    let state = State::default().into();
    sim.add_agent(&location, route, None, state, String::new())
        .unwrap()
}

fn add_exit(sim: &Simulation, outline: &[Xy], region_id: RegionId) -> StageId {
    let description = StageDescription {
        kind: StageKind::Exit,
        areas: vec![area(outline, region_id)],
    };
    sim.add_stage(&description, String::new()).unwrap()
}

/// A 5 x 5 room with a slit in its east wall, 6 cm wide and 2 m deep: wide enough for a thin agent
/// to stand in, too narrow for a cell of the floor field, so no route leads out of it.
pub fn room_with_a_slit() -> SingleRoom {
    let outline = [
        (0., 0.),
        (5., 0.),
        (5., 2.47),
        (7., 2.47),
        (7., 2.53),
        (5., 2.53),
        (5., 5.),
        (0., 5.),
    ];
    from_polygon(ring(&outline), vec![])
}

pub const IN_THE_SLIT: Xy = (6.9, 2.5);
/// Radius of an agent that fits into the slit.
const THIN: f64 = 0.01;

fn thin_state() -> State {
    State {
        radius: THIN,
        ..State::default()
    }
}

// MultiStoreySimulation

#[test]
fn runs_on_a_multi_storey_surface() {
    let (sim, stair) = on_the_u_stair();
    let (route, _) = route_to(&sim, STACKED_POINT, stair.room_2).unwrap();

    let id = add_agent(&sim, (2., 2.), stair.room_1, route);
    assert_eq!(sim.agent_count().unwrap(), 1);
    sim.iterate().unwrap();

    // Heading for the stair, which is the only way up: over there in plan, and still on the ground
    // floor.
    let agent = sim.agent(id).unwrap();
    assert!(agent.route_orientation.x > 0.0);
    assert_eq!(agent.location.z(), 0.0);
}

#[test]
fn an_agent_is_put_in_the_region_it_names() {
    let (sim, stair) = on_the_u_stair();
    let (route, _) = route_to(&sim, STACKED_POINT, stair.room_2).unwrap();

    let downstairs = add_agent(&sim, STACKED_POINT, stair.room_1, route);
    let upstairs = add_agent(&sim, STACKED_POINT, stair.room_2, route);

    let location = |id| sim.agent(id).unwrap().location;
    assert_eq!(location(downstairs).region(), stair.room_1);
    assert_eq!(location(upstairs).region(), stair.room_2);
    assert!((location(upstairs).z() - 3.0).abs() < 1e-9);
}

#[test]
fn a_stage_is_put_in_the_region_it_names() {
    let (sim, stair) = on_the_u_stair();
    let (up_route, _) = route_to(&sim, STACKED_POINT, stair.room_2).unwrap();
    let (down_route, _) = route_to(&sim, STACKED_POINT, stair.room_1).unwrap();

    // Upstairs, the waypoint is only reached over the stair to the east.
    let id = add_agent(&sim, (2., 2.), stair.room_1, up_route);
    sim.iterate().unwrap();
    assert!(sim.agent(id).unwrap().route_orientation.x > 0.5);

    // Downstairs, it is in plain sight. Floor field directions follow a gradient on a grid, so
    // straight ahead holds only up to the grid.
    sim.reroute(id, down_route, None).unwrap();
    sim.iterate().unwrap();
    let agent = sim.agent(id).unwrap();
    let target = Point::new(STACKED_POINT.0, STACKED_POINT.1);
    let off = agent.route_orientation - (target - agent.location.xy()).normalized();
    assert!(off.x.abs() < 1e-2 && off.y.abs() < 1e-2, "{off}");
}

#[test]
fn agents_in_range_are_the_ones_on_the_floor_of_the_location() {
    let (sim, stair) = on_the_u_stair();
    let (route, _) = route_to(&sim, (5., 5.), stair.room_1).unwrap();
    for room in [stair.room_1, stair.room_2] {
        add_agent(&sim, STACKED_POINT, room, route);
    }
    let ids: Vec<_> = sim.agents().unwrap().iter().map(|agent| agent.id).collect();

    for (id, room) in ids.into_iter().zip([stair.room_1, stair.room_2]) {
        let from = at(&sim, (2., 11.), room);
        assert_eq!(sim.agents_in_range(&from, 2.0).unwrap(), [id]);
    }
}

#[test]
fn agents_in_a_polygon_are_the_ones_in_its_region() {
    let (sim, stair) = on_the_u_stair();
    let (route, _) = route_to(&sim, (5., 5.), stair.room_1).unwrap();
    let downstairs = add_agent(&sim, STACKED_POINT, stair.room_1, route);
    let upstairs = add_agent(&sim, STACKED_POINT, stair.room_2, route);
    let square = Polygon::new(&rectangle_points((1., 9.), (3., 11.))).unwrap();

    let inside = |room| sim.agents_in_polygon(&square, room).unwrap();
    assert_eq!(inside(stair.room_1), [downstairs]);
    assert_eq!(inside(stair.room_2), [upstairs]);
}

struct Climb {
    heights: Vec<f64>,
    positions: Vec<Point>,
}

/// Heights and positions of agent `id`, one per step, until `done` or 6000 steps have passed.
fn climb(sim: &Simulation, id: AgentId, done: impl Fn() -> bool) -> Climb {
    let mut climb = Climb {
        heights: Vec::new(),
        positions: Vec::new(),
    };
    while climb.heights.len() < 6000 && !done() {
        let location = sim.agent(id).unwrap().location;
        climb.heights.push(location.z());
        climb.positions.push(location.xy());
        sim.iterate().unwrap();
    }
    climb
}

impl Climb {
    /// From the ground floor up to the upper one at z = 3, never back down, and without stalling: a
    /// phantom wall over or under the agent would show as one that stops making headway.
    fn check_climbed_without_stalling(&self) {
        assert_eq!(self.heights[0], 0.0);
        for (i, step) in self.heights.windows(2).enumerate() {
            assert!(step[1] >= step[0] - 1e-9, "dropped at step {i}: {step:?}");
        }
        assert!(*self.heights.last().unwrap() >= 3.0 - 1e-9);
        let positions: Vec<_> = self.positions.iter().step_by(100).collect();
        for pair in positions.windows(2) {
            let walked = (*pair[1] - *pair[0]).norm();
            assert!(walked > 0.05, "stalled around {}", pair[1]);
        }
    }
}

#[test]
fn walking_up_the_u_stair_to_the_exit_above() {
    let (sim, stair) = on_the_u_stair();
    // The exit lies on the upper floor, and the agent starts on the ground floor directly below it
    // -- inside its outline in plan. The only way there: east to the stairwell, up both flights, and
    // back west on the upper floor.
    let outline = [(0., 4.), (3., 4.), (3., 8.), (0., 8.)];
    let exit = add_exit(&sim, &outline, stair.room_2);
    let route = sim.add_route(&[fixed(None, exit)], String::new()).unwrap();
    let id = add_agent(&sim, (2., 6.), stair.room_1, route);

    let walked = climb(&sim, id, || sim.agent_count().unwrap() == 0);

    assert_eq!(sim.agent_count().unwrap(), 0, "never made it to the exit");
    // Standing under the exit is not standing in it.
    assert!(
        walked.heights.len() > 1,
        "left through the floor above, on the first step"
    );
    walked.check_climbed_without_stalling();
}

#[test]
fn steered_up_the_u_stair_to_the_floor_above() {
    let (sim, stair) = on_the_u_stair();
    // The same way as to the exit above, steered towards a single place.
    let target = at(&sim, (2., 6.), stair.room_2);
    let from = at(&sim, (2., 6.), stair.room_1);
    let state = State::default().into();
    let id = sim.add_steered_agent(&from, &target, state, String::new());
    let id = id.unwrap();

    let arrived = || {
        let here = sim.agent(id).unwrap().location;
        here.region() == stair.room_2 && (here.xy() - target.xy()).norm() < 0.2
    };
    let walked = climb(&sim, id, arrived);

    assert!(arrived(), "never made it to the target");
    walked.check_climbed_without_stalling();
}

// Simulation

#[test]
fn agents_behind_a_wall_are_not_in_range() {
    let room = rectangle_with_hole((0., 0.), (20., 10.), (9., 2.), (11., 8.));
    let room = InARoom::new(&room, model());
    let (route, _) = room.route_to((2., 2.));
    let beside = room.add_agent((8., 1.), route).unwrap();
    room.add_agent((12., 5.), route).unwrap();

    let found = room.sim.agents_in_range(&room.at((8., 5.)), 4.5);
    assert_eq!(found.unwrap(), [beside]);
}

#[test]
fn an_exit_may_be_concave() {
    let l_shape = [(2., 2.), (6., 2.), (6., 4.), (4., 4.), (4., 6.), (2., 6.)];
    InARoom::flat().stage(StageKind::Exit, &l_shape);
}

const SQUARE: [Xy; 4] = [(2., 2.), (4., 2.), (4., 4.), (2., 4.)];

#[test]
fn a_stage_in_an_unknown_region_is_rejected() {
    let description = StageDescription {
        kind: StageKind::Exit,
        areas: vec![area(&SQUARE, RegionId(99))],
    };
    let added = InARoom::flat().sim.add_stage(&description, String::new());
    assert!(added.is_err());
}

/// Row-major index of the cell that `xy` lies in.
fn cell_of(info: &GridInfo, (x, y): Xy) -> usize {
    let col = ((x - info.origin.x) / info.cell_size) as usize;
    let row = ((y - info.origin.y) / info.cell_size) as usize;
    row * info.width as usize + col
}

/// Travel time of the cell of `grid` that `xy` lies in.
fn time_at(grid: &TravelTimeGrid, xy: Xy) -> f64 {
    grid.values[cell_of(&grid.info, xy)]
}

const LEFT_STRIP: [Xy; 4] = [(0., 0.), (1., 0.), (1., 20.), (0., 20.)];

#[test]
fn reports_the_travel_times_to_a_stage() {
    let flat = InARoom::flat();
    let exit = flat.stage(StageKind::Exit, &LEFT_STRIP);

    let grids = flat.sim.travel_times(exit).unwrap();
    assert_eq!(grids.len(), 1);
    let grid = &grids[&flat.room_id];

    assert_eq!(grid.values.len(), grid.info.cell_count());
    // The grid covers the whole room.
    let GridInfo {
        origin, cell_size, ..
    } = grid.info;
    assert!(origin.x <= 0.0 && origin.y <= 0.0);
    assert!(origin.x + f64::from(grid.info.width) * cell_size >= 20.0);
    assert!(origin.y + f64::from(grid.info.height) * cell_size >= 20.0);
    assert_eq!(time_at(grid, (0.5, 10.)), 0.0, "inside the exit");
    assert!(time_at(grid, (19.5, 10.)) > time_at(grid, (10., 10.)));
    assert!(time_at(grid, (10., 10.)) > 0.0);

    assert_eq!(grid.directions.len(), grid.values.len());
    let direction_at = |xy| grid.directions[cell_of(&grid.info, xy)];
    let direction = direction_at((10., 10.));
    assert!(direction.x < -0.99, "towards the exit on the left");
    assert_eq!(direction_at((0.5, 10.)), Vector::ZERO, "inside the exit");
}

#[test]
fn reports_the_travel_time_from_a_location() {
    let flat = InARoom::flat();
    let exit = flat.stage(StageKind::Exit, &LEFT_STRIP);
    let grids = flat.sim.travel_times(exit).unwrap();
    let grid = &grids[&flat.room_id];

    let from = |xy| flat.sim.travel_time(exit, &flat.at(xy)).unwrap();
    assert_eq!(from((0.5, 10.)), 0.0);
    assert_eq!(from((10., 10.)), time_at(grid, (10., 10.)));
}

#[test]
fn lists_its_stages_in_ascending_order() {
    let flat = InARoom::flat();
    let exit = flat.stage(StageKind::Exit, &SQUARE);
    let waypoint = flat.stage(StageKind::Waypoint, &SQUARE);
    assert_eq!(flat.sim.stage_ids().unwrap(), [exit, waypoint]);
}

const UPSTAIRS: [Xy; 4] = [(1., 9.), (3., 9.), (3., 11.), (1., 11.)];

#[test]
fn reports_the_travel_times_of_every_region() {
    let (sim, stair) = on_the_u_stair();
    let exit = add_exit(&sim, &UPSTAIRS, stair.room_2);

    let grids = sim.travel_times(exit).unwrap();

    assert_eq!(grids.len(), stair.geometry.region_count());
    for (region_id, grid) in grids {
        assert_eq!(grid.values.len(), grid.info.cell_count(), "{region_id}");
        let shortest = grid.values.iter().copied().fold(f64::INFINITY, f64::min);
        // Only the exit's own region holds cells inside it.
        assert!(shortest >= 0.0);
        assert_eq!(shortest == 0.0, region_id == stair.room_2, "{region_id}");
    }
}

/// The values of `grid`, each multiplied by `factor`.
fn scaled(grid: &SpeedGrid, factor: f64) -> Vec<f64> {
    grid.values.iter().map(|value| value * factor).collect()
}

#[test]
fn reports_the_default_speed_field_of_every_region() {
    let (sim, stair) = on_the_u_stair();
    let region_count = stair.geometry.region_count();
    let exit = add_exit(&sim, &UPSTAIRS, stair.room_2);

    let defaults = sim.default_speed_fields().unwrap();
    let travel_times = sim.travel_times(exit).unwrap();
    assert_eq!(defaults.len(), region_count);
    for (region_id, grid) in defaults {
        let times = &travel_times[&region_id];
        assert_eq!(grid.info, times.info, "region {region_id}");
        assert_eq!(sim.grid_info(region_id).unwrap(), grid.info);
        assert_eq!(grid.values.len(), grid.info.cell_count());
        // Walkable cells, and only those, have a speed and a finite travel time.
        for (cell, (speed, time)) in grid.values.iter().zip(&times.values).enumerate() {
            let walkable = time.is_finite();
            assert_eq!(*speed > 0.0, walkable, "region {region_id}, cell {cell}");
        }
    }
    let custom = sim.custom_speed_fields(exit).unwrap();
    assert_eq!(custom.len(), region_count);
    assert!(custom.values().all(Option::is_none));
}

/// How speeds change travel times is the floor field's to test (libfloorfield); here only which
/// stage is routed with which speed field.
#[test]
fn speed_fields_reach_their_stages() {
    let flat = InARoom::flat();
    let (sim, room) = (&flat.sim, flat.room_id);
    let custom = flat.stage(StageKind::Exit, &LEFT_STRIP);
    let right = [(19., 0.), (20., 0.), (20., 20.), (19., 20.)];
    let other = flat.stage(StageKind::Exit, &right);
    let time = |stage| time_at(&sim.travel_times(stage).unwrap()[&room], (10., 10.));
    let custom_field = |stage| {
        let field = sim.custom_speed_fields(stage).unwrap().remove(&room);
        let field = field.unwrap().map(|grid| grid.values);
        let has_field = sim.has_custom_speed_field(stage, room).unwrap();
        assert_eq!(field.is_some(), has_field);
        field
    };
    let defaults = sim.default_speed_fields().unwrap().remove(&room).unwrap();
    let custom_initial = time(custom);
    let other_initial = time(other);

    // A custom speed field reaches its own stage only.
    sim.set_custom_speed_field(custom, room, &scaled(&defaults, 2.0))
        .unwrap();
    assert_eq!(custom_field(custom), Some(scaled(&defaults, 2.0)));
    assert_eq!(custom_field(other), None);
    let custom_faster = time(custom);
    assert!(custom_faster < custom_initial);
    assert_eq!(time(other), other_initial);

    // The default reaches every stage but the one with a custom speed field.
    sim.set_default_speed_field(room, &scaled(&defaults, 4.0))
        .unwrap();
    let new_defaults = &sim.default_speed_fields().unwrap()[&room];
    assert_eq!(new_defaults.values, scaled(&defaults, 4.0));
    assert!(time(other) < other_initial);
    assert_eq!(time(custom), custom_faster);

    // Without its custom speed field, the stage follows the default again.
    sim.clear_custom_speed_field(custom, room).unwrap();
    assert_eq!(custom_field(custom), None);
    assert!(time(custom) < custom_faster);
}

#[test]
fn invalid_speed_fields_are_rejected() {
    let flat = InARoom::flat();
    let (sim, room) = (&flat.sim, flat.room_id);
    let exit = flat.stage(StageKind::Exit, &LEFT_STRIP);
    let defaults = &sim.default_speed_fields().unwrap()[&room].values;

    let too_short = &defaults[..defaults.len() - 1];
    // Which values are allowed is the floor field's to test; one is enough to see its error come
    // through.
    let mut zero = defaults.clone();
    *zero.iter_mut().find(|speed| **speed > 0.0).unwrap() = 0.0;
    for invalid in [too_short, &zero] {
        assert!(sim.set_default_speed_field(room, invalid).is_err());
        assert!(sim.set_custom_speed_field(exit, room, invalid).is_err());
    }
    assert_eq!(&sim.default_speed_fields().unwrap()[&room].values, defaults);
    assert!(!sim.has_custom_speed_field(exit, room).unwrap());

    let unknown = |result: Result<()>| {
        let error = fails_with(result, "Unknown region ID 99");
        assert!(matches!(error, Error::NotFound(_)));
    };
    let region = RegionId(99);
    unknown(sim.grid_info(region).map(drop));
    unknown(sim.set_default_speed_field(region, defaults));
    unknown(sim.set_custom_speed_field(exit, region, defaults));
    unknown(sim.has_custom_speed_field(exit, region).map(drop));
    unknown(sim.clear_custom_speed_field(exit, region));
}

/// The switchback stair straight from a surface mesh, the way an OBJ file arrives: a geometry with
/// no authored regions, which a simulation does not take. MeshBuiltSimulation, IsRejected
#[test]
fn mesh_built_is_rejected() {
    let geometry = Geometry::new(mesh_fixtures::switchback_stair(false)).unwrap();
    let options = FloorfieldOptions::default();
    let sim = Simulation::new(Box::new(model()), geometry, 0.01, options);
    assert!(matches!(sim.err(), Some(Error::Internal(_))));
}

#[test]
fn a_location_that_cannot_be_routed_is_rejected_wherever_it_is_handed_in() {
    let room = InARoom::new(&room_with_a_slit(), model());
    let sim = &room.sim;
    let (route, stage) = room.route_to((2., 2.));
    let spot = room.at(IN_THE_SLIT);
    let fine = room.at((4., 4.));
    #[track_caller]
    fn rejected<T>(result: Result<T>, what: &str) {
        let error = fails_with(result, "cannot be routed");
        assert!(error.to_string().starts_with(what), "{error}");
    }
    let steer = |from, to| sim.add_steered_agent(from, to, thin_state().into(), String::new());

    let added = room.add_agent_with(IN_THE_SLIT, route, None, thin_state(), "");
    rejected(added, "location");
    rejected(steer(&spot, &fine), "location");
    rejected(steer(&fine, &spot), "steer_to");
    assert_eq!(sim.agent_count().unwrap(), 0);

    let id = room.add_agent_with((4., 4.), route, None, thin_state(), "");
    rejected(sim.reroute_to_location(id.unwrap(), &spot), "steer_to");
    rejected(sim.travel_time(stage, &spot), "location");
    sim.iterate().unwrap();
}

#[test]
fn agents_in_range_need_no_routable_location() {
    let room = InARoom::new(&room_with_a_slit(), model());
    let (route, _) = room.route_to((2., 2.));
    // In plain sight of the slit, along its axis.
    let id = room.add_agent_with((4.6, 2.5), route, None, thin_state(), "");

    let found = room.sim.agents_in_range(&room.at(IN_THE_SLIT), 2.5);
    assert_eq!(found.unwrap(), [id.unwrap()]);
}

#[test]
fn a_location_on_a_seam_can_be_routed() {
    let rooms = two_rooms();
    let sim = simulation_on(&rooms.geometry, model());
    let (route, _) = route_to(&sim, (2., 2.), rooms.room_1).unwrap();

    add_agent(&sim, (10., 5.), rooms.room_1, route);
    sim.iterate().unwrap();
}

/// SimulationClose
#[test]
fn rejects_further_use() {
    let flat = InARoom::flat();
    let (sim, room) = (&flat.sim, flat.room_id);
    let (route, stage) = flat.route_to((15., 15.));
    let here = flat.at((5., 5.));
    let id = flat.add_agent((5., 5.), route).unwrap();
    sim.iterate().unwrap();

    sim.close().unwrap();

    #[track_caller]
    fn closed<T>(result: Result<T>, operation: &str) {
        let text = format!("{operation} is not allowed in state Closed");
        assert_eq!(fails_with(result, &text).to_string(), text);
    }
    let state = || State::default().into();
    let add = sim.add_agent(&here, route, None, state(), String::new());
    let steer = sim.add_steered_agent(&here, &here, state(), String::new());
    closed(sim.iterate(), "iterate");
    closed(sim.agent(id), "agent");
    closed(sim.agent_mut(id), "agent");
    closed(add, "add_agent");
    closed(steer, "add_agent");
    closed(route_to(sim, (10., 10.), room), "add_target");
    closed(sim.add_route(&[], String::new()), "add_route");
    closed(sim.reroute(id, route, None), "reroute");
    closed(sim.reroute_to_stage(id, stage), "reroute");
    closed(sim.reroute_to_location(id, &here), "reroute");
    closed(sim.mark_agent_for_removal(id), "mark_agent_for_removal");
    closed(sim.reached_targets(), "reached_targets");
    closed(sim.removed_agents(), "removed_agents");
    // The stage outlives close, its destination's floor field does not.
    closed(sim.travel_times(stage), "travel_times");
    closed(sim.travel_time(stage, &here), "travel_time");
    closed(sim.custom_speed_fields(stage), "custom_speed_fields");
    closed(
        sim.has_custom_speed_field(stage, room),
        "has_custom_speed_field",
    );
    closed(
        sim.set_custom_speed_field(stage, room, &[]),
        "set_custom_speed_field",
    );
    closed(
        sim.clear_custom_speed_field(stage, room),
        "clear_custom_speed_field",
    );
    closed(sim.default_speed_fields(), "default_speed_fields");
    closed(
        sim.set_default_speed_field(room, &[]),
        "set_default_speed_field",
    );
    closed(sim.grid_info(room), "grid_info");
    closed(sim.get_location(Point::new(5., 5.), room), "get_location");
    closed(sim.geo(), "geo");
    closed(sim.clock(), "clock");
    closed(sim.set_tracing(false), "set_tracing");
    closed(sim.agent_count(), "agent_count");
    closed(sim.elapsed_time(), "elapsed_time");
    closed(sim.dt(), "dt");
    closed(sim.iteration(), "iteration");
    closed(sim.agents_in_range(&here, 1.0), "agents_in_range");
    let polygon = Polygon::new(&rectangle_points((1., 1.), (2., 2.))).unwrap();
    closed(sim.agents_in_polygon(&polygon, room), "agents_in_polygon");
    closed(sim.agent_named("anna"), "agent_named");
    closed(sim.has_agent(id), "has_agent");
    closed(sim.agents(), "agents");
    closed(sim.model_type(), "model_type");
    closed(sim.stage(stage), "target");
    closed(sim.stage_ids(), "targets");
    closed(sim.route(route), "route");
    closed(sim.route_ids(), "route_ids");
    closed(sim.check_can_enter("anything"), "anything");
    sim.check_not_running("anything").unwrap();
    sim.close().unwrap();
    // The timer still answers.
    sim.push_timer("after", 0);
    sim.pop_timer("after");
    assert!(sim.timer_durations().contains_key("after"));
}

// AddAgent

#[test]
fn an_agent_that_cannot_be_routed_is_not_added() {
    let room = InARoom::new(&room_with_a_slit(), model());
    let sim = &room.sim;
    let (route, stage) = room.route_to((2., 2.));

    let added = room.add_agent_with(IN_THE_SLIT, route, None, thin_state(), "anna");
    fails_with(added, "cannot be routed");

    assert_eq!(sim.agent_count().unwrap(), 0);
    assert_eq!(sim.agent_named("anna").unwrap(), None);
    let near = sim.agents_in_range(&room.at((4.9, 2.5)), 3.0);
    assert_eq!(near.unwrap(), []);
    assert_eq!(sim.stage(stage).unwrap().count_targeting(), 0);
    assert_eq!(sim.reached_targets().unwrap(), []);
    sim.iterate().unwrap();
}

/// A flat room whose model runs hooks, and a route there.
fn hooked_room() -> (InARoom, RouteId) {
    let room = rectangle((0., 0.), (20., 20.));
    let room = InARoom::new(&room, HookedModel::new());
    let (route, _) = room.route_to((18., 18.));
    (room, route)
}

/// Expects that `add_agent`, called again from a hook of the model while an agent is being added, is
/// rejected and leaves the agent being added as it is.
fn expect_add_agent_is_rejected_from(hook: Hook) {
    let (room, route) = hooked_room();
    let room = Rc::new(room);
    let reentered = Rc::new(Cell::new(false));
    let add_anna =
        move |room: &InARoom, xy| room.add_agent_with(xy, route, None, State::default(), "anna");
    set_hook(hook, {
        let (room, reentered) = (Rc::clone(&room), Rc::clone(&reentered));
        move || {
            // An accepted call runs the hooks again.
            if reentered.replace(true) {
                return Ok(());
            }
            fails_with(
                add_anna(&room, (5., 5.)),
                "add_agent is not allowed while add_agent is running",
            );
            fails_with(
                room.sim.iterate(),
                "iterate is not allowed while add_agent is running",
            );
            fails_with(
                room.sim.close(),
                "close is not allowed while add_agent is running",
            );
            Ok(())
        }
    });

    let id = add_anna(&room, (2., 2.)).unwrap();

    assert!(reentered.get());
    assert_eq!(room.sim.agent_count().unwrap(), 1);
    assert_eq!(room.sim.agent_named("anna").unwrap(), Some(id));
    let here = room.sim.agent(id).unwrap().location.xy();
    assert_eq!(here, Point::new(2., 2.));
    clear_hooks();
}

#[test]
fn is_rejected_from_the_models_constraint_check() {
    expect_add_agent_is_rejected_from(Hook::Check);
}

#[test]
fn is_rejected_from_the_models_seeding() {
    expect_add_agent_is_rejected_from(Hook::Seed);
}

fn rejected() -> Result<()> {
    Err(Error::Simulation("rejected".to_owned()))
}

#[test]
fn is_allowed_again_after_an_agent_was_rejected() {
    let (room, route) = hooked_room();
    set_hook(Hook::Check, rejected);
    fails_with(room.add_agent((2., 2.), route), "rejected");
    clear_hooks();
    room.add_agent((2., 2.), route).unwrap();
    room.sim.iterate().unwrap();
}

#[test]
fn a_rejected_agent_takes_no_turn_and_targets_no_stage() {
    let (room, _) = hooked_room();
    let (_, wp1) = room.route_to((16., 4.));
    let (_, wp2) = room.route_to((16., 16.));
    let in_turn = RouteTransitionDescription {
        source: None,
        transition: TransitionDescription::round_robin(vec![(wp1, 1), (wp2, 1)]).unwrap(),
    };
    let route = room.sim.add_route(&[in_turn], String::new()).unwrap();
    let first_stage = |xy| {
        let id = room.add_agent(xy, route)?;
        room.sim.agent(id).map(|agent| agent.stage_id().unwrap())
    };

    set_hook(Hook::Seed, rejected);
    fails_with(first_stage((2., 2.)), "rejected");
    clear_hooks();
    assert_eq!(room.sim.stage(wp1).unwrap().count_targeting(), 0);

    assert_eq!(first_stage((2., 2.)).unwrap(), wp1);
    assert_eq!(first_stage((4., 2.)).unwrap(), wp2);
    assert_eq!(first_stage((6., 2.)).unwrap(), wp1);
}

// AgentRngSeeding

/// A simulation whose model gives every agent a random number stream, ready to take agents.
struct SeededRoom {
    room: InARoom,
    route: RouteId,
}

impl SeededRoom {
    const SEED: u64 = 1234;

    fn new(room: &SingleRoom) -> Self {
        let model = AnticipationVelocityModel::new(0.3, Self::SEED);
        let room = InARoom::new(room, model);
        let (route, _) = room.route_to((1., 4.));
        Self { room, route }
    }

    fn flat() -> Self {
        Self::new(&rectangle((0., 0.), (20., 20.)))
    }

    fn add(&self, xy: Xy, state: &AnticipationVelocityModelState) -> Result<AgentId> {
        let location = self.room.at(xy);
        let state = (*state).into();
        let sim = &self.room.sim;
        sim.add_agent(&location, self.route, None, state, String::new())
    }

    /// Whether agent `id` got the stream of the `index`-th agent taking one from the sequence.
    fn has_stream(&self, id: AgentId, index: usize) -> bool {
        let mut sequence = AgentRngSeeder::new(Self::SEED);
        for _ in 0..index {
            sequence.next_stream();
        }
        let agent = self.room.sim.agent(id).unwrap();
        AnticipationVelocityModelState::of(&agent.state)
            .unwrap()
            .rng
            == Some(sequence.next_stream())
    }
}

fn plain() -> AnticipationVelocityModelState {
    AnticipationVelocityModelState::default()
}

#[test]
fn agents_added_from_the_same_state_get_their_own_streams() {
    let world = SeededRoom::flat();
    let shared = plain();
    let first = world.add((2., 2.), &shared).unwrap();
    let second = world.add((6., 2.), &shared).unwrap();
    assert!(world.has_stream(first, 0));
    assert!(world.has_stream(second, 1));
}

#[test]
fn a_rejected_agent_uses_up_no_stream() {
    let world = SeededRoom::flat();
    let mut invalid = plain();
    invalid.radius = -1.0;
    assert!(world.add((2., 2.), &invalid).is_err());
    let id = world.add((2., 2.), &plain()).unwrap();
    assert!(world.has_stream(id, 0));
}

#[test]
fn an_agent_that_cannot_be_routed_uses_up_no_stream() {
    let world = SeededRoom::new(&room_with_a_slit());
    let mut state = plain();
    state.radius = THIN;
    fails_with(world.add(IN_THE_SLIT, &state), "cannot be routed");
    let id = world.add((4., 4.), &plain()).unwrap();
    assert!(world.has_stream(id, 0));
}

#[test]
fn a_removed_agents_stream_is_not_handed_out_again() {
    let world = SeededRoom::flat();
    let removed = world.add((2., 2.), &plain()).unwrap();
    world.add((6., 2.), &plain()).unwrap();
    world.room.sim.mark_agent_for_removal(removed).unwrap();
    world.room.sim.iterate().unwrap();
    assert_eq!(world.room.sim.agent_count().unwrap(), 1);
    let id = world.add((10., 2.), &plain()).unwrap();
    assert!(world.has_stream(id, 2));
}
