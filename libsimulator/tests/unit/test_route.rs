// SPDX-License-Identifier: LGPL-3.0-or-later
use std::collections::BTreeSet;

use simulator::{
    Error, Result,
    floorfield_routing_engine::{FloorfieldOptions, FloorfieldRoutingEngine},
    generic_agent::AgentId,
    kernel::Point,
    polygon::Polygon,
    records::{ReachedTarget, RemovalRecord, TargetReachedRecord},
    route::{
        RoundRobinTransition, RouteId, RouteTransitionDescription, Transition,
        TransitionDescription,
    },
    stage::{Stage, StageId, StageKind},
    stage_description::StageDescription,
    stage_manager::StageManager,
};

use crate::{
    geometry_fixtures::{Xy, rectangle, rectangle_points},
    simulation_fixtures::{InARoom, State, area, fails_with, fixed, square},
};

/// Some waypoints, all in the same place.
fn stages<const COUNT: usize>() -> (StageManager, [StageId; COUNT]) {
    let room = rectangle((-10., -10.), (10., 10.));
    let options = FloorfieldOptions::default();
    let mut engine = FloorfieldRoutingEngine::new(&room.geometry, options).unwrap();
    let area = Polygon::new(&rectangle_points((-1., -1.), (1., 1.))).unwrap();
    let pieces = room.geometry.clip_to_region(&area, room.room_id).unwrap();
    let mut manager = StageManager::default();
    let ids = std::array::from_fn(|_| {
        let destination = engine.register_destination(&pieces).unwrap();
        let stage = Stage::new(StageKind::Waypoint, destination, String::new());
        manager.add_stage(stage).unwrap()
    });
    (manager, ids)
}

// FixedTransition

#[test]
fn next_is_correct() {
    let (stages, [stage]) = stages();
    let mut sut = Transition::new(&TransitionDescription::Fixed(stage), &stages).unwrap();

    for _ in 0..20 {
        assert_eq!(sut.next_stage(&stages).unwrap(), stage);
    }
}

// RoundRobinTransition

#[test]
fn simple_next_is_correct() {
    let ids = [(); 3].map(|()| StageId::unique());
    let mut sut = RoundRobinTransition::new(&ids.map(|id| (id, 1))).unwrap();

    for _ in 0..5 {
        for stage in ids {
            assert_eq!(sut.next_stage(), stage);
        }
    }
}

#[test]
fn weighted_round_robin_interleaves() {
    let [s1, s2, s3] = [(); 3].map(|()| StageId::unique());
    let mut sut = RoundRobinTransition::new(&[(s1, 1), (s2, 2), (s3, 3)]).unwrap();

    for _ in 0..5 {
        for stage in [s3, s2, s1, s3, s2, s3] {
            assert_eq!(sut.next_stage(), stage);
        }
    }
}

#[test]
fn only_the_ratio_of_the_weights_matters() {
    let [s1, s2] = [(); 2].map(|()| StageId::unique());
    let mut small = RoundRobinTransition::new(&[(s1, 3), (s2, 2)]).unwrap();
    let mut large = RoundRobinTransition::new(&[(s1, 60), (s2, 40)]).unwrap();

    for _ in 0..20 {
        assert_eq!(small.next_stage(), large.next_stage());
    }
}

#[test]
fn zero_weight_gives_exception() {
    let error = RoundRobinTransition::new(&[(StageId::unique(), 0)]).unwrap_err();
    assert!(matches!(error, Error::Internal(_)));
}

#[test]
fn too_large_weight_gives_exception() {
    let weight = RoundRobinTransition::MAX_WEIGHT + 1;
    let error = RoundRobinTransition::new(&[(StageId::unique(), weight)]).unwrap_err();
    assert!(matches!(error, Error::Simulation(_)));
    let weight = RoundRobinTransition::MAX_WEIGHT;
    assert!(RoundRobinTransition::new(&[(StageId::unique(), weight)]).is_ok());
}

/// LeastTargetedTransition, NextIsCorrect
#[test]
fn least_targeted_next_is_correct() {
    let (mut stages, ids) = stages::<3>();
    let description = TransitionDescription::least_targeted(ids.to_vec()).unwrap();
    let mut sut = Transition::new(&description, &stages).unwrap();

    let mut next_with = |targeting: [usize; 3]| {
        for (id, count) in ids.into_iter().zip(targeting) {
            while stages.stage(id).unwrap().count_targeting() > 0 {
                stages.handle_remove_agent(id).unwrap();
            }
            for _ in 0..count {
                stages.handle_new_agent(id).unwrap();
            }
        }
        sut.next_stage(&stages).unwrap()
    };
    assert_eq!(next_with([3, 2, 1]), ids[2]);
    assert_eq!(next_with([1, 1, 1]), ids[0]);
    assert_eq!(next_with([5, 1, 5]), ids[1]);
}

/// Not in the C++ suite.
#[test]
fn transitions_need_targets_that_exist() {
    let unknown = StageId::unique();
    let (stages, []) = stages();
    let error = Transition::new(&TransitionDescription::Fixed(unknown), &stages).unwrap_err();
    assert!(matches!(error, Error::NotFound(_)));

    fails_with(
        TransitionDescription::fixed(StageId::from(0)),
        "Fixed transition target id is invalid.",
    );
    fails_with(
        TransitionDescription::round_robin(vec![]),
        "A round robin transition needs at least one target.",
    );
    fails_with(
        TransitionDescription::round_robin(vec![(unknown, 1), (StageId::from(0), 1)]),
        "Round robin transition target id is invalid.",
    );
    fails_with(
        TransitionDescription::least_targeted(vec![]),
        "A least targeted transition needs at least one target.",
    );
    fails_with(
        TransitionDescription::least_targeted(vec![StageId::from(0)]),
        "Least targeted transition target id is invalid.",
    );
}

impl InARoom {
    fn named_waypoint(&self, center: Xy, name: &str) -> StageId {
        self.named_stage(StageKind::Waypoint, center, name)
    }

    fn named_stage(&self, kind: StageKind, center: Xy, name: &str) -> StageId {
        let areas = vec![square(center, self.room_id)];
        let description = StageDescription { kind, areas };
        self.sim.add_stage(&description, name.to_owned()).unwrap()
    }

    fn waypoint(&self, center: Xy) -> StageId {
        self.named_waypoint(center, "")
    }

    fn exit(&self, center: Xy) -> StageId {
        self.named_stage(StageKind::Exit, center, "")
    }

    fn add_route(&self, transitions: &[RouteTransitionDescription]) -> Result<RouteId> {
        self.sim.add_route(transitions, String::new())
    }

    fn stage_of(&self, agent: AgentId) -> StageId {
        self.sim.agent(agent).unwrap().stage_id().unwrap()
    }

    fn reached(&self) -> Vec<TargetReachedRecord> {
        self.sim.reached_targets().unwrap()
    }

    fn iterate(&self) {
        self.sim.iterate().unwrap();
    }
}

fn round_robin(source: Option<StageId>, weights: &[(StageId, u64)]) -> RouteTransitionDescription {
    RouteTransitionDescription {
        source,
        transition: TransitionDescription::round_robin(weights.to_vec()).unwrap(),
    }
}

// AddRoute

#[test]
fn empty_is_rejected() {
    fails_with(InARoom::flat().add_route(&[]), "route is empty");
}

#[test]
fn without_a_transition_from_the_agent_location_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let wp2 = room.waypoint((10., 10.));
    fails_with(
        room.add_route(&[fixed(Some(wp1), wp2)]),
        "No transition leaves AGENT_LOCATION; add one, e.g. \
         jps.FixedTransition(jps.AGENT_LOCATION, ...).",
    );
}

#[test]
fn with_two_transitions_from_the_agent_location_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let wp2 = room.waypoint((10., 10.));
    fails_with(
        room.add_route(&[fixed(None, wp1), fixed(None, wp2)]),
        "2 transitions leave AGENT_LOCATION",
    );
}

#[test]
fn with_two_transitions_from_one_stage_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.named_waypoint((5., 5.), "wp1");
    let wp2 = room.waypoint((10., 10.));
    let wp3 = room.waypoint((15., 15.));
    fails_with(
        room.add_route(&[
            fixed(None, wp1),
            fixed(Some(wp1), wp2),
            fixed(Some(wp1), wp3),
        ]),
        &format!("Target {wp1} (name='wp1') has 2 outgoing transitions"),
    );
}

#[test]
fn with_a_transition_leaving_an_exit_is_rejected() {
    let room = InARoom::flat();
    let exit1 = room.named_stage(StageKind::Exit, (2., 2.), "exit1");
    let wp1 = room.waypoint((10., 10.));
    fails_with(
        room.add_route(&[fixed(None, exit1), fixed(Some(exit1), wp1)]),
        &format!("Target {exit1} (name='exit1') is an exit"),
    );
}

#[test]
fn with_a_stage_following_itself_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.named_waypoint((5., 5.), "wp1");
    let wp2 = room.waypoint((10., 10.));
    fails_with(
        room.add_route(&[fixed(None, wp1), fixed(Some(wp1), wp1)]),
        &format!("Target {wp1} (name='wp1') cannot follow itself; remove the self-transition"),
    );
    let in_turn = round_robin(Some(wp1), &[(wp1, 1), (wp2, 1)]);
    fails_with(
        room.add_route(&[fixed(None, wp1), in_turn]),
        "remove it from the targets",
    );
    let least_targeted = RouteTransitionDescription {
        source: Some(wp1),
        transition: TransitionDescription::least_targeted(vec![wp1, wp2]).unwrap(),
    };
    fails_with(
        room.add_route(&[fixed(None, wp1), least_targeted]),
        "remove it from the targets",
    );
}

#[test]
fn with_a_part_of_its_own_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let wp2 = room.named_waypoint((10., 10.), "wp2");
    let wp3 = room.waypoint((15., 15.));
    fails_with(
        room.add_route(&[fixed(None, wp1), fixed(Some(wp2), wp3)]),
        &format!(
            "Targets {wp2} (name='wp2'), {wp3} (name='') are not connected to the rest of the \
             route"
        ),
    );
}

#[test]
fn with_a_side_entry_or_a_loop_is_accepted() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let wp2 = room.waypoint((10., 10.));
    let wp3 = room.waypoint((15., 15.));
    // wp3 cannot be reached from the agent's location, but leads into the route.
    room.add_route(&[
        fixed(None, wp1),
        fixed(Some(wp1), wp2),
        fixed(Some(wp3), wp2),
    ])
    .unwrap();
    room.add_route(&[
        fixed(None, wp1),
        fixed(Some(wp1), wp2),
        fixed(Some(wp2), wp1),
    ])
    .unwrap();
}

#[test]
fn with_a_name_in_use_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let add = || room.sim.add_route(&[fixed(None, wp1)], "evacuation".into());
    add().unwrap();
    fails_with(add(), "'evacuation' is already used");
}

#[test]
fn the_empty_name_names_no_route_and_no_stage() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let wp2 = room.waypoint((15., 15.));
    let route = room.add_route(&[fixed(None, wp1)]).unwrap();
    let other = room.add_route(&[fixed(None, wp1)]).unwrap();

    for stage in [wp1, wp2] {
        assert_eq!(room.sim.stage(stage).unwrap().name, "");
    }
    for route in [route, other] {
        assert_eq!(room.sim.route(route).unwrap().name, "");
    }
}

// FollowRoute

#[test]
fn the_first_transition_chooses_the_first_stage() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 15.));
    let wp2 = room.waypoint((15., 15.));
    let route = room
        .add_route(&[round_robin(None, &[(wp1, 2), (wp2, 1)])])
        .unwrap();

    let first_stages =
        [2.0, 4.0, 6.0, 8.0].map(|x| room.stage_of(room.add_agent((x, 2.), route).unwrap()));
    assert_eq!(first_stages, [wp1, wp2, wp1, wp1]);
}

#[test]
fn a_given_first_stage_takes_no_turn_in_the_first_transition() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 15.));
    let wp2 = room.waypoint((15., 15.));
    let route = room
        .add_route(&[round_robin(None, &[(wp1, 1), (wp2, 1)])])
        .unwrap();

    let first = room.add_agent_with((2., 2.), route, Some(wp2), State::default(), "");
    assert_eq!(room.stage_of(first.unwrap()), wp2);
    let second = room.add_agent((4., 2.), route);
    assert_eq!(room.stage_of(second.unwrap()), wp1);
}

#[test]
fn a_first_stage_outside_the_route_is_rejected() {
    let room = InARoom::flat();
    let wp1 = room.named_waypoint((5., 15.), "wp1");
    let wp2 = room.named_waypoint((15., 15.), "wp2");
    let route = room.sim.add_route(&[fixed(None, wp1)], "to wp1".to_owned());
    let route = route.unwrap();
    fails_with(
        room.add_agent_with((2., 2.), route, Some(wp2), State::default(), ""),
        &format!("Target {wp2} (name='wp2') is not part of route {route} (name='to wp1')."),
    );
    assert_eq!(room.sim.agent_count().unwrap(), 0);
}

#[test]
fn an_agent_added_inside_its_first_stage_has_reached_it() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((2., 2.));
    let wp2 = room.waypoint((15., 15.));
    let route = room
        .add_route(&[fixed(None, wp1), fixed(Some(wp1), wp2)])
        .unwrap();
    let id = room.add_agent((2., 2.), route).unwrap();

    let [reached] = room.reached()[..] else {
        panic!("not one record");
    };
    assert_eq!(reached.agent_id, id);
    assert_eq!(reached.target, ReachedTarget::Stage(wp1));
    assert_eq!(reached.time, 0.0);
    assert_eq!(reached.location.xy(), Point::new(2., 2.));
    assert_eq!(room.stage_of(id), wp1, "moves on in the next iteration");

    room.iterate();
    assert_eq!(room.reached(), []);
    assert_eq!(room.stage_of(id), wp2);
}

#[test]
fn the_last_stage_is_reached_once() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((2., 2.));
    let route = room.add_route(&[fixed(None, wp1)]).unwrap();
    let id = room.add_agent((2., 2.), route).unwrap();
    assert_eq!(room.reached().len(), 1);

    room.iterate();
    assert_eq!(room.reached(), []);
    room.iterate();
    assert_eq!(room.reached(), []);
    assert_eq!(room.stage_of(id), wp1);
}

#[test]
fn a_stage_the_agent_stands_in_already_is_reached_in_the_next_step() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((2., 2.));
    let wp2 = room.waypoint((2., 2.));
    let route = room
        .add_route(&[
            fixed(None, wp1),
            fixed(Some(wp1), wp2),
            fixed(Some(wp2), wp1),
        ])
        .unwrap();
    room.add_agent((2., 2.), route).unwrap();

    for expected in [wp2, wp1, wp2] {
        room.iterate();
        let targets: Vec<_> = room.reached().iter().map(|record| record.target).collect();
        assert_eq!(targets, [ReachedTarget::Stage(expected)]);
    }
}

#[test]
fn an_agent_reaching_an_exit_leaves_at_the_beginning_of_the_next_iteration() {
    let room = InARoom::flat();
    let exit1 = room.exit((4., 2.));
    let route = room.add_route(&[fixed(None, exit1)]).unwrap();
    let id = room.add_agent((2., 2.), route).unwrap();

    while room.reached().is_empty() {
        assert!(room.sim.iteration().unwrap() < 1000);
        room.iterate();
    }
    let reached_at = room.reached()[0].time;
    assert!(room.sim.agent(id).unwrap().leaving);
    assert_eq!(room.sim.removed_agents().unwrap(), []);

    room.iterate();
    assert_eq!(room.sim.agent_count().unwrap(), 0);
    let removal = RemovalRecord {
        agent_id: id,
        exit: Some(exit1),
        time: reached_at,
    };
    assert_eq!(room.sim.removed_agents().unwrap(), [removal]);
}

#[test]
fn a_marked_agent_is_recorded_when_it_is_removed() {
    let room = InARoom::flat();
    let (route, _) = room.route_to((15., 15.));
    let id = room.add_agent((2., 2.), route).unwrap();
    room.iterate();

    room.sim.mark_agent_for_removal(id).unwrap();
    room.sim.mark_agent_for_removal(id).unwrap();
    assert_eq!(room.sim.removed_agents().unwrap(), []);

    room.iterate();
    assert_eq!(room.sim.agent_count().unwrap(), 0);
    let removal = RemovalRecord {
        agent_id: id,
        exit: None,
        time: room.sim.dt().unwrap(),
    };
    assert_eq!(room.sim.removed_agents().unwrap(), [removal]);
}

#[test]
fn an_agent_marked_after_reaching_an_exit_is_recorded_once() {
    let room = InARoom::flat();
    let exit1 = room.exit((2., 2.));
    let route = room.add_route(&[fixed(None, exit1)]).unwrap();
    let id = room.add_agent((2., 2.), route).unwrap();

    room.sim.mark_agent_for_removal(id).unwrap();
    room.iterate();
    assert_eq!(room.sim.agent_count().unwrap(), 0);
    let removals = room.sim.removed_agents().unwrap();
    assert_eq!(removals.len(), 1);
    assert_eq!(removals[0].exit, Some(exit1));
}

#[test]
fn a_leaving_agent_cannot_be_rerouted() {
    let room = InARoom::flat();
    let (to_wp1, wp1) = room.route_to((15., 15.));
    let to_exit = room.add_route(&[fixed(None, room.exit((2., 2.)))]).unwrap();
    let exited = room.add_agent((2., 2.), to_exit).unwrap();
    let marked = room.add_agent((8., 8.), to_wp1).unwrap();
    room.sim.mark_agent_for_removal(marked).unwrap();

    let leaves = "leaves the simulation";
    fails_with(room.sim.reroute(exited, to_wp1, None), leaves);
    fails_with(room.sim.reroute_to_stage(marked, wp1), leaves);
    let location = room.at((10., 10.));
    fails_with(room.sim.reroute_to_location(marked, &location), leaves);
}

#[test]
fn an_agent_name_is_free_again_once_its_agent_has_left() {
    let room = InARoom::flat();
    let route = room.add_route(&[fixed(None, room.exit((2., 2.)))]).unwrap();
    let add_anna = |xy: Xy| room.add_agent_with(xy, route, None, State::default(), "anna");
    let id = add_anna((2., 2.)).unwrap();
    let named = room.sim.agent_named("anna").unwrap();
    assert_eq!(named, Some(id), "still there, about to leave");
    fails_with(add_anna((5., 5.)), "'anna' is already used");

    room.iterate();
    assert_eq!(room.sim.agent_named("anna").unwrap(), None);
    add_anna((5., 5.)).unwrap();
}

#[test]
fn an_agent_carries_its_name() {
    let room = InARoom::flat();
    let (route, _) = room.route_to((15., 15.));
    let named = room.add_agent_with((2., 2.), route, None, State::default(), "anna");
    let unnamed = room.add_agent((5., 5.), route);
    assert_eq!(room.sim.agent(named.unwrap()).unwrap().name, "anna");
    assert_eq!(room.sim.agent(unnamed.unwrap()).unwrap().name, "");
}

#[test]
fn the_empty_name_names_no_agent() {
    let room = InARoom::flat();
    let (route, _) = room.route_to((15., 15.));
    room.add_agent((2., 2.), route).unwrap();
    room.add_agent((5., 5.), route).unwrap();
    assert_eq!(room.sim.agent_named("").unwrap(), None);
}

#[test]
fn reroute_within_the_route_jumps_to_the_stage() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((2., 2.));
    let wp2 = room.waypoint((15., 15.));
    let wp3 = room.waypoint((15., 5.));
    let route = room
        .add_route(&[
            fixed(None, wp1),
            fixed(Some(wp1), wp2),
            fixed(Some(wp2), wp3),
        ])
        .unwrap();
    let id = room.add_agent((2., 2.), route).unwrap();
    room.iterate();
    assert_eq!(room.stage_of(id), wp2);

    room.sim.reroute_to_stage(id, wp1).unwrap();
    assert_eq!(room.stage_of(id), wp1);
    room.iterate();
    assert_eq!(room.reached().len(), 1, "reached again after the step");
    assert_eq!(room.stage_of(id), wp1);
    room.iterate();
    assert_eq!(room.stage_of(id), wp2);
}

#[test]
fn a_reroute_is_reached_after_the_next_step_even_inside_the_target() {
    let room = InARoom::flat();
    let (route, _) = room.route_to((2., 2.));
    let id = room.add_agent((2., 2.), route).unwrap();
    room.iterate();
    let (other_route, wp2) = room.route_to((2., 2.));

    room.sim.reroute(id, other_route, None).unwrap();
    assert_eq!(room.reached(), []);
    room.iterate();
    let targets: Vec<_> = room.reached().iter().map(|record| record.target).collect();
    assert_eq!(targets, [ReachedTarget::Stage(wp2)]);
}

#[test]
fn a_steered_agent_has_no_route_to_jump_in() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((2., 2.));
    let (from, to) = (room.at((2., 2.)), room.at((15., 15.)));
    let state = State::default().into();
    let id = room.sim.add_steered_agent(&from, &to, state, String::new());
    fails_with(
        room.sim.reroute_to_stage(id.unwrap(), wp1),
        "The agent has no route",
    );
}

#[test]
fn a_steered_agent_arrives_once() {
    let room = InARoom::flat();
    let target = room.at((3., 2.));
    let state = State::default().into();
    let id = room
        .sim
        .add_steered_agent(&room.at((2., 2.)), &target, state, String::new())
        .unwrap();

    let mut arrivals = 0;
    for _ in 0..300 {
        room.iterate();
        for reached in room.reached() {
            assert_eq!(reached.agent_id, id);
            assert_eq!(reached.target, ReachedTarget::Location(target));
            arrivals += 1;
        }
    }
    assert_eq!(arrivals, 1);
    let left = room.sim.agent(id).unwrap().location.xy() - target.xy();
    assert!(left.norm() < 0.1);
}

#[test]
fn a_location_of_another_simulation_is_rejected() {
    let room = InARoom::flat();
    let elsewhere = InARoom::flat().at((2., 2.));
    let (route, _) = room.route_to((15., 15.));
    let state = || State::default().into();
    let add = |location| {
        let name = String::new();
        room.sim.add_agent(location, route, None, state(), name)
    };
    fails_with(add(&elsewhere), "belongs to another geometry.");
    let here = room.at((2., 2.));
    fails_with(
        room.sim
            .add_steered_agent(&here, &elsewhere, state(), String::new()),
        "belongs to another geometry.",
    );
}

/// RouteFormatter
#[test]
fn shows_id_name_and_targets() {
    let room = InARoom::flat();
    let wp1 = room.waypoint((5., 5.));
    let wp2 = room.waypoint((10., 10.));
    let transitions = [fixed(None, wp1), fixed(Some(wp1), wp2)];
    let named = room.sim.add_route(&transitions, "r".to_owned()).unwrap();
    let unnamed = room.add_route(&[fixed(None, wp1)]).unwrap();

    assert_eq!(
        room.sim.route(named).unwrap().to_string(),
        format!("Route(id={named}, name='r', targets=[{wp1}, {wp2}])")
    );
    assert_eq!(
        room.sim.route(unnamed).unwrap().to_string(),
        format!("Route(id={unnamed}, name='', targets=[{wp1}])")
    );
}

/// RecordFormatter
#[test]
fn shows_all_fields() {
    let room = InARoom::flat();
    let exit1 = room.exit((5., 5.));
    let location = room.at((2., 2.));
    let agent_id = AgentId::unique();

    let reached = TargetReachedRecord {
        agent_id,
        target: ReachedTarget::Stage(exit1),
        time: 1.5,
        location,
    };
    assert_eq!(
        reached.to_string(),
        format!(
            "TargetReachedRecord(agent_id={agent_id}, target={exit1}, time=1.5, \
             location={location})"
        )
    );
    let removal = |exit| RemovalRecord {
        agent_id,
        exit,
        time: 1.5,
    };
    assert_eq!(
        removal(Some(exit1)).to_string(),
        format!("RemovalRecord(agent_id={agent_id}, exit={exit1}, time=1.5)")
    );
    assert_eq!(
        removal(None).to_string(),
        format!("RemovalRecord(agent_id={agent_id}, time=1.5)")
    );
}

/// `boost::random::splitmix64`
struct SplitMix64(u64);

impl SplitMix64 {
    fn draw(&mut self, count: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) % count as u64) as usize
    }
}

/// `Simulation::agent` finds agents by binary search, so the agents have to stay sorted by id
/// whatever the simulation does with them. This test tries to guard that against any future change,
/// e.g. to the agent container or the order agents are stepped in: a random mix of operations, from
/// a fixed seed, on agents whose spatial order has nothing to do with their ids. After every
/// operation, every agent ever added has to be found exactly while it is in the simulation.
struct AgentLookup {
    room: InARoom,
    rng: SplitMix64,
    added: Vec<AgentId>,
    present: BTreeSet<AgentId>,
    exits: Vec<StageId>,
    /// Agents that reached an exit or were marked for removal; they leave at the beginning of the
    /// next iteration.
    leaving: BTreeSet<AgentId>,
}

impl AgentLookup {
    fn add_agents(&mut self, routes: &[RouteId]) {
        for _ in 0..=self.rng.draw(3) {
            let (x, y) = (self.rng.draw(19) + 1, self.rng.draw(19) + 1);
            let xy = (x as f64, y as f64);
            let near = self.room.sim.agents_in_range(&self.room.at(xy), 1.0);
            if !near.unwrap().is_empty() {
                continue;
            }
            let route = routes[self.rng.draw(routes.len())];
            let id = self.room.add_agent(xy, route).unwrap();
            self.added.push(id);
            self.present.insert(id);
        }
        self.note_reached_exits();
    }

    fn note_reached_exits(&mut self) {
        for reached in self.room.reached() {
            if let ReachedTarget::Stage(stage) = reached.target
                && self.exits.contains(&stage)
            {
                self.leaving.insert(reached.agent_id);
            }
        }
    }

    fn any_present_agent(&mut self) -> Option<AgentId> {
        if self.present.is_empty() {
            return None;
        }
        let index = self.rng.draw(self.present.len());
        self.present.iter().nth(index).copied()
    }

    fn iterate(&mut self) {
        for id in std::mem::take(&mut self.leaving) {
            self.present.remove(&id);
        }
        self.room.iterate();
        self.note_reached_exits();
    }

    fn check(&self) {
        let sim = &self.room.sim;
        assert!(sim.agents().unwrap().is_sorted_by_key(|agent| agent.id));
        for &id in &self.added {
            let found = match sim.agent(id) {
                Ok(agent) => agent.id == id,
                Err(error) => {
                    assert!(matches!(error, Error::NotFound(_)));
                    false
                }
            };
            assert_eq!(found, self.present.contains(&id), "agent {id}");
            assert_eq!(found, sim.has_agent(id).unwrap());
        }
        assert_eq!(sim.agent_count().unwrap(), self.present.len());
    }
}

#[test]
fn finds_exactly_the_agents_in_the_simulation() {
    for seed in [1, 2, 3, 4, 42] {
        find_agents_after_random_operations(seed);
    }
}

fn find_agents_after_random_operations(seed: u64) {
    let room = InARoom::flat();
    // Large exits, so that agents leave throughout the run.
    let wide_exit = |outline: &[Xy]| {
        let areas = vec![area(outline, room.room_id)];
        let kind = StageKind::Exit;
        let description = StageDescription { kind, areas };
        room.sim.add_stage(&description, String::new()).unwrap()
    };
    let exit1 = wide_exit(&[(1., 15.), (5., 15.), (5., 19.), (1., 19.)]);
    let exit2 = wide_exit(&[(15., 1.), (19., 1.), (19., 5.), (15., 5.)]);
    let wp1 = room.waypoint((10., 10.));
    let routes = [
        room.add_route(&[fixed(None, exit1)]).unwrap(),
        room.add_route(&[fixed(None, exit2)]).unwrap(),
        room.add_route(&[fixed(None, wp1), fixed(Some(wp1), exit1)])
            .unwrap(),
        room.route_to((18., 18.)).0,
    ];
    let mut world = AgentLookup {
        room,
        rng: SplitMix64(seed),
        added: Vec::new(),
        present: BTreeSet::new(),
        exits: vec![exit1, exit2],
        leaving: BTreeSet::new(),
    };

    for operation in 0..200 {
        match world.rng.draw(10) {
            0..=2 => world.add_agents(&routes),
            3 => {
                if let Some(id) = world.any_present_agent() {
                    world.room.sim.mark_agent_for_removal(id).unwrap();
                    world.leaving.insert(id);
                }
            }
            4 => {
                if let Some(id) = world.any_present_agent() {
                    let route = routes[world.rng.draw(routes.len())];
                    let rerouted = world.room.sim.reroute(id, route, None);
                    let leaves = world.leaving.contains(&id);
                    assert_eq!(rerouted.is_err(), leaves, "seed {seed}, {operation}");
                }
            }
            _ => {
                for _ in 0..=world.rng.draw(5) {
                    world.iterate();
                }
            }
        }
        world.check();
    }
    assert!(world.added.len() > world.present.len());
}
