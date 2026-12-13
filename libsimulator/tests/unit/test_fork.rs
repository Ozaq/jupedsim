// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite: `Simulation::fork`.

use std::{sync::Arc, thread};

use simulator::{
    Error, Result,
    floorfield_routing_engine::FloorfieldOptions,
    generic_agent::{AgentId, GenericAgent},
    geometry::{Location, RegionId},
    operational_models::{
        AgentState, AnticipationVelocityModel, AnticipationVelocityModelState,
        CollisionFreeSpeedModel, CollisionFreeSpeedModelState, GeneralizedCentrifugalForceModel,
        GeneralizedCentrifugalForceModelState, ModelState, MotivationCollisionFreeSpeedModel,
        MotivationCollisionFreeSpeedModelState, OperationalModel, OperationalModelState,
        SocialForceModel, SocialForceModelState, WarpDriverModel, WarpDriverModelState,
        WarpDriverParameters,
    },
    records::ReachedTarget,
    route::{RouteId, RouteTransitionDescription, TransitionDescription},
    routing_target::RoutingTarget,
    simulation::Simulation,
    stage::{StageId, StageKind},
    stage_description::StageDescription,
};

use crate::{
    geometry_fixtures::{TwoConnectedRegionsWithLanding, Xy, u_stair},
    simulation_fixtures::{InARoom, State, at, fails_with, fixed, model, square},
};

type NewModel = fn() -> Box<dyn OperationalModel>;

fn built_in_models() -> Vec<(NewModel, OperationalModelState)> {
    vec![
        (|| Box::new(model()), State::default().into()),
        (
            || Box::new(CollisionFreeSpeedModel::new()),
            CollisionFreeSpeedModelState::default().into(),
        ),
        (
            || Box::new(MotivationCollisionFreeSpeedModel::new()),
            MotivationCollisionFreeSpeedModelState::default().into(),
        ),
        (
            || {
                Box::new(GeneralizedCentrifugalForceModel::new(
                    0.3, 0.2, 2.0, 2.0, 0.1, 0.1, 9.0, 3.0,
                ))
            },
            GeneralizedCentrifugalForceModelState::default().into(),
        ),
        (
            || Box::new(SocialForceModel::new(120_000.0, 240_000.0)),
            SocialForceModelState::default().into(),
        ),
        (
            || Box::new(AnticipationVelocityModel::new(0.3, 7)),
            AnticipationVelocityModelState::default().into(),
        ),
        (
            || Box::new(WarpDriverModel::new(WarpDriverParameters::with_sigma(0.3)).unwrap()),
            WarpDriverModelState::default().into(),
        ),
    ]
}

/// A simulation on two floors that uses everything there is.
struct World {
    sim: Simulation,
    floors: Arc<TwoConnectedRegionsWithLanding>,
    state: OperationalModelState,
    stages: Vec<StageId>,
    routes: Vec<RouteId>,
}

impl World {
    /// Two of them on the same floors differ in nothing but ids.
    fn new(
        floors: &Arc<TwoConnectedRegionsWithLanding>,
        new_model: NewModel,
        state: &OperationalModelState,
    ) -> Self {
        let geometry = Arc::clone(&floors.geometry);
        let options = FloorfieldOptions::default();
        let sim = Simulation::new(new_model(), geometry, 0.02, options).unwrap();
        let (down, up) = (floors.room_1, floors.room_2);

        let add_stage = |kind, center, region| add_stage(&sim, kind, center, region, "").unwrap();
        let near = add_stage(StageKind::Waypoint, (4., 8.), down);
        let far = add_stage(StageKind::Waypoint, (4., 14.), down);
        let above = add_stage(StageKind::Waypoint, (5., 10.), up);
        let exit_above = add_stage(StageKind::Exit, (2., 10.), up);
        let exit_below = add_stage(StageKind::Exit, (6., 17.), down);
        let stages = vec![near, far, above, exit_above, exit_below];

        let round_robin = |source, targets: &[(StageId, u64)]| RouteTransitionDescription {
            source,
            transition: TransitionDescription::round_robin(targets.to_vec()).unwrap(),
        };
        let least_targeted = |source, targets: &[StageId]| RouteTransitionDescription {
            source,
            transition: TransitionDescription::least_targeted(targets.to_vec()).unwrap(),
        };
        let across = [
            round_robin(None, &[(near, 2), (far, 1), (above, 3)]),
            fixed(Some(near), above),
            least_targeted(Some(far), &[above, exit_below]),
            fixed(Some(above), exit_above),
        ];
        let around = [
            least_targeted(None, &[near, far]),
            round_robin(Some(near), &[(far, 2), (exit_below, 1)]),
            fixed(Some(far), near),
        ];
        let routes = [(&across[..], "across"), (&around[..], "around")]
            .map(|(transitions, name)| sim.add_route(transitions, name.to_owned()).unwrap())
            .to_vec();

        let world = Self {
            sim,
            floors: Arc::clone(floors),
            state: state.clone(),
            stages,
            routes,
        };
        world.slow_down(down, None, 0.5);
        world.slow_down(up, Some(above), 0.3);
        for (number, y) in (6..=16).step_by(2).enumerate() {
            let name = format!("agent {number}");
            world.add(
                (2., f64::from(y)),
                down,
                world.routes[number % 2],
                None,
                &name,
            );
        }
        world.steer((2., 2.), down, (16., 16.), up);
        world.steer((5., 4.), up, (5., 2.), down);
        world
    }

    fn fork(&self) -> Self {
        Self {
            sim: self.sim.fork().unwrap(),
            floors: Arc::clone(&self.floors),
            state: self.state.clone(),
            stages: self.stages.clone(),
            routes: self.routes.clone(),
        }
    }

    fn at(&self, xy: Xy, region: RegionId) -> Location {
        at(&self.sim, xy, region)
    }

    fn add(
        &self,
        xy: Xy,
        region: RegionId,
        route: RouteId,
        first: Option<StageId>,
        name: &str,
    ) -> AgentId {
        let (location, state) = (self.at(xy, region), self.state.clone());
        self.sim
            .add_agent(&location, route, first, state, name.to_owned())
            .unwrap()
    }

    fn steer(&self, xy: Xy, region: RegionId, to: Xy, to_region: RegionId) -> AgentId {
        let (location, to) = (self.at(xy, region), self.at(to, to_region));
        self.sim
            .add_steered_agent(&location, &to, self.state.clone(), String::new())
            .unwrap()
    }

    /// The half of the region with the larger y.
    fn slow_down(&self, region: RegionId, stage: Option<StageId>, speed: f64) {
        let mut values = self.sim.default_speed_fields().unwrap()[&region]
            .values
            .clone();
        let half = values.len() / 2;
        for value in &mut values[half..] {
            *value = value.min(speed).max(0.01);
        }
        match stage {
            Some(stage) => self.sim.set_custom_speed_field(stage, region, &values),
            None => self.sim.set_default_speed_field(region, &values),
        }
        .unwrap();
    }

    fn agent(&self, index: usize) -> AgentId {
        self.sim.agents().unwrap()[index].id
    }

    /// Iterates once. Before some of the iterations something changes.
    fn advance(&self) {
        let (sim, stages, routes) = (&self.sim, &self.stages, &self.routes);
        let (down, up) = (self.floors.room_1, self.floors.room_2);
        match sim.iteration().unwrap() {
            30 => {
                self.add((11., 2.), down, routes[0], None, "late");
                self.add((11., 15.), up, routes[0], Some(stages[2]), "");
            }
            90 => self.slow_down(down, Some(stages[4]), 0.2),
            120 => {
                sim.reroute(self.agent(0), routes[1], None).unwrap();
                sim.reroute_to_location(self.agent(2), &self.at((17., 3.), down))
                    .unwrap();
                self.steer((16., 10.), down, (16., 12.), up);
            }
            150 => {
                sim.clear_custom_speed_field(stages[2], up).unwrap();
                self.slow_down(up, None, 0.7);
                self.add((2., 2.), down, routes[1], None, "");
            }
            180 => {
                add_stage(sim, StageKind::Exit, (18., 18.), down, "new").unwrap();
                self.add((17., 8.), down, routes[0], None, "latest");
            }
            _ => {}
        }
        sim.iterate().unwrap();
        // Still to be removed when the next iteration begins.
        if sim.iteration().unwrap() == 60 {
            sim.mark_agent_for_removal(self.agent(1)).unwrap();
        }
    }
}

fn add_stage(
    sim: &Simulation,
    kind: StageKind,
    center: Xy,
    region: RegionId,
    name: &str,
) -> Result<StageId> {
    let areas = vec![square(center, region)];
    sim.add_stage(&StageDescription { kind, areas }, name.to_owned())
}

/// The agents and records, to the last bit, with ids replaced by their rank: two simulations that do
/// the same cannot have the same ids.
fn snapshot(sim: &Simulation) -> String {
    let agent_ids: Vec<AgentId> = sim.agents().unwrap().iter().map(|agent| agent.id).collect();
    let (stage_ids, route_ids) = (sim.stage_ids().unwrap(), sim.route_ids().unwrap());
    let rank = |id| stage_ids.iter().position(|&other| other == id).unwrap() as u64;
    let agents: Vec<GenericAgent> = sim
        .agents()
        .unwrap()
        .iter()
        .cloned()
        .map(|mut agent| {
            agent.id = AgentId::from(agent_ids.binary_search(&agent.id).unwrap() as u64);
            if let RoutingTarget::Stage {
                route_id, stage_id, ..
            } = &mut agent.current_target
            {
                let route = route_ids.iter().position(|id| id == route_id).unwrap();
                *route_id = RouteId::from(route as u64);
                *stage_id = StageId::from(rank(*stage_id));
            }
            agent
        })
        .collect();
    let reached: Vec<_> = sim
        .reached_targets()
        .unwrap()
        .into_iter()
        .map(|mut record| {
            record.agent_id =
                AgentId::from(agent_ids.binary_search(&record.agent_id).unwrap() as u64);
            if let ReachedTarget::Stage(id) = &mut record.target {
                *id = StageId::from(rank(*id));
            }
            record
        })
        .collect();
    let removed: Vec<_> = sim
        .removed_agents()
        .unwrap()
        .into_iter()
        .map(|record| (record.exit.map(rank), record.time.to_bits()))
        .collect();
    format!(
        "{:?} {agents:?} {reached:?} {removed:?}",
        sim.clock().unwrap()
    )
}

/// Everything, with ids.
fn everything(world: &World) -> String {
    let sim = &world.sim;
    let mut text = format!(
        "{:?} {:?} {:?} {:?} {:?}",
        sim.clock().unwrap(),
        &*sim.agents().unwrap(),
        sim.reached_targets().unwrap(),
        sim.removed_agents().unwrap(),
        sim.default_speed_fields().unwrap(),
    );
    for id in sim.route_ids().unwrap() {
        text += &format!("{:?}", *sim.route(id).unwrap());
    }
    for id in sim.stage_ids().unwrap() {
        let speeds = sim.custom_speed_fields(id).unwrap();
        let times = sim.travel_times(id).unwrap();
        text += &format!("{:?} {speeds:?} {times:?}", *sim.stage(id).unwrap());
    }
    for number in 0..=6 {
        let name = format!("agent {number}");
        text += &format!("{:?}", sim.agent_named(&name).unwrap());
    }
    let here = world.at((4., 10.), world.floors.room_1);
    text + &format!("{:?}", sim.agents_in_range(&here, 8.0).unwrap())
}

/// Forks at several iterations, and forks a fork. All of them have to go the way of a simulation that
/// was never forked.
#[test]
fn a_fork_goes_on_as_the_original_would() {
    for (new_model, state) in built_in_models() {
        let name = state.model_type();
        let floors = Arc::new(u_stair());
        let never_forked = World::new(&floors, new_model, &state);
        let mut worlds = vec![World::new(&floors, new_model, &state)];
        let (mut about_to_exit, mut marked) = (0, 0);
        for iteration in 0..500 {
            let count = |counted: fn(&GenericAgent) -> bool| {
                let agents = worlds[0].sim.agents().unwrap();
                agents.iter().filter(|agent| counted(agent)).count()
            };
            let exiting = count(|agent| agent.leaving && agent.target_reached);
            let marked_now = count(|agent| agent.leaving && !agent.target_reached);
            about_to_exit += exiting;
            marked += marked_now;
            if exiting + marked_now > 0 || iteration % 95 == 0 {
                let fork = worlds[0].fork();
                assert!(snapshot(&fork.sim) == snapshot(&worlds[0].sim), "{name}");
                worlds.push(fork.fork());
                worlds.push(fork);
            }
            never_forked.advance();
            let expected = snapshot(&never_forked.sim);
            for (number, world) in worlds.iter().enumerate() {
                world.advance();
                let same = snapshot(&world.sim) == expected;
                assert!(same, "{name}: {number} differs in iteration {iteration}");
            }
        }
        assert!(about_to_exit > 0 && marked > 0, "{name}");
    }
}

#[test]
fn what_happens_to_one_does_not_show_in_the_other() {
    /// More than `advance` does.
    fn change_everything(world: &World) {
        let (sim, down) = (&world.sim, world.floors.room_1);
        for _ in 0..200 {
            world.advance();
        }
        let stage = add_stage(sim, StageKind::Waypoint, (10., 18.), down, "other").unwrap();
        let route = sim
            .add_route(&[fixed(None, stage)], "other".to_owned())
            .unwrap();
        let agent = world.add((10., 15.), down, route, None, "other");
        let mut agent = sim.agent_mut(agent).unwrap();
        let state = AnticipationVelocityModelState::of_mut(&mut agent.state).unwrap();
        state.v0 = 0.1;
        drop(agent);
        world.slow_down(down, None, 0.1);
        sim.mark_agent_for_removal(world.agent(0)).unwrap();
        sim.iterate().unwrap();
    }
    let (new_model, state) = built_in_models().remove(5);
    let original = World::new(&Arc::new(u_stair()), new_model, &state);
    for _ in 0..50 {
        original.advance();
    }
    let fork = original.fork();
    let before = everything(&original);
    assert!(everything(&fork) == before);
    change_everything(&fork);
    assert!(everything(&original) == before);
    assert!(everything(&fork) != before);

    let fork = original.fork();
    change_everything(&original);
    assert!(everything(&fork) == before);
    original.sim.close().unwrap();
    assert!(everything(&fork) == before);
    fork.advance();
}

fn small_world() -> (InARoom, RouteId, AgentId) {
    let room = InARoom::flat();
    let (route, _) = room.route_to((18., 18.));
    let agent = room.add_agent((5., 5.), route).unwrap();
    (room, route, agent)
}

#[test]
fn ids_from_before_the_fork_work_in_both_and_later_ones_in_one() {
    let (original, route, agent) = small_world();
    let fork = InARoom {
        sim: original.sim.fork().unwrap(),
        room_id: original.room_id,
    };
    let add = |room: &InARoom| {
        room.add_agent_with((7., 7.), route, None, State::default(), "anna")
            .unwrap()
    };
    let (in_original, in_fork) = (add(&original), add(&fork));
    assert_ne!(in_original, in_fork);
    for (room, own, other) in [
        (&original, in_original, in_fork),
        (&fork, in_fork, in_original),
    ] {
        assert!(room.sim.has_agent(agent).unwrap());
        assert_eq!(room.sim.agent_named("anna").unwrap(), Some(own));
        fails_with(room.sim.agent(other).map(drop), "unknown Agent");
    }
    fork.sim.mark_agent_for_removal(agent).unwrap();
    fork.sim.iterate().unwrap();
    assert!(!fork.sim.has_agent(agent).unwrap());
    original.sim.iterate().unwrap();
    assert!(original.sim.has_agent(agent).unwrap());
}

#[test]
fn a_closed_simulation_cannot_be_forked() {
    let (room, ..) = small_world();
    let fork = room.sim.fork().unwrap();
    room.sim.close().unwrap();
    let text = "fork is not allowed in state Closed";
    assert_eq!(
        fails_with(room.sim.fork().map(drop), text).to_string(),
        text
    );
    fork.iterate().unwrap();
}

#[test]
fn the_simulation_can_be_read_but_not_changed_while_its_model_is_copied() {
    let (room, _, id) = small_world();
    let sim = &room.sim;
    let fork = sim
        .fork_with(|model, agents| {
            assert_eq!(agents.len(), 1);
            assert_eq!(sim.agent(id)?.id, id);
            let text = "iterate is not allowed while fork is running";
            assert_eq!(fails_with(sim.iterate(), text).to_string(), text);
            fails_with(
                sim.fork().map(drop),
                "fork is not allowed while fork is running",
            );
            // Not an entry point. The agents were copied before.
            State::of_mut(&mut sim.agent_mut(id)?.state)?.v0 = 0.25;
            model.fork()
        })
        .unwrap();
    let v0 = |sim: &Simulation| State::of(&sim.agent(id).unwrap().state).unwrap().v0;
    assert_eq!(v0(sim).to_bits(), 0.25_f64.to_bits());
    assert_eq!(v0(&fork).to_bits(), State::default().v0.to_bits());
    sim.iterate().unwrap();
    fork.iterate().unwrap();
}

#[test]
fn a_model_that_cannot_be_copied_leaves_the_simulation_as_it_was() {
    let (room, ..) = small_world();
    let before = snapshot(&room.sim);
    let boom = || Err(Error::InvalidValue("boom".to_owned()));
    fails_with(room.sim.fork_with(|_, _| boom()).map(drop), "boom");
    assert_eq!(snapshot(&room.sim), before);
    room.sim.iterate().unwrap();
}

#[test]
fn a_fork_has_timers_of_its_own() {
    let (room, ..) = small_world();
    room.sim.set_timer_log_level(2);
    room.sim.iterate().unwrap();
    let fork = room.sim.fork().unwrap();
    assert!(room.sim.timer_durations().contains_key("Fork"));
    assert!(fork.timer_durations().is_empty());
    fork.iterate().unwrap();
    // Only recorded with this log level.
    assert!(fork.timer_durations().contains_key("Neighborhood Search"));
}

#[test]
fn forks_run_in_parallel() {
    let (new_model, state) = built_in_models().remove(6);
    let original = World::new(&Arc::new(u_stair()), new_model, &state);
    let forks = [original.fork(), original.fork()];
    let run = |world: &World| {
        for _ in 0..200 {
            world.advance();
        }
        snapshot(&world.sim)
    };
    let expected = run(&original);
    thread::scope(|scope| {
        for running in forks.each_ref().map(|fork| scope.spawn(|| run(fork))) {
            assert!(running.join().unwrap() == expected);
        }
    });
}
