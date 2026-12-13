// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite: calls back into the simulation from every callback of the model, through
//! every public method. The C++ checks the same by hand, and a conflicting access that it misses
//! is undefined behavior there; here every one has to be an `Err`, never a panic.

use std::{
    cell::{Cell, RefCell},
    collections::BTreeSet,
    rc::Rc,
};

use simulator::{
    Error, Result,
    agent_view::AgentView,
    generic_agent::AgentId,
    kernel::{Point, Vector},
    logger::{self, Level},
    operational_models::{
        ModelState, OperationalModelState, SocialForceModel, SocialForceModelState,
    },
    polygon::Polygon,
    route::RouteId,
    simulation::Simulation,
    stage::{StageId, StageKind},
    stage_description::StageDescription,
};

use crate::{
    geometry_fixtures::{rectangle, rectangle_points},
    hooked_model::{Hook, HookedModel, clear_hooks, set_hook},
    simulation_fixtures::{InARoom, State, fails_with, fixed, square},
    test_logger,
};

const ALL_HOOKS: [Hook; 4] = [Hook::Check, Hook::Seed, Hook::Compute, Hook::Map];

/// A room with two agents that see each other.
struct World {
    room: InARoom,
    route: RouteId,
    stage: StageId,
    agents: [AgentId; 2],
}

impl World {
    fn new() -> Rc<Self> {
        let room = rectangle((0., 0.), (20., 20.));
        let room = InARoom::new(&room, HookedModel::new());
        let (route, stage) = room.route_to((18., 18.));
        let agents = [(5., 5.), (6., 5.)].map(|xy| room.add_agent(xy, route).unwrap());
        Rc::new(Self {
            room,
            route,
            stage,
            agents,
        })
    }

    fn sim(&self) -> &Simulation {
        &self.room.sim
    }

    /// Runs the entry point that calls the model back through `hook`.
    fn run_into(&self, hook: Hook) -> Result<()> {
        match hook {
            Hook::Check | Hook::Seed => self.room.add_agent((10., 10.), self.route).map(drop),
            Hook::Compute | Hook::Map => self.sim().iterate(),
        }
    }

    /// Runs `action` once within `hook`.
    fn call_from(self: &Rc<Self>, hook: Hook, action: impl Fn(&Self) -> Result<()> + 'static) {
        let called = Rc::new(Cell::new(false));
        set_hook(hook, {
            let (world, called) = (Rc::clone(self), Rc::clone(&called));
            move || {
                if called.replace(true) {
                    return Ok(());
                }
                action(&world)
            }
        });
        self.run_into(hook).unwrap();
        assert!(called.get(), "{hook:?}");
        clear_hooks();
    }

    /// What can be seen of the simulation, but for the `route_orientation` of the agents: those
    /// are up to date already when an iteration calls the model.
    fn snapshot(&self) -> String {
        let sim = self.sim();
        let agents: Vec<_> = sim
            .agents()
            .unwrap()
            .iter()
            .cloned()
            .map(|mut agent| {
                agent.route_orientation = Vector::ZERO;
                agent.to_string()
            })
            .collect();
        let mut text = format!(
            "{agents:?} {:?} {:?} {:?} {:?} {:?} {}",
            sim.reached_targets().unwrap(),
            sim.removed_agents().unwrap(),
            sim.route_ids().unwrap(),
            sim.stage_ids().unwrap(),
            sim.clock().unwrap(),
            sim.has_custom_speed_field(self.stage, self.room.room_id)
                .unwrap(),
        );
        for id in sim.stage_ids().unwrap() {
            text += &sim.stage(id).unwrap().to_string();
        }
        text
    }
}

/// The entry point that runs while `hook` does.
fn running_in(hook: Hook) -> &'static str {
    match hook {
        Hook::Check | Hook::Seed => "add_agent",
        Hook::Compute | Hook::Map => "iterate",
    }
}

/// Calls every method that only reads. All of them have to succeed. Returns their names.
fn read_everything(world: &World) -> Vec<&'static str> {
    let sim = world.sim();
    let room = world.room.room_id;
    let here = sim.get_location(Point::new(5., 5.), room).unwrap();
    let polygon = Polygon::new(&rectangle_points((4., 4.), (7., 7.))).unwrap();
    let [first, second] = world.agents;

    assert_eq!(sim.clock().unwrap().iteration(), sim.iteration().unwrap());
    sim.set_tracing(false).unwrap();
    sim.reached_targets().unwrap();
    sim.removed_agents().unwrap();
    assert_eq!(sim.agent_count().unwrap(), 2);
    sim.elapsed_time().unwrap();
    sim.dt().unwrap();
    assert_eq!(sim.agents_in_range(&here, 2.0).unwrap(), [first, second]);
    let inside = sim.agents_in_polygon(&polygon, room).unwrap();
    assert_eq!(inside, [first, second]);
    assert_eq!(sim.agent_named("anna").unwrap(), None);
    assert!(sim.has_agent(first).unwrap());
    assert_eq!(sim.agent(first).unwrap().id, first);
    assert_eq!(sim.agent_again(first).unwrap().id, first);
    assert_eq!(sim.agents().unwrap().len(), 2);
    sim.model_type().unwrap();
    assert_eq!(sim.worker_count().unwrap(), 0);
    assert_eq!(sim.stage(world.stage).unwrap().id, world.stage);
    assert_eq!(sim.stage_ids().unwrap(), [world.stage]);
    assert_eq!(sim.route(world.route).unwrap().id, world.route);
    assert_eq!(sim.route_ids().unwrap(), [world.route]);
    assert_eq!(sim.default_speed_fields().unwrap().len(), 1);
    sim.grid_info(room).unwrap();
    assert_eq!(sim.custom_speed_fields(world.stage).unwrap().len(), 1);
    assert!(!sim.has_custom_speed_field(world.stage, room).unwrap());
    sim.geo().unwrap();
    let surroundings = sim.environment().unwrap();
    let agent = sim.agent(first).unwrap();
    let view = AgentView::new(surroundings.query(), &agent);
    assert_eq!(view.other_agents_in_range(2.0).unwrap().len(), 1);
    sim.push_timer("callback", 0);
    sim.pop_timer("callback");
    sim.set_timer_log_level(0);
    sim.timer_duration("callback");
    assert!(sim.timer_durations().contains_key("callback"));
    vec![
        "clock",
        "set_tracing",
        "iteration",
        "reached_targets",
        "removed_agents",
        "agent_count",
        "elapsed_time",
        "dt",
        "agents_in_range",
        "agents_in_polygon",
        "agent_named",
        "get_location",
        "has_agent",
        "agent",
        "agent_again",
        "agents",
        "model_type",
        "worker_count",
        "stage",
        "stage_ids",
        "route",
        "route_ids",
        "default_speed_fields",
        "grid_info",
        "custom_speed_fields",
        "has_custom_speed_field",
        "geo",
        "environment",
        "push_timer",
        "pop_timer",
        "set_timer_log_level",
        "timer_duration",
        "timer_durations",
    ]
}

/// Calls every method that changes the simulation, with arguments that would do, and closes it at
/// last. Returns the name of the method, the one its callers know it under, and what it returned.
fn change_everything(world: &World) -> Vec<(&'static str, &'static str, Result<()>)> {
    let sim = world.sim();
    let room = world.room.room_id;
    let (route, stage) = (world.route, world.stage);
    let [agent, _] = world.agents;
    let here = sim.get_location(Point::new(12., 12.), room).unwrap();
    let there = sim.get_location(Point::new(14., 12.), room).unwrap();
    let state = || OperationalModelState::from(State::default());
    let description = StageDescription {
        kind: StageKind::Exit,
        areas: vec![square((2., 2.), room)],
    };
    let speeds = sim.default_speed_fields().unwrap().remove(&room).unwrap();
    let transitions = [fixed(None, stage)];
    vec![
        ("iterate", "iterate", sim.iterate()),
        (
            "check_can_enter",
            "anything",
            sim.check_can_enter("anything"),
        ),
        ("check_not_running", "x", sim.check_not_running("x")),
        (
            "add_stage",
            "add_target",
            sim.add_stage(&description, String::new()).map(drop),
        ),
        (
            "add_route",
            "add_route",
            sim.add_route(&transitions, String::new()).map(drop),
        ),
        ("reroute", "reroute", sim.reroute(agent, route, None)),
        (
            "reroute_to_stage",
            "reroute",
            sim.reroute_to_stage(agent, stage),
        ),
        (
            "reroute_to_location",
            "reroute",
            sim.reroute_to_location(agent, &here),
        ),
        (
            "mark_agent_for_removal",
            "mark_agent_for_removal",
            sim.mark_agent_for_removal(agent),
        ),
        (
            "add_agent",
            "add_agent",
            sim.add_agent(&here, route, None, state(), String::new())
                .map(drop),
        ),
        (
            "add_steered_agent",
            "add_agent",
            sim.add_steered_agent(&there, &here, state(), String::new())
                .map(drop),
        ),
        (
            "travel_times",
            "travel_times",
            sim.travel_times(stage).map(drop),
        ),
        (
            "travel_time",
            "travel_time",
            sim.travel_time(stage, &here).map(drop),
        ),
        (
            "set_default_speed_field",
            "set_default_speed_field",
            sim.set_default_speed_field(room, &speeds.values),
        ),
        (
            "set_custom_speed_field",
            "set_custom_speed_field",
            sim.set_custom_speed_field(stage, room, &speeds.values),
        ),
        (
            "clear_custom_speed_field",
            "clear_custom_speed_field",
            sim.clear_custom_speed_field(stage, room),
        ),
        ("fork", "fork", sim.fork().map(drop)),
        (
            "fork_with",
            "fork",
            sim.fork_with(|model, _| model.fork()).map(drop),
        ),
        ("close", "close", sim.close()),
    ]
}

#[test]
fn reading_is_allowed_in_every_callback() {
    for hook in ALL_HOOKS {
        World::new().call_from(hook, |world| {
            read_everything(world);
            Ok(())
        });
    }
}

#[test]
fn changing_fails_in_every_callback_and_changes_nothing() {
    for hook in ALL_HOOKS {
        World::new().call_from(hook, move |world| {
            let before = world.snapshot();
            let running = running_in(hook);
            for (method, operation, result) in change_everything(world) {
                let text = format!("{operation} is not allowed while {running} is running");
                let Err(Error::Simulation(message)) = result else {
                    panic!("{method} in {hook:?}: {result:?}");
                };
                assert_eq!(message, text, "{method} in {hook:?}");
            }
            assert_eq!(world.snapshot(), before);
            Ok(())
        });
    }
}

/// So that a method added later is not forgotten.
#[test]
fn every_public_method_is_called_back() {
    let source = include_str!("../../src/simulation.rs");
    let methods: BTreeSet<&str> = source
        .lines()
        .filter_map(|line| line.strip_prefix("    pub fn "))
        .filter_map(|line| line.split('(').next())
        .collect();
    let world = World::new();
    // `agent_mut`, which calls `agent_again_mut`, has a test of its own below.
    let mut called = BTreeSet::from(["new", "with_worker_count", "agent_mut", "agent_again_mut"]);
    called.extend(read_everything(&world));
    called.extend(change_everything(&world).into_iter().map(|call| call.0));
    assert_eq!(methods, called);
}

/// Deviation V1: the C++ hands out a mutable agent in all callbacks. Here the model holds a shared
/// reference to the agents while it steps or checks one.
#[test]
fn an_agent_can_only_be_changed_while_the_model_does_not_look_at_it() {
    for hook in ALL_HOOKS {
        World::new().call_from(hook, move |world| {
            let sim = world.sim();
            let [id, _] = world.agents;
            let changed = sim.agent_mut(id).map(drop);
            match hook {
                Hook::Seed => changed.unwrap(),
                _ => {
                    let running = running_in(hook);
                    let text = format!("agent is not allowed while {running} is running");
                    assert_eq!(fails_with(changed, &text).to_string(), text);
                }
            }
            Ok(())
        });
    }
}

fn boom() -> Result<()> {
    Err(Error::InvalidValue("boom".to_owned()))
}

#[test]
fn an_error_in_a_callback_leaves_the_simulation_as_it_was() {
    for hook in ALL_HOOKS {
        let world = World::new();
        world.sim().iterate().unwrap();
        // Iterating clears the records of the last iteration even if it fails.
        assert!(world.sim().reached_targets().unwrap().is_empty());
        let before = world.snapshot();
        set_hook(hook, boom);
        for _ in 0..2 {
            let error = world.run_into(hook).unwrap_err();
            assert!(matches!(error, Error::InvalidValue(text) if text == "boom"));
            assert_eq!(world.snapshot(), before, "{hook:?}");
            world.sim().check_not_running("anything").unwrap();
        }
        clear_hooks();
        world.sim().iterate().unwrap();
        for (method, _, result) in change_everything(&world) {
            assert!(result.is_ok(), "{method}: {result:?}");
        }
    }
}

/// The step fails for the second agent, after the first one was computed.
#[test]
fn a_step_that_fails_midway_moves_no_agent() {
    let world = World::new();
    let twin = World::new();
    let calls = Rc::new(Cell::new(0));
    set_hook(Hook::Compute, {
        let calls = Rc::clone(&calls);
        move || {
            calls.set(calls.get() + 1);
            if calls.get() == 2 { boom() } else { Ok(()) }
        }
    });
    let locations = |world: &World| -> Vec<_> {
        let agents = world.sim().agents().unwrap();
        agents.iter().map(|agent| agent.location.xy()).collect()
    };
    let before = locations(&world);
    fails_with(world.sim().iterate(), "boom");
    assert_eq!(calls.get(), 2);
    assert_eq!(locations(&world), before);
    assert_eq!(world.sim().iteration().unwrap(), 0);
    clear_hooks();

    // It goes on as if nothing had happened.
    for _ in 0..50 {
        world.sim().iterate().unwrap();
        twin.sim().iterate().unwrap();
        assert_eq!(locations(&world), locations(&twin));
    }
    assert_ne!(locations(&world), before);
}

/// Whoever holds a part of the simulation gets an error, and the simulation does not change.
#[test]
fn changing_fails_while_the_caller_holds_a_part_of_the_simulation() {
    fn check(world: &World) {
        for (method, operation, result) in change_everything(world) {
            if method.starts_with("check") || method == "close" {
                // They do not touch what is held.
                result.unwrap();
                continue;
            }
            let text =
                format!("{operation} is not allowed while data of the simulation is borrowed");
            assert_eq!(fails_with(result, &text).to_string(), text);
        }
    }
    let world = World::new();
    let agent = world.sim().agent(world.agents[0]).unwrap();
    check(&world);
    drop(agent);
    let world = World::new();
    let agents = world.sim().agents().unwrap();
    check(&world);
    drop(agents);
    let world = World::new();
    let stage = world.sim().stage(world.stage).unwrap();
    check(&world);
    drop(stage);
    let world = World::new();
    let route = world.sim().route(world.route).unwrap();
    check(&world);
    drop(route);

    let world = World::new();
    let sim = world.sim();
    let [id, _] = world.agents;
    let agent = sim.agent_mut(id).unwrap();
    let borrowed = "is not allowed while data of the simulation is borrowed";
    fails_with(sim.agent(id), borrowed);
    fails_with(sim.agent_mut(id), borrowed);
    fails_with(sim.agents(), borrowed);
    fails_with(sim.agent_count(), borrowed);
    fails_with(sim.has_agent(id), borrowed);
    check(&world);
    drop(agent);
}

/// A model that keeps what it borrowed beyond the callback: the iteration fails, and no agent moves.
#[test]
fn a_part_kept_by_the_model_is_an_error() {
    thread_local! {
        static KEPT: RefCell<Option<atomic_refcell::AtomicRef<'static, simulator::generic_agent::GenericAgent>>> =
            const { RefCell::new(None) };
    }
    // Only a simulation that is never dropped can be borrowed from for that long.
    let world: &'static World = Box::leak(Box::new(
        Rc::into_inner(World::new()).expect("the only owner"),
    ));
    let [id, _] = world.agents;
    let before = world.snapshot();
    set_hook(Hook::Compute, move || {
        KEPT.set(Some(world.sim().agent(id)?));
        Ok(())
    });
    fails_with(
        world.sim().iterate(),
        "iterate is not allowed while data of the simulation is borrowed",
    );
    clear_hooks();
    assert_eq!(world.snapshot(), before);
    KEPT.set(None);
    world.sim().iterate().unwrap();
}

/// A callback of the logger runs within a step as well, and its error fails the step.
#[test]
fn an_error_of_the_log_callback_fails_the_step() {
    let room = rectangle((0., 0.), (20., 20.));
    let room = InARoom::new(&room, SocialForceModel::new(12e4, 24e4));
    let (route, _) = room.route_to((18., 18.));
    let state = SocialForceModelState::default();
    let here = room.at((5., 5.));
    let id = room
        .sim
        .add_agent(&here, route, None, state.into(), String::new())
        .unwrap();
    // Too small to divide by, which is worth a warning.
    let change_reaction_time = |reaction_time| {
        let mut agent = room.sim.agent_mut(id).unwrap();
        SocialForceModelState::of_mut(&mut agent.state)
            .unwrap()
            .reaction_time = reaction_time;
    };
    change_reaction_time(1e-40);
    let _lock = test_logger::exclusive();
    let test = std::thread::current().id();
    logger::set_callback(Level::Warning, move |message| {
        // Other tests may log as well.
        if std::thread::current().id() != test {
            return Ok(());
        }
        Err(Error::Simulation(format!("cannot log: {message}")))
    });
    fails_with(room.sim.iterate(), "cannot log: Vector::guarded_division");
    logger::clear_callback(Level::Warning);

    assert_eq!(room.sim.agent(id).unwrap().location, here);
    assert_eq!(room.sim.iteration().unwrap(), 0);
    change_reaction_time(0.5);
    room.sim.iterate().unwrap();
    assert_ne!(
        room.sim.agent(id).unwrap().location.xy() - here.xy(),
        Vector::ZERO
    );
}
