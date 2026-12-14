// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite: whatever the number of workers, a step does the same.

use std::{
    cell::Cell,
    collections::HashSet,
    panic::{AssertUnwindSafe, catch_unwind},
    rc::Rc,
    sync::{
        Arc, Barrier, Mutex,
        atomic::{AtomicUsize, Ordering},
        mpsc::{self, RecvTimeoutError},
    },
    thread,
    time::Duration,
};

use simulator::{
    Error, Result,
    agent_generations::AgentGenerations,
    floorfield_routing_engine::FloorfieldOptions,
    generic_agent::GenericAgent,
    geometry::{AreaPiece, Geometry, RegionId},
    kernel::Point,
    log_error, log_warning,
    logger::{self, Level},
    operational_models::{
        AnticipationVelocityModel, AnticipationVelocityModelState, CollisionFreeSpeedModel,
        CollisionFreeSpeedModelState, CollisionFreeSpeedModelTordeux2016State,
        GeneralizedCentrifugalForceModel, GeneralizedCentrifugalForceModelState,
        MotivationCollisionFreeSpeedModel, MotivationCollisionFreeSpeedModelState,
        OperationalModel, OperationalModelState, SocialForceModel, SocialForceModelState,
        WarpDriverModel, WarpDriverModelState, WarpDriverParameters,
    },
    route::RouteId,
    routing_engine::RoutingEngine,
    routing_target::RoutingTarget,
    simulation::Simulation,
    stage::StageId,
    tactical_decision_system,
    workers::{Workers, process_was_forked},
};

use crate::{
    geometry_fixtures::{rectangle, rectangle_points},
    hooked_model::{Hook, HookedModel, clear_hooks, set_hook},
    simulation_fixtures::{InARoom, at, fails_with, model, route_to},
    test_logger,
    test_simulation::{IN_THE_SLIT, room_with_a_slit},
};

/// 60 agents side by side; [`number`] tells which is which.
fn agents(geometry: &Geometry) -> AgentGenerations {
    let mut agents = AgentGenerations::new();
    for number in 0..60 {
        let here = Point::new(f64::from(number) / 4.0, 0.0);
        let location = geometry.get_location(here, RegionId(0)).unwrap();
        let state = CollisionFreeSpeedModelTordeux2016State::default();
        agents
            .current_mut()
            .push(GenericAgent::new(location, state));
    }
    agents
}

fn number(agent: &GenericAgent) -> usize {
    (agent.location.xy().x * 4.0) as usize
}

/// Long enough that workers are asked for help, and have the time to come also if there are fewer
/// cores than threads.
fn work() {
    thread::sleep(Duration::from_micros(500));
}

/// Steps the agents alone and with workers, and returns what both came to: how many agents were
/// stepped, what was logged, and the error.
#[track_caller]
fn same_with_workers(
    step: impl Fn(usize) -> Result<()> + Sync,
) -> (usize, Vec<String>, Option<String>) {
    let room = rectangle((-1., -1.), (20., 1.));
    let agents = agents(&room.geometry);
    let caller = thread::current().id();
    let logged = Arc::new(Mutex::new(Vec::new()));
    for level in [Level::Warning, Level::Error] {
        let logged = Arc::clone(&logged);
        logger::set_callback(level, move |message| {
            // Other tests log on threads of their own.
            if message.starts_with("agent") {
                assert_eq!(thread::current().id(), caller);
                logged.lock().unwrap().push(format!("{level:?} {message}"));
            }
            if message == "agent fails the callback" {
                return Err(Error::Simulation("callback failed".to_owned()));
            }
            Ok(())
        });
    }
    let run = |workers: Option<&Workers>| {
        let threads = Mutex::new(HashSet::new());
        let step = |current: &GenericAgent, next: &mut GenericAgent| {
            work();
            threads.lock().unwrap().insert(thread::current().id());
            step(number(current))?;
            next.target_reached = true;
            Ok(())
        };
        let mut next = agents.current().to_vec();
        let result = match workers {
            Some(workers) => agents.compute_next_with(workers, &mut next, step),
            None => agents.compute_next(&mut next, step),
        };
        let error = result.err().map(|error| error.to_string());
        // After an error nobody uses the agents, and with workers more of them may have been stepped.
        let stepped = match &error {
            None => next.iter().filter(|agent| agent.target_reached).count(),
            Some(_) => 0,
        };
        let logged = std::mem::take(&mut *logged.lock().unwrap());
        (
            threads.into_inner().unwrap().len(),
            (stepped, logged, error),
        )
    };

    let (_, alone) = run(None);
    // No other test uses these: the workers of one number help one test at a time.
    for count in [2, 4, 7] {
        let (threads, together) = run(Some(&Workers::new(count).unwrap()));
        assert!((2..=count + 1).contains(&threads), "{threads} threads");
        assert_eq!(together, alone, "{count} workers");
    }
    for level in [Level::Warning, Level::Error] {
        logger::clear_callback(level);
    }
    alone
}

#[test]
fn messages_come_in_the_order_of_the_agents() {
    let _lock = test_logger::exclusive();
    let (stepped, logged, error) = same_with_workers(|number| {
        if number % 7 == 0 {
            log_warning!("agent {number}")?;
            log_error!("agent {number} again")?;
        }
        Ok(())
    });
    assert_eq!(stepped, 60);
    assert_eq!(logged.len(), 18);
    assert_eq!(logged[16..], ["Warning agent 56", "Error agent 56 again"]);
    assert_eq!(error, None);
}

#[test]
fn the_first_agent_that_fails_counts() {
    let _lock = test_logger::exclusive();
    let (_, logged, error) = same_with_workers(|number| {
        log_warning!("agent {number}")?;
        match number {
            30 | 31 | 50 => Err(Error::Simulation(format!("agent {number} failed"))),
            40 => panic!("not reached by a single thread"),
            _ => Ok(()),
        }
    });
    assert_eq!(logged.len(), 31);
    assert_eq!(error.unwrap(), "agent 30 failed");
}

#[test]
fn a_callback_that_fails_ends_the_messages() {
    let _lock = test_logger::exclusive();
    let (_, logged, error) = same_with_workers(|number| {
        log_warning!("agent {number}")?;
        if number == 33 {
            log_warning!("agent fails the callback")?;
        }
        Ok(())
    });
    assert_eq!(logged.len(), 35);
    assert_eq!(error.unwrap(), "callback failed");
}

#[test]
fn a_callback_set_by_a_callback_gets_the_messages_after_that() {
    let _lock = test_logger::exclusive();
    let logged = Arc::new(Mutex::new(Vec::new()));
    let room = rectangle((-1., -1.), (20., 1.));
    let agents = agents(&room.geometry);
    let count = |workers: usize| {
        logger::set_callback(Level::Warning, {
            let logged = Arc::clone(&logged);
            move |message| {
                if message == "agent 20" {
                    let logged = Arc::clone(&logged);
                    logger::set_callback(Level::Error, move |message| {
                        logged.lock().unwrap().push(message.to_owned());
                        Ok(())
                    });
                }
                Ok(())
            }
        });
        let workers = Workers::new(workers).unwrap();
        let mut next = agents.current().to_vec();
        let step = |current: &GenericAgent, _: &mut GenericAgent| {
            work();
            log_error!("agent {} before", number(current))?;
            log_warning!("agent {}", number(current))
        };
        agents.compute_next_with(&workers, &mut next, step).unwrap();
        logger::clear_callback(Level::Warning);
        logger::clear_callback(Level::Error);
        let mut logged = std::mem::take(&mut *logged.lock().unwrap());
        logged.retain(|message| message.starts_with("agent"));
        logged
    };
    let alone = count(0);
    assert_eq!(alone[0], "agent 21 before");
    assert_eq!(alone.len(), 39);
    assert_eq!(count(3), alone);
}

#[test]
fn a_panic_gets_to_the_caller() {
    let room = rectangle((-1., -1.), (20., 1.));
    let agents = agents(&room.geometry);
    let workers = Workers::new(10).unwrap();
    let mut next = agents.current().to_vec();
    let mut step = |panics_at: usize| {
        let step = |current: &GenericAgent, _: &mut GenericAgent| {
            work();
            assert_ne!(number(current), panics_at, "a bug");
            Ok(())
        };
        catch_unwind(AssertUnwindSafe(|| {
            agents.compute_next_with(&workers, &mut next, step)
        }))
    };
    let panic = step(45).unwrap_err();
    let message = panic.downcast_ref::<String>().unwrap();
    assert!(message.contains("a bug"), "{message}");
    // The workers survive it.
    step(1000).unwrap().unwrap();

    let panic = || workers.work_together(3, || panic!("a bug"));
    catch_unwind(AssertUnwindSafe(panic)).unwrap_err();
    assert!(!logger::is_capturing());
    let calls = AtomicUsize::new(0);
    let call = || {
        calls.fetch_add(1, Ordering::Relaxed);
    };
    workers.work_together(3, call).unwrap();
    assert_eq!(calls.into_inner(), 4);
}

#[test]
fn what_workers_log_is_handed_on_by_the_calling_thread() {
    let _lock = test_logger::exclusive();
    let logged_by = Arc::new(Mutex::new(Vec::new()));
    logger::set_callback(Level::Warning, {
        let logged_by = Arc::clone(&logged_by);
        move |message| {
            if message == "at work" {
                logged_by.lock().unwrap().push(thread::current().id());
            }
            Ok(())
        }
    });
    let workers = Workers::new(9).unwrap();
    let work = || log_warning!("at work").unwrap();
    workers.work_together(3, work).unwrap();
    logger::clear_callback(Level::Warning);
    assert_eq!(*logged_by.lock().unwrap(), [thread::current().id(); 4]);
}

/// Waiting for the workers would be a wait for whatever they do for somebody else.
#[test]
fn whoever_finds_the_workers_taken_works_alone() {
    let count = 11;
    let (done, until_done) = mpsc::channel::<()>();
    let until_done = Mutex::new(until_done);
    let at_work = Barrier::new(count + 2);
    let wait = || {
        at_work.wait();
        let until_done = until_done.lock().unwrap();
        let waited = until_done.recv_timeout(Duration::from_secs(5));
        assert_eq!(waited, Err(RecvTimeoutError::Disconnected), "nobody waits");
    };
    thread::scope(|scope| {
        scope.spawn(|| Workers::new(count).unwrap().work_together(count, wait));
        at_work.wait();

        let workers = Workers::new(count).unwrap();
        let threads = Mutex::new(Vec::new());
        let here = || threads.lock().unwrap().push(thread::current().id());
        workers.work_together(count, here).unwrap();
        let mut items = [(); 20];
        let each = |_, _: &mut ()| {
            work();
            here();
            Ok(())
        };
        workers.try_for_each("test", &mut items, each).unwrap();
        drop(done);
        assert_eq!(*threads.lock().unwrap(), [thread::current().id(); 21]);
    });
    // They are free again.
    let workers = Workers::new(count).unwrap();
    let calls = AtomicUsize::new(0);
    let call = || {
        calls.fetch_add(1, Ordering::Relaxed);
    };
    workers.work_together(count, call).unwrap();
    assert_eq!(calls.into_inner(), count + 1);
}

#[test]
fn workers_come_back_after_a_fork() {
    let workers = Workers::new(5).unwrap();
    let threads = || {
        let threads = Mutex::new(HashSet::new());
        let work = || {
            thread::sleep(Duration::from_millis(20));
            threads.lock().unwrap().insert(thread::current().id());
        };
        workers.work_together(5, work).unwrap();
        let mut threads = threads.into_inner().unwrap();
        assert!(threads.remove(&thread::current().id()));
        threads
    };
    let before = threads();
    assert!(!before.is_empty());
    assert!(before.is_superset(&threads()) || before.len() < 5);
    process_was_forked();
    assert!(before.is_disjoint(&threads()));
}

/// One that is an `OperationalModel` itself, as one written in Python is.
#[test]
fn a_model_that_does_not_say_otherwise_stays_on_the_thread() {
    let room = InARoom::new(&rectangle((0., 0.), (20., 20.)), HookedModel::new());
    let (route, _) = room.route_to((18., 18.));
    for number in 0..20 {
        let here = (1.0 + 0.8 * f64::from(number), 5.0);
        room.add_agent(here, route).unwrap();
    }
    let sim = room.sim.with_worker_count(3).unwrap();
    // The hooks belong to this thread.
    let calls = Rc::new(Cell::new(0));
    set_hook(Hook::Compute, {
        let calls = Rc::clone(&calls);
        move || {
            work();
            calls.set(calls.get() + 1);
            Ok(())
        }
    });
    sim.iterate().unwrap();
    clear_hooks();
    assert_eq!(calls.get(), 20);
}

#[test]
fn a_fork_has_as_many_workers() {
    let sim = InARoom::flat().sim.with_worker_count(3).unwrap();
    let fork = sim.fork().unwrap();
    assert_eq!(fork.worker_count().unwrap(), 3);
    assert_eq!(fork.fork().unwrap().worker_count().unwrap(), 3);
}

#[test]
fn too_many_workers_are_an_error() {
    fails_with(
        Workers::new(1025),
        "worker_count must be at most 1024, got 1025.",
    );
    Workers::new(1024).unwrap();
    let room = InARoom::flat();
    assert_eq!(room.sim.worker_count().unwrap(), 0);
    assert!(room.sim.with_worker_count(usize::MAX).is_err());
}

/// What agents are like after some steps in a crowd, to the last bit.
fn walk(
    geometry: &Arc<Geometry>,
    model: Box<dyn OperationalModel>,
    state: &OperationalModelState,
    worker_count: usize,
) -> Vec<String> {
    let options = FloorfieldOptions::default();
    let sim = Simulation::new(model, Arc::clone(geometry), 0.01, options)
        .unwrap()
        .with_worker_count(worker_count)
        .unwrap();
    assert_eq!(sim.worker_count().unwrap(), worker_count);
    let (route, _) = route_to(&sim, (14., 14.), RegionId(0)).unwrap();
    for number in 0..144 {
        let (row, column) = (number / 12, number % 12);
        let here = at(
            &sim,
            (f64::from(column) * 1.1 + 1.0, f64::from(row) * 1.1 + 1.0),
            RegionId(0),
        );
        sim.add_agent(&here, route, None, state.clone(), String::new())
            .unwrap();
    }
    for _ in 0..60 {
        sim.iterate().unwrap();
    }
    let agents = sim.agents().unwrap();
    let agents = agents.iter().map(|agent| {
        let (xy, towards) = (agent.location.xy(), agent.route_orientation);
        let bits = [xy.x, xy.y, towards.x, towards.y].map(f64::to_bits);
        // Numbers are printed such that they read back to the same bits.
        format!("{bits:?} {}", agent.state)
    });
    agents.collect()
}

fn warp_driver() -> WarpDriverModel {
    WarpDriverModel::new(WarpDriverParameters {
        sigma: 0.3,
        time_horizon: 2.0,
        step_size: 0.5,
        time_uncertainty: 0.5,
        velocity_uncertainty_x: 0.2,
        velocity_uncertainty_y: 0.2,
        num_samples: 20,
        rng_seed: 42,
    })
    .unwrap()
}

#[test]
fn all_models_walk_the_same_with_any_number_of_workers() {
    type Make = fn() -> Box<dyn OperationalModel>;
    let models: [(Make, OperationalModelState); 7] = [
        (
            || Box::new(model()),
            CollisionFreeSpeedModelTordeux2016State::default().into(),
        ),
        (
            || Box::new(CollisionFreeSpeedModel::default()),
            CollisionFreeSpeedModelState::default().into(),
        ),
        (
            || Box::new(MotivationCollisionFreeSpeedModel::default()),
            MotivationCollisionFreeSpeedModelState::default().into(),
        ),
        (
            || Box::new(AnticipationVelocityModel::new(0.3, 42)),
            AnticipationVelocityModelState::default().into(),
        ),
        (
            || Box::new(SocialForceModel::new(120000.0, 240000.0)),
            SocialForceModelState::default().into(),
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
            || Box::new(warp_driver()),
            WarpDriverModelState::default().into(),
        ),
    ];
    let room = rectangle((0., 0.), (16., 16.));
    for (model, state) in &models {
        let alone = walk(&room.geometry, model(), state, 0);
        for worker_count in [1, 3, 8] {
            let together = walk(&room.geometry, model(), state, worker_count);
            assert!(together == alone, "{} differs", model().model_type());
        }
    }
}

/// To several targets, none of them solved yet, and some agents are steered. Also if one of them
/// stands where nothing leads from: it fails, and those after it keep the orientation they had.
#[test]
fn agents_are_routed_the_same_with_any_number_of_workers() {
    let room = room_with_a_slit();
    let options = FloorfieldOptions::default();
    let mut engine = RoutingEngine::new(Arc::clone(&room.geometry), options).unwrap();
    let at = |(x, y)| {
        let location = room.geometry.get_location(Point::new(x, y), room.room_id);
        location.unwrap()
    };
    let mut targets = vec![RoutingTarget::Location(at((4.5, 1.0)))];
    for number in 0..4 {
        let corner = (f64::from(number) + 0.5, 4.0 - f64::from(number));
        let piece = AreaPiece {
            polygon: rectangle_points(corner, (corner.0 + 0.5, corner.1 + 0.5)),
            region_id: room.room_id,
        };
        targets.push(RoutingTarget::Stage {
            route_id: RouteId::unique(),
            stage_id: StageId::unique(),
            destination: engine.register_destination(&[piece]).unwrap(),
        });
    }
    let mut agents = Vec::new();
    for number in 0..4000_u32 {
        let here = at((
            0.2 + f64::from(number % 97) * 0.045,
            0.3 + f64::from(number % 89) * 0.048,
        ));
        let state = CollisionFreeSpeedModelTordeux2016State::default();
        let mut agent = GenericAgent::new(here, state);
        agent.current_target = targets[number as usize % targets.len()];
        agents.push(agent);
    }

    let route = |agents: &[GenericAgent], worker_count: usize| {
        let mut agents = agents.to_vec();
        let workers = Workers::new(worker_count).unwrap();
        let routed = tactical_decision_system::run(&mut engine.clone(), &mut agents, &workers);
        let orientations: Vec<_> = agents
            .iter()
            .map(|agent| agent.route_orientation)
            .map(|towards| (towards.x.to_bits(), towards.y.to_bits()))
            .collect();
        (orientations, routed.err().map(|error| error.to_string()))
    };
    for stuck in [None, Some(2001)] {
        if let Some(stuck) = stuck {
            agents[stuck].location = at(IN_THE_SLIT);
        }
        let alone = route(&agents, 0);
        assert_eq!(alone.1.is_some(), stuck.is_some());
        for worker_count in [1, 3, 8] {
            let together = route(&agents, worker_count);
            assert!(together == alone, "{worker_count} workers");
        }
    }
}
