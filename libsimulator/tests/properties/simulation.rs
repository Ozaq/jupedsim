// SPDX-License-Identifier: LGPL-3.0-or-later
//! Random sequences of operations on a simulation keep the invariants that every sequence has,
//! and the same sequence twice gives the same bits, also if it goes on in a fork again and again.
use std::{collections::BTreeSet, sync::Arc};

use proptest::prelude::*;
use simulator::{
    Error,
    floorfield_routing_engine::FloorfieldOptions,
    generic_agent::AgentId,
    geometry::{Geometry, GeometryBuilder, Location, RegionId},
    kernel::Point,
    operational_models::{
        CollisionFreeSpeedModelTordeux2016, CollisionFreeSpeedModelTordeux2016State,
    },
    polygon::{PolyWithHoles, Polygon},
    route::{RouteTransitionDescription, TransitionDescription},
    simulation::Simulation,
    stage::StageKind,
    stage_description::{StageArea, StageDescription},
};

use crate::common::config;

const SIZE: f64 = 20.0;
/// A pillar in the room, which no agent stands in, from this to that coordinate in x and y.
const PILLAR: (f64, f64) = (6.0, 8.0);
const DT: f64 = 0.1;

#[derive(Clone, Debug)]
enum Operation {
    Add {
        x: f64,
        y: f64,
        radius: f64,
        v0: f64,
        named: bool,
    },
    MarkForRemoval {
        pick: usize,
    },
    Iterate {
        times: u32,
    },
    Reroute {
        pick: usize,
        x: f64,
        y: f64,
    },
    AgentsInRange {
        x: f64,
        y: f64,
        distance: f64,
    },
    AgentsInPolygon {
        x: f64,
        y: f64,
        width: f64,
        height: f64,
    },
}

fn position() -> impl Strategy<Value = (f64, f64)> {
    let on_the_lattice =
        (1_i32..=39, 1_i32..=39).prop_map(|(x, y)| (f64::from(x) / 2.0, f64::from(y) / 2.0));
    // Close to the exit, for agents that leave.
    let at_the_exit =
        (-10.0..10.0, -10.0..10.0).prop_map(|(x, y): (f64, f64)| (18.0 + x / 10.0, 1.5 + y / 10.0));
    prop_oneof![
        3 => on_the_lattice,
        3 => at_the_exit,
        2 => (0.5..19.5, 0.5..19.5),
    ]
}

fn operations() -> impl Strategy<Value = Vec<Operation>> {
    let operation = prop_oneof![
        10 => (position(), 0.15..0.3, 0.5..1.6, any::<bool>()).prop_map(
            |((x, y), radius, v0, named)| Operation::Add { x, y, radius, v0, named }
        ),
        2 => any::<usize>().prop_map(|pick| Operation::MarkForRemoval { pick }),
        5 => (1_u32..40).prop_map(|times| Operation::Iterate { times }),
        2 => (any::<usize>(), position())
            .prop_map(|(pick, (x, y))| Operation::Reroute { pick, x, y }),
        2 => (position(), 0.0..8.0)
            .prop_map(|((x, y), distance)| Operation::AgentsInRange { x, y, distance }),
        1 => (0.0..10.0, 0.0..10.0, 1.0..9.0, 1.0..9.0).prop_map(|(x, y, width, height)| {
            Operation::AgentsInPolygon { x, y, width, height }
        }),
    ];
    prop::collection::vec(operation, 1..30)
}

fn room() -> Arc<Geometry> {
    let ring = |points: &[(f64, f64)]| points.iter().map(|&(x, y)| Point::new(x, y)).collect();
    let mut builder = GeometryBuilder::new();
    let polygon = PolyWithHoles {
        outer: ring(&[(0.0, 0.0), (SIZE, 0.0), (SIZE, SIZE), (0.0, SIZE)]),
        holes: vec![ring(&[
            (PILLAR.0, PILLAR.0),
            (PILLAR.0, PILLAR.1),
            (PILLAR.1, PILLAR.1),
            (PILLAR.1, PILLAR.0),
        ])],
    };
    builder.add_region(&polygon, 0.0, "").unwrap();
    builder.build().unwrap()
}

/// A stage of one square meter around `center`.
fn square(kind: StageKind, (x, y): (f64, f64)) -> StageDescription {
    let corner = |dx: f64, dy: f64| Point::new(x + dx, y + dy);
    let ring = [
        corner(-0.5, -0.5),
        corner(0.5, -0.5),
        corner(0.5, 0.5),
        corner(-0.5, 0.5),
    ];
    StageDescription {
        kind,
        areas: vec![StageArea {
            polygon: Polygon::new(&ring).unwrap(),
            region_id: RegionId(0),
        }],
    }
}

/// What can be told of a simulation without ids, which come from counters shared by all of them.
fn snapshot(sim: &Simulation) -> Vec<String> {
    let agents = sim.agents().unwrap();
    agents
        .iter()
        .map(|agent| {
            let (xy, direction) = (agent.location.xy(), agent.route_orientation);
            format!(
                "{} {} {} {} {} {} {}",
                agent.name,
                xy.x.to_bits(),
                xy.y.to_bits(),
                direction.x.to_bits(),
                direction.y.to_bits(),
                agent.leaving,
                agent.state,
            )
        })
        .collect()
}

/// Whether the point is in the room and outside the pillar.
fn is_in_the_room(point: Point) -> bool {
    let inside = |c: f64| (0.0..=SIZE).contains(&c);
    let in_pillar = |c: f64| c > PILLAR.0 && c < PILLAR.1;
    inside(point.x) && inside(point.y) && !(in_pillar(point.x) && in_pillar(point.y))
}

fn ids(sim: &Simulation) -> Vec<AgentId> {
    sim.agents().unwrap().iter().map(|agent| agent.id).collect()
}

/// What holds after every operation.
fn check_invariants(sim: &Simulation, iterations: u64) -> Result<(), TestCaseError> {
    let ids = ids(sim);
    prop_assert_eq!(sim.agent_count().unwrap(), ids.len());
    prop_assert!(ids.windows(2).all(|pair| pair[0] < pair[1]), "ids ascend");
    prop_assert_eq!(sim.iteration().unwrap(), iterations);
    prop_assert_eq!(sim.elapsed_time().unwrap(), DT * iterations as f64);
    let mut names = BTreeSet::new();
    for agent in sim.agents().unwrap().iter() {
        prop_assert_eq!(agent.location.region(), RegionId(0));
        prop_assert!(
            is_in_the_room(agent.location.xy()),
            "{} left the room",
            agent
        );
        prop_assert!(sim.has_agent(agent.id).unwrap());
        prop_assert!(
            agent.name.is_empty() || names.insert(agent.name.clone()),
            "names are unique"
        );
        if !agent.name.is_empty() {
            prop_assert_eq!(sim.agent_named(&agent.name).unwrap(), Some(agent.id));
        }
    }
    // A name is free again once its agent is gone.
    for number in 0..5 {
        let name = format!("agent {number}");
        let holder = sim
            .agents()
            .unwrap()
            .iter()
            .find(|agent| agent.name == name)
            .map(|agent| agent.id);
        prop_assert_eq!(sim.agent_named(&name).unwrap(), holder);
    }
    Ok(())
}

/// The agents in range are those within the distance that have a free line to the place.
fn check_agents_in_range(
    sim: &Simulation,
    from: &Location,
    distance: f64,
) -> Result<(), TestCaseError> {
    let mut found = sim.agents_in_range(from, distance).unwrap();
    found.sort();
    let geometry = sim.geo().unwrap();
    let agents = sim.agents().unwrap();
    let expected: Vec<_> = agents
        .iter()
        .filter(|agent| {
            let (dx, dy) = (
                agent.location.xy().x - from.xy().x,
                agent.location.xy().y - from.xy().y,
            );
            dx * dx + dy * dy <= distance * distance
                && geometry.no_geometry_between(from, &agent.location).unwrap()
        })
        .map(|agent| agent.id)
        .collect();
    prop_assert_eq!(found, expected);
    Ok(())
}

/// Plays the operations and returns what the simulation looked like after each. With `forking`, a fork
/// takes the place of the simulation after each of them.
fn play(operations: &[Operation], forking: bool) -> Result<Vec<Vec<String>>, TestCaseError> {
    let model = CollisionFreeSpeedModelTordeux2016::new(8.0, 0.1, 5.0, 0.02);
    let mut sim =
        Simulation::new(Box::new(model), room(), DT, FloorfieldOptions::default()).unwrap();
    let waypoint = sim
        .add_stage(&square(StageKind::Waypoint, (17.0, 4.0)), String::new())
        .unwrap();
    let exit = sim
        .add_stage(&square(StageKind::Exit, (18.0, 1.5)), String::new())
        .unwrap();
    let fixed = |source, next| RouteTransitionDescription {
        source,
        transition: TransitionDescription::fixed(next).unwrap(),
    };
    let route = sim
        .add_route(
            &[fixed(None, waypoint), fixed(Some(waypoint), exit)],
            String::new(),
        )
        .unwrap();

    let mut snapshots = Vec::new();
    let mut iterations = 0;
    let mut tried = 0;
    for operation in operations {
        let before = ids(&sim);
        match *operation {
            Operation::Add {
                x,
                y,
                radius,
                v0,
                named,
            } => {
                let state = CollisionFreeSpeedModelTordeux2016State {
                    radius,
                    v0,
                    ..Default::default()
                };
                let name = if named {
                    format!("agent {}", tried % 5)
                } else {
                    String::new()
                };
                tried += 1;
                let result = sim
                    .get_location(Point::new(x, y), RegionId(0))
                    .and_then(|place| sim.add_agent(&place, route, None, state.into(), name));
                match result {
                    Ok(id) => {
                        prop_assert_eq!(sim.agent_count().unwrap(), before.len() + 1);
                        prop_assert!(before.last().is_none_or(|&last| id > last));
                    }
                    // Refused: in the pillar, on top of another agent, or the name is taken.
                    Err(Error::InvalidValue(_) | Error::Simulation(_) | Error::NotFound(_)) => {
                        prop_assert_eq!(ids(&sim), before);
                    }
                    Err(other) => prop_assert!(false, "unexpected error: {}", other),
                }
            }
            Operation::MarkForRemoval { pick } => {
                if let Some(&id) = before.get(pick % before.len().max(1)) {
                    sim.mark_agent_for_removal(id).unwrap();
                    prop_assert_eq!(ids(&sim), before);
                    prop_assert!(sim.agent(id).unwrap().leaving);
                }
            }
            Operation::Iterate { times } => {
                for _ in 0..times {
                    let before = ids(&sim);
                    let leaving: BTreeSet<_> = sim
                        .agents()
                        .unwrap()
                        .iter()
                        .filter(|agent| agent.leaving)
                        .map(|agent| agent.id)
                        .collect();
                    sim.iterate().unwrap();
                    iterations += 1;
                    let removed: BTreeSet<_> = sim
                        .removed_agents()
                        .unwrap()
                        .iter()
                        .map(|record| record.agent_id)
                        .collect();
                    // Agents that were leaving go at the start of the next iteration, no others.
                    prop_assert_eq!(&removed, &leaving);
                    let after = ids(&sim);
                    prop_assert_eq!(after.len() + removed.len(), before.len());
                    prop_assert!(
                        after
                            .iter()
                            .all(|id| before.contains(id) && !removed.contains(id))
                    );
                    for record in sim.reached_targets().unwrap() {
                        prop_assert!(sim.has_agent(record.agent_id).unwrap());
                    }
                    // Agents have moved: the grid they are found in has to follow. Radii of
                    // every length are tried, since one that ends in the last cell searched is
                    // the one that finds a stale cell.
                    let places: Vec<_> = sim
                        .agents()
                        .unwrap()
                        .iter()
                        .map(|agent| agent.location)
                        .collect();
                    for place in places {
                        for tenth in 5..=45 {
                            check_agents_in_range(&sim, &place, f64::from(tenth) / 10.0)?;
                        }
                    }
                }
            }
            Operation::Reroute { pick, x, y } => {
                if let Some(&id) = before.get(pick % before.len().max(1))
                    && let Ok(place) = sim.get_location(Point::new(x, y), RegionId(0))
                {
                    let leaving = sim.agent(id).unwrap().leaving;
                    // An agent that is about to leave cannot be sent anywhere.
                    prop_assert_eq!(sim.reroute_to_location(id, &place).is_ok(), !leaving);
                }
            }
            Operation::AgentsInRange { x, y, distance } => {
                if let Ok(from) = sim.get_location(Point::new(x, y), RegionId(0)) {
                    check_agents_in_range(&sim, &from, distance)?;
                }
            }
            Operation::AgentsInPolygon {
                x,
                y,
                width,
                height,
            } => {
                let ring = [
                    Point::new(x, y),
                    Point::new(x + width, y),
                    Point::new(x + width, y + height),
                    Point::new(x, y + height),
                ];
                let polygon = Polygon::new(&ring).unwrap();
                match sim.agents_in_polygon(&polygon, RegionId(0)) {
                    Ok(mut found) => {
                        found.sort();
                        let expected: Vec<_> = sim
                            .agents()
                            .unwrap()
                            .iter()
                            .filter(|agent| polygon.is_inside(agent.location.xy()))
                            .map(|agent| agent.id)
                            .collect();
                        prop_assert_eq!(found, expected);
                    }
                    // Only a polygon in the pillar does not touch the room.
                    Err(_) => {
                        prop_assert!(ring.iter().all(|p| (PILLAR.0..=PILLAR.1).contains(&p.x)
                            && (PILLAR.0..=PILLAR.1).contains(&p.y)))
                    }
                }
            }
        }
        check_invariants(&sim, iterations)?;
        snapshots.push(snapshot(&sim));
        if forking {
            sim = sim.fork().unwrap();
        }
    }
    Ok(snapshots)
}

proptest! {
    #![proptest_config(config(100))]

    #[test]
    fn invariants_hold_and_the_same_operations_give_the_same_bits(operations in operations()) {
        let first = play(&operations, false)?;
        let second = play(&operations, false)?;
        prop_assert_eq!(first, second);
    }

    #[test]
    fn forks_give_the_same_bits(operations in operations()) {
        let expected = play(&operations, false)?;
        let forked = play(&operations, true)?;
        prop_assert_eq!(forked, expected);
    }
}
