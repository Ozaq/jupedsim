// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    Error, Result,
    agent_generations::AgentGenerations,
    generic_agent::GenericAgent,
    geometry::Geometry,
    kernel::{Point, Vector},
    neighborhood_search::NeighborhoodSearch,
    operational_decision_system::OperationalDecisionSystem,
    operational_models::{
        AnticipationVelocityModel, AnticipationVelocityModelState, OperationalModel,
        OperationalModelState, OperationalModelType, WarpDriverModel, WarpDriverModelState,
        WarpDriverParameters,
        agent_rng::{AgentRng, AgentRngSeeder, AgentRngSlot, seeded_stream},
    },
};

use crate::geometry_fixtures;

#[test]
fn fits_into_the_agent_state() {
    assert_eq!(size_of::<AgentRng>(), 16);
}

#[test]
fn the_same_seed_hands_out_the_same_streams() {
    let mut a = AgentRngSeeder::new(42);
    let mut b = AgentRngSeeder::new(42);
    for _agent in 0..3 {
        let mut stream_a = a.next_stream();
        let mut stream_b = b.next_stream();
        for _draw in 0..100 {
            assert_eq!(stream_a.draw(), stream_b.draw());
        }
    }
}

#[test]
fn every_agent_and_every_seed_get_another_stream() {
    let mut sequence = AgentRngSeeder::new(42);
    assert_ne!(sequence.next_stream(), sequence.next_stream());
    assert_ne!(
        AgentRngSeeder::new(42).next_stream(),
        AgentRngSeeder::new(43).next_stream()
    );
}

#[test]
fn the_high_bits_of_the_seed_count() {
    assert_ne!(
        AgentRngSeeder::new(0xFFFF_FFFF_0000_0000).next_stream(),
        AgentRngSeeder::new(0).next_stream()
    );
}

// The values below are pinned on purpose: the same seed has to give the same numbers on every
// platform and compiler. If one of these fails, simulations stopped being reproducible.
#[test]
fn raw_draws_are_pinned() {
    let mut sequence = AgentRngSeeder::new(42);
    let mut first_agent = sequence.next_stream();
    assert_eq!(first_agent.draw(), 3706242782);
    assert_eq!(first_agent.draw(), 3423337462);
    assert_eq!(first_agent.draw(), 1593601427);
    assert_eq!(first_agent.draw(), 917066193);

    let mut second_agent = sequence.next_stream();
    assert_eq!(second_agent.draw(), 368565505);
    assert_eq!(second_agent.draw(), 1488804179);
}

#[test]
fn distributions_are_pinned() {
    let mut rng = AgentRngSeeder::new(42).next_stream();
    assert_eq!(rng.uniform_real(-0.05, 0.05), 0.03629268924705685);
    assert_eq!(rng.uniform_real(-0.05, 0.05), 0.029705786472186455);
    assert_eq!(rng.uniform_real(-0.05, 0.05), -0.012896075402386485);

    let mut rng = AgentRngSeeder::new(42).next_stream();
    for expected in [1, 1, 0, 0, 0, 0, 0, 1] {
        assert_eq!(rng.uniform_int(0, 1), expected);
    }
}

/// Not in the C++ suite.
#[test]
fn an_unseeded_slot_is_refused() {
    let mut slot = None;
    let error = seeded_stream(&mut slot, OperationalModelType::WarpDriver).unwrap_err();
    assert!(matches!(error, Error::Simulation(_)));
    assert_eq!(
        error.to_string(),
        "WarpDriverModel was handed a state whose random number stream was never seeded. A custom \
         model delegating to it has to seed the state with OperationalModel.seed_state(), e.g. \
         from CustomOperationalModel.seed_agent_state()."
    );
    slot = Some(AgentRngSeeder::new(42).next_stream());
    assert!(seeded_stream(&mut slot, OperationalModelType::WarpDriver).is_ok());
}

fn warp_driver() -> WarpDriverModel {
    WarpDriverModel::new(WarpDriverParameters::with_sigma(0.3))
}

fn anticipation_velocity() -> AnticipationVelocityModel {
    AnticipationVelocityModel::new(0.3, 42)
}

/// A state of the model with this orientation and without a stream.
fn state_of(model: &impl OperationalModel, orientation: Vector) -> OperationalModelState {
    match model.model_type() {
        OperationalModelType::WarpDriver => WarpDriverModelState {
            orientation,
            ..Default::default()
        }
        .into(),
        OperationalModelType::AnticipationVelocityModel => AnticipationVelocityModelState {
            orientation,
            ..Default::default()
        }
        .into(),
        other => panic!("{other} draws no random numbers"),
    }
}

fn stream_of(state: &OperationalModelState) -> AgentRngSlot {
    match state {
        OperationalModelState::WarpDriver(state) => state.rng,
        OperationalModelState::AnticipationVelocity(state) => state.rng,
        _ => None,
    }
}

/// Pairs of agents walking straight at each other, so that both models draw random numbers.
/// The agents take their streams by increasing index and are stored that way or the other way
/// round. Without `seed`, their states keep the empty stream a delegating model that forgot to seed
/// them would hand over.
fn head_on_pairs(
    geometry: &Geometry,
    model: &mut impl OperationalModel,
    reverse: bool,
    seed: bool,
) -> AgentGenerations {
    let mut agents: Vec<_> = (0..6)
        .map(|index| {
            let heading = if index % 2 == 0 { 1.0 } else { -1.0 };
            let row = f64::from(index / 2);
            let orientation = Vector::new(heading, 0.0);
            let mut state = state_of(model, orientation);
            if seed {
                model.seed_agent_state(&mut state).unwrap();
            }
            let position = Point::new(10.0 - heading, 2.0 + row * 8.0);
            let location = geometry.get_location(position, 0).unwrap();
            GenericAgent {
                route_orientation: orientation,
                ..GenericAgent::new(location, state)
            }
        })
        .collect();
    if reverse {
        agents.reverse();
    }
    let mut generations = AgentGenerations::new();
    *generations.current_mut() = agents;
    generations
}

fn run_steps(
    model: impl OperationalModel + 'static,
    geometry: &Geometry,
    agents: &mut AgentGenerations,
    steps: usize,
) -> Result<()> {
    let mut search = NeighborhoodSearch::new(2.2);
    let system = OperationalDecisionSystem::new(Box::new(model));
    for _ in 0..steps {
        search.update(agents.current());
        system.run(0.05, &search, geometry, agents)?;
    }
    Ok(())
}

fn expect_results_independent_of_step_order<M: OperationalModel + 'static>(make: fn() -> M) {
    let geometry = geometry_fixtures::rectangle((0., 0.), (20., 20.)).geometry;
    let (mut model_a, mut model_b) = (make(), make());
    let mut in_order = head_on_pairs(&geometry, &mut model_a, false, true);
    let mut reversed = head_on_pairs(&geometry, &mut model_b, true, true);
    let initial = in_order.current().to_vec();
    run_steps(model_a, &geometry, &mut in_order, 10).unwrap();
    run_steps(model_b, &geometry, &mut reversed, 10).unwrap();

    let pairs = in_order
        .current()
        .iter()
        .zip(reversed.current().iter().rev());
    for (index, (first, second)) in pairs.enumerate() {
        // Rounding may differ, as neighbors are summed in a different order. A draw that went to
        // another agent shows up far above that.
        let apart = first.location.xy() - second.location.xy();
        assert!(apart.x.abs() <= 1e-9 && apart.y.abs() <= 1e-9);
        let stream = stream_of(&first.state);
        assert_eq!(stream, stream_of(&second.state));
        assert_ne!(
            stream,
            stream_of(&initial[index].state),
            "Agent {index} drew no random numbers, so this test shows nothing for it"
        );
    }
}

fn expect_unseeded_states_to_be_refused(mut model: impl OperationalModel + 'static) {
    let geometry = geometry_fixtures::rectangle((0., 0.), (20., 20.)).geometry;
    let mut agents = head_on_pairs(&geometry, &mut model, false, false);
    let error = run_steps(model, &geometry, &mut agents, 1).unwrap_err();
    assert!(matches!(error, Error::Simulation(_)), "{error}");
}

#[test]
#[ignore = "needs the geometry and the models"]
fn warp_driver_results_do_not_depend_on_the_step_order() {
    expect_results_independent_of_step_order(warp_driver);
}

#[test]
#[ignore = "needs the geometry and the models"]
fn anticipation_velocity_results_do_not_depend_on_the_step_order() {
    expect_results_independent_of_step_order(anticipation_velocity);
}

#[test]
#[ignore = "needs the geometry and the models"]
fn warp_driver_refuses_an_unseeded_state() {
    expect_unseeded_states_to_be_refused(warp_driver());
}

#[test]
#[ignore = "needs the geometry and the models"]
fn anticipation_velocity_refuses_an_unseeded_state() {
    expect_unseeded_states_to_be_refused(anticipation_velocity());
}
