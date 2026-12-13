// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    Error,
    operational_models::{
        OperationalModelType,
        agent_rng::{AgentRng, AgentRngSeeder, seeded_stream},
    },
};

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
