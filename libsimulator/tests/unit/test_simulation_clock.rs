// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::simulation_clock::SimulationClock;

#[test]
fn construction() {
    let clock = SimulationClock::new(0.5);
    assert_eq!(clock.dt(), 0.5);
    assert_eq!(clock.iteration(), 0);
    assert_eq!(clock.elapsed_time(), 0.0);
}
