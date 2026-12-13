// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not ported yet, see `test/test_simulation.cpp`.

/// Not in the C++ suite. A simulation may be handed to another thread.
#[test]
fn a_simulation_is_send() {
    fn check<T: Send>() {}
    check::<simulator::simulation::Simulation>();
}
