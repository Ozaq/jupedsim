// SPDX-License-Identifier: LGPL-3.0-or-later

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimulationClock {
    iteration: u64,
    dt: f64,
}

impl SimulationClock {
    pub fn new(dt: f64) -> Self {
        Self { iteration: 0, dt }
    }

    pub fn advance(&mut self) {
        self.iteration += 1;
    }

    pub fn elapsed_time(&self) -> f64 {
        self.dt * self.iteration as f64
    }

    pub fn iteration(&self) -> u64 {
        self.iteration
    }

    pub fn dt(&self) -> f64 {
        self.dt
    }
}
