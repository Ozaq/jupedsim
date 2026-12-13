// SPDX-License-Identifier: LGPL-3.0-or-later
//! Random numbers for the models.
//!
//! Generators and distributions are those of Boost.Random, so that the same seed gives the same
//! numbers as in the C++ version.

use crate::{
    error::{Error, Result},
    operational_models::OperationalModelType,
};

/// Random number stream owned by one agent and kept in its model state. An agent's draws
/// depend only on its own stream, never on the order agents are stepped in.
///
/// xoshiro128++ 1.0, see <https://prng.di.unimi.it>.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AgentRng {
    state: [u32; 4],
}

impl AgentRng {
    /// The stream starting from this state, which may not be all zeros.
    pub const fn from_state(state: [u32; 4]) -> Self {
        Self { state }
    }

    /// A number from the whole range of `u32`.
    pub fn draw(&mut self) -> u32 {
        let s = &mut self.state;
        let result = s[0].wrapping_add(s[3]).rotate_left(7).wrapping_add(s[0]);
        let t = s[1] << 9;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(11);
        result
    }

    /// A number from [`low`, `high`), as `boost::random::uniform_real_distribution` draws it.
    pub fn uniform_real(&mut self, low: f64, high: f64) -> f64 {
        debug_assert!(low < high && (high - low).is_finite());
        loop {
            let numerator = f64::from(self.draw());
            let divisor = f64::from(u32::MAX) + 1.0;
            let result = numerator / divisor * (high - low) + low;
            if result < high {
                return result;
            }
        }
    }

    /// A number from [`low`, `high`], as `boost::random::uniform_int_distribution` draws it. Draws
    /// nothing if there is only one choice.
    pub fn uniform_int(&mut self, low: i32, high: i32) -> i32 {
        debug_assert!(low <= high);
        let range = high.wrapping_sub(low).cast_unsigned();
        if range == 0 {
            return low;
        }
        if range == u32::MAX {
            return low.wrapping_add_unsigned(self.draw());
        }
        let mut bucket_size = u32::MAX / (range + 1);
        if u32::MAX % (range + 1) == range {
            bucket_size += 1;
        }
        loop {
            let result = self.draw() / bucket_size;
            if result <= range {
                return low.wrapping_add_unsigned(result);
            }
        }
    }
}

/// The stream as a model state holds it: empty until the model seeded the state. A state that
/// was never seeded would otherwise draw the same numbers as every other unseeded one.
pub type AgentRngSlot = Option<AgentRng>;

/// The stream in `slot`, which `model` is about to draw from. Fails if the state was never
/// seeded, which happens when a custom model delegates to `model` without forwarding the seeding.
pub fn seeded_stream(
    slot: &mut AgentRngSlot,
    model: OperationalModelType,
) -> Result<&mut AgentRng> {
    slot.as_mut().ok_or_else(|| {
        Error::Simulation(format!(
            "{model} was handed a state whose random number stream was never seeded. A custom \
             model delegating to it has to seed the state with OperationalModel.seed_state(), \
             e.g. from CustomOperationalModel.seed_agent_state()."
        ))
    })
}

/// Hands out the streams of the agents added to a simulation, one after the other, drawn from a
/// generator seeded once with the model's seed. The same seed and the same order of additions
/// give every agent the same stream.
#[derive(Clone, Debug)]
pub struct AgentRngSeeder {
    /// State of a splitmix64, which is what xoshiro's authors recommend to seed it with. Its raw
    /// 64 bit draws are used as they are.
    state: u64,
}

impl AgentRngSeeder {
    pub fn new(seed: u64) -> Self {
        // Boost replaces a zero seed.
        let state = if seed == 0 {
            0xA164_B43C_8F63_4A13
        } else {
            seed
        };
        Self { state }
    }

    fn draw(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// The stream of the next agent.
    pub fn next_stream(&mut self) -> AgentRng {
        let first = self.draw();
        let second = self.draw();
        AgentRng::from_state([
            (first >> 32) as u32,
            first as u32,
            (second >> 32) as u32,
            second as u32,
        ])
    }
}
