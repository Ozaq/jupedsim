// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{
    destination::Destination, error::Result, floorfield_routing_engine::FloorfieldRoutingEngine,
    generic_agent::GenericAgent,
};

crate::unique_id! {
    /// Identifies a [`Stage`].
    pub struct StageId;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StageKind {
    Waypoint,
    /// Agents that reach an exit leave the simulation at the beginning of the next iteration.
    Exit,
}

/// An area agents go to on their route. Messages call it a target.
#[derive(Clone, Debug)]
pub struct Stage {
    pub id: StageId,
    /// Unique among the stages of a simulation; empty if the stage has no name.
    pub name: String,
    pub kind: StageKind,
    /// The area this stage routes to.
    pub destination: Destination,
    targeting: usize,
}

impl Stage {
    pub fn new(kind: StageKind, destination: Destination, name: String) -> Self {
        Self {
            id: StageId::unique(),
            name,
            kind,
            destination,
            targeting: 0,
        }
    }

    pub fn is_exit(&self) -> bool {
        self.kind == StageKind::Exit
    }

    pub fn is_reached_by(
        &self,
        engine: &mut FloorfieldRoutingEngine,
        agent: &GenericAgent,
    ) -> Result<bool> {
        self.destination.contains(engine, &agent.location)
    }

    /// How many agents are on their way to this stage, or in it.
    pub fn count_targeting(&self) -> usize {
        self.targeting
    }

    pub fn increase_targeting(&mut self) {
        self.targeting += 1;
    }

    pub fn decrease_targeting(&mut self) {
        debug_assert!(self.targeting >= 1);
        self.targeting = self.targeting.wrapping_sub(1);
    }
}

impl Display for Stage {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "(id={}, name='{}', targeting={})",
            self.id, self.name, self.targeting
        )
    }
}
