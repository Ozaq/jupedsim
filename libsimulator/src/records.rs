// SPDX-License-Identifier: LGPL-3.0-or-later
//! What happened to agents in an iteration.

use std::fmt::{self, Display, Formatter};

use crate::{fmt::FmtDouble, generic_agent::AgentId, geometry::Location, stage::StageId};

/// What an agent reached: a stage of its route, or the location it is steered to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReachedTarget {
    Stage(StageId),
    Location(Location),
}

impl Display for ReachedTarget {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Stage(id) => Display::fmt(id, f),
            Self::Location(location) => Display::fmt(location, f),
        }
    }
}

/// An agent reached its target.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TargetReachedRecord {
    pub agent_id: AgentId,
    pub target: ReachedTarget,
    /// Simulation time in seconds.
    pub time: f64,
    /// Where the agent stood.
    pub location: Location,
}

impl Display for TargetReachedRecord {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "TargetReachedRecord(agent_id={}, target={}, time={}, location={})",
            self.agent_id,
            self.target,
            FmtDouble(self.time),
            self.location,
        )
    }
}

/// An agent left the simulation: through an exit, or by `Simulation::mark_agent_for_removal`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RemovalRecord {
    pub agent_id: AgentId,
    /// `None` after `Simulation::mark_agent_for_removal`.
    pub exit: Option<StageId>,
    /// Simulation time in seconds of the removal.
    pub time: f64,
}

impl Display for RemovalRecord {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "RemovalRecord(agent_id={}", self.agent_id)?;
        if let Some(exit) = self.exit {
            write!(f, ", exit={exit}")?;
        }
        write!(f, ", time={})", FmtDouble(self.time))
    }
}
