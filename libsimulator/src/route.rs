// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::{
    collections::BTreeMap,
    fmt::{self, Display, Formatter},
};

use crate::{
    error::{Error, Result},
    stage::StageId,
    stage_manager::StageManager,
};

crate::unique_id! {
    /// Identifies a [`Route`].
    pub struct RouteId;
}

/// How a route chooses the next stage, as given by the user. The constructors check what can be
/// checked without knowing the stages.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TransitionDescription {
    Fixed(StageId),
    RoundRobin(Vec<(StageId, u64)>),
    LeastTargeted(Vec<StageId>),
}

impl TransitionDescription {
    pub fn fixed(next: StageId) -> Result<Self> {
        if next == StageId::INVALID {
            return Err(internal("Fixed transition target id is invalid."));
        }
        Ok(Self::Fixed(next))
    }

    pub fn round_robin(weighted_stages: Vec<(StageId, u64)>) -> Result<Self> {
        if weighted_stages.is_empty() {
            return Err(internal(
                "A round robin transition needs at least one target.",
            ));
        }
        if weighted_stages
            .iter()
            .any(|(id, _)| *id == StageId::INVALID)
        {
            return Err(internal("Round robin transition target id is invalid."));
        }
        Ok(Self::RoundRobin(weighted_stages))
    }

    pub fn least_targeted(target_candidates: Vec<StageId>) -> Result<Self> {
        if target_candidates.is_empty() {
            return Err(internal(
                "A least targeted transition needs at least one target.",
            ));
        }
        if target_candidates.contains(&StageId::INVALID) {
            return Err(internal("Least targeted transition target id is invalid."));
        }
        Ok(Self::LeastTargeted(target_candidates))
    }
}

fn internal(message: &str) -> Error {
    Error::Internal(message.to_owned())
}

/// One transition of a route: the stage it leaves, and how it chooses the next one.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RouteTransitionDescription {
    /// `None` for the agent's location when it joins the route: this transition chooses the
    /// agent's first stage.
    pub source: Option<StageId>,
    pub transition: TransitionDescription,
}

/// Smooth weighted round-robin (as in nginx): spreads each target's turns evenly over the cycle.
/// Each decision credits every target with its weight; the target with the most credit (ties: the
/// earlier one) is chosen and pays the sum of the weights. So within every sum-of-weights decisions
/// each target is chosen exactly weight times.
#[derive(Clone, Debug)]
pub struct RoundRobinTransition {
    targets: Vec<RoundRobinTarget>,
    sum_weights: i64,
}

#[derive(Clone, Debug)]
struct RoundRobinTarget {
    stage: StageId,
    weight: i64,
    current: i64,
}

impl RoundRobinTransition {
    /// Keeps the current weights far from overflow.
    pub const MAX_WEIGHT: u64 = 1_000_000_000;

    pub fn new(weighted_stages: &[(StageId, u64)]) -> Result<Self> {
        todo!()
    }

    pub fn next_stage(&mut self) -> StageId {
        todo!()
    }
}

/// Chooses the next stage. Needs the stages to see how many agents target each.
#[derive(Clone, Debug)]
pub enum Transition {
    Fixed(StageId),
    RoundRobin(RoundRobinTransition),
    LeastTargeted(Vec<StageId>),
}

impl Transition {
    /// Fails if a stage does not exist or a weight is out of range.
    pub fn new(description: &TransitionDescription, stages: &StageManager) -> Result<Self> {
        todo!()
    }

    pub fn next_stage(&mut self, stages: &StageManager) -> Result<StageId> {
        todo!()
    }
}

/// A directed graph of stages, given by its transitions. Every route has its own transitions, so a
/// round robin counts per route.
#[derive(Clone, Debug)]
pub struct Route {
    pub id: RouteId,
    /// Unique among the routes of a simulation; empty if the route has no name.
    pub name: String,
    entry: Transition,
    /// Every stage of the route, with the transition leaving it; `None` where the route ends.
    transitions: BTreeMap<StageId, Option<Transition>>,
}

impl Route {
    /// Fails unless exactly one of `transitions` leaves the agent's location, at most one leaves
    /// each stage, none leaves an exit, none leads back to its own stage, and all of them form one
    /// graph when their directions are ignored.
    pub fn new(
        transitions: &[RouteTransitionDescription],
        name: String,
        stages: &StageManager,
    ) -> Result<Self> {
        todo!()
    }

    /// The stage an agent joining the route goes to first.
    pub fn first_stage(&mut self, stages: &StageManager) -> Result<StageId> {
        self.entry.next_stage(stages)
    }

    /// The stage after `reached`, which has to be part of the route, or `None` where the route
    /// ends.
    pub fn next_stage(
        &mut self,
        reached: StageId,
        stages: &StageManager,
    ) -> Result<Option<StageId>> {
        todo!()
    }

    pub fn contains(&self, stage_id: StageId) -> bool {
        self.transitions.contains_key(&stage_id)
    }

    /// Ids of all stages of the route, in ascending order.
    pub fn stage_ids(&self) -> impl ExactSizeIterator<Item = StageId> {
        self.transitions.keys().copied()
    }
}

impl Display for Route {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "Route(id={}, name='{}', targets=[", self.id, self.name)?;
        for (index, id) in self.stage_ids().enumerate() {
            let separator = if index == 0 { "" } else { ", " };
            write!(f, "{separator}{id}")?;
        }
        f.write_str("])")
    }
}
