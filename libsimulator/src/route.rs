// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::{self, Display, Formatter},
};

use crate::{
    error::{Error, Result},
    id_and_name::id_and_name,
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
        check_id(next, "Fixed")?;
        Ok(Self::Fixed(next))
    }

    pub fn round_robin(weighted_stages: Vec<(StageId, u64)>) -> Result<Self> {
        if weighted_stages.is_empty() {
            return Err(internal(
                "A round robin transition needs at least one target.",
            ));
        }
        for &(id, _) in &weighted_stages {
            check_id(id, "Round robin")?;
        }
        Ok(Self::RoundRobin(weighted_stages))
    }

    pub fn least_targeted(target_candidates: Vec<StageId>) -> Result<Self> {
        if target_candidates.is_empty() {
            return Err(internal(
                "A least targeted transition needs at least one target.",
            ));
        }
        for &id in &target_candidates {
            check_id(id, "Least targeted")?;
        }
        Ok(Self::LeastTargeted(target_candidates))
    }

    /// The stages the transition may lead to, as given.
    fn next_ids(&self) -> Vec<StageId> {
        match self {
            Self::Fixed(next) => vec![*next],
            Self::RoundRobin(weighted_stages) => {
                weighted_stages.iter().map(|&(id, _)| id).collect()
            }
            Self::LeastTargeted(target_candidates) => target_candidates.clone(),
        }
    }
}

/// Fails for 0, which no stage can have: ids start from 1.
fn check_id(id: StageId, transition: &str) -> Result<()> {
    if id.get() == 0 {
        return Err(Error::Internal(format!(
            "{transition} transition target id is invalid."
        )));
    }
    Ok(())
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

    /// Fails without any stages, and unless every weight lies in 1 to [`Self::MAX_WEIGHT`].
    pub fn new(weighted_stages: &[(StageId, u64)]) -> Result<Self> {
        if weighted_stages.is_empty() {
            return Err(internal(
                "A round robin transition needs at least one target.",
            ));
        }
        let mut targets = Vec::with_capacity(weighted_stages.len());
        let mut sum_weights = 0;
        for &(stage, weight) in weighted_stages {
            if weight == 0 {
                return Err(internal("RoundRobinTransition no weight may be zero."));
            }
            if weight > Self::MAX_WEIGHT {
                return Err(Error::Simulation(format!(
                    "RoundRobinTransition weights must be at most {}.",
                    Self::MAX_WEIGHT
                )));
            }
            let weight = weight.cast_signed();
            targets.push(RoundRobinTarget {
                stage,
                weight,
                current: 0,
            });
            sum_weights += weight;
        }
        Ok(Self {
            targets,
            sum_weights,
        })
    }

    pub fn next_stage(&mut self) -> StageId {
        let mut chosen = 0;
        for index in 0..self.targets.len() {
            let target = &mut self.targets[index];
            target.current += target.weight;
            if target.current > self.targets[chosen].current {
                chosen = index;
            }
        }
        let chosen = &mut self.targets[chosen];
        chosen.current -= self.sum_weights;
        chosen.stage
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
        for id in description.next_ids() {
            stages.stage(id)?;
        }
        Ok(match description {
            TransitionDescription::Fixed(next) => Self::Fixed(*next),
            TransitionDescription::RoundRobin(weighted_stages) => {
                Self::RoundRobin(RoundRobinTransition::new(weighted_stages)?)
            }
            TransitionDescription::LeastTargeted(target_candidates) => {
                Self::LeastTargeted(target_candidates.clone())
            }
        })
    }

    pub fn next_stage(&mut self, stages: &StageManager) -> Result<StageId> {
        match self {
            Self::Fixed(next) => Ok(*next),
            Self::RoundRobin(transition) => Ok(transition.next_stage()),
            Self::LeastTargeted(target_candidates) => {
                // Ties: the earlier one.
                let mut least_targeted = None;
                for &id in target_candidates.iter() {
                    let count = stages.stage(id)?.count_targeting();
                    if least_targeted.is_none_or(|(_, least)| count < least) {
                        least_targeted = Some((id, count));
                    }
                }
                least_targeted.map(|(id, _)| id).ok_or_else(|| {
                    internal("A least targeted transition needs at least one target.")
                })
            }
        }
    }
}

fn list_of(ids: &BTreeSet<StageId>, stages: &StageManager) -> Result<String> {
    let listed = ids
        .iter()
        .map(|&id| Ok(id_and_name(id, &stages.stage(id)?.name)))
        .collect::<Result<Vec<_>>>()?;
    Ok(listed.join(", "))
}

/// Fails unless every stage in `transitions` is reached from the agent's location when the
/// directions of the transitions are ignored.
fn check_connected(
    transitions: &[RouteTransitionDescription],
    stages: &StageManager,
) -> Result<()> {
    let mut neighbors: BTreeMap<StageId, Vec<StageId>> = BTreeMap::new();
    let mut unvisited = Vec::new();
    for RouteTransitionDescription { source, transition } in transitions {
        for next in transition.next_ids() {
            let before_next = neighbors.entry(next).or_default();
            match *source {
                Some(source) => {
                    before_next.push(source);
                    neighbors.entry(source).or_default().push(next);
                }
                None => unvisited.push(next),
            }
        }
    }
    let mut apart: BTreeSet<StageId> = neighbors.keys().copied().collect();
    while let Some(id) = unvisited.pop() {
        if apart.remove(&id) {
            unvisited.extend(&neighbors[&id]);
        }
    }
    if apart.is_empty() {
        return Ok(());
    }
    let (targets, are, them, their) = if apart.len() == 1 {
        ("Target", "is", "it", "its")
    } else {
        ("Targets", "are", "them", "their")
    };
    Err(Error::InvalidValue(format!(
        "{targets} {} {are} not connected to the rest of the route; define {them} as a route of \
         {their} own.",
        list_of(&apart, stages)?
    )))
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
        // A route that fails uses up its id.
        let id = RouteId::unique();
        if transitions.is_empty() {
            return Err(Error::InvalidValue("The route is empty.".to_owned()));
        }
        for RouteTransitionDescription { source, transition } in transitions {
            if let Some(source) = *source {
                stages.stage(source)?;
            }
            for next in transition.next_ids() {
                stages.stage(next)?;
            }
        }
        for RouteTransitionDescription { source, transition } in transitions {
            let Some(source) = *source else {
                continue;
            };
            let stage = stages.stage(source)?;
            let stage_name = id_and_name(stage.id, &stage.name);
            if stage.is_exit() {
                return Err(Error::InvalidValue(format!(
                    "Target {stage_name} is an exit: agents leave the simulation there, so no \
                     transition can leave it."
                )));
            }
            if !transition.next_ids().contains(&source) {
                continue;
            }
            let advice = match transition {
                TransitionDescription::Fixed(_) => {
                    "remove the self-transition to keep agents there."
                }
                _ => "remove it from the targets of its own transition.",
            };
            return Err(Error::InvalidValue(format!(
                "Target {stage_name} cannot follow itself; {advice}"
            )));
        }
        let mut outgoing: BTreeMap<Option<StageId>, usize> = BTreeMap::new();
        for transition in transitions {
            *outgoing.entry(transition.source).or_default() += 1;
        }
        for (&source, &count) in &outgoing {
            if let Some(source) = source
                && count > 1
            {
                return Err(Error::InvalidValue(format!(
                    "Target {} has {count} outgoing transitions; combine them into one, e.g. a \
                     jps.RoundRobinTransition.",
                    id_and_name(source, &stages.stage(source)?.name),
                )));
            }
        }
        match outgoing.get(&None) {
            Some(1) => {}
            None => {
                return Err(Error::InvalidValue(
                    "No transition leaves AGENT_LOCATION; add one, e.g. \
                     jps.FixedTransition(jps.AGENT_LOCATION, ...)."
                        .to_owned(),
                ));
            }
            Some(count) => {
                return Err(Error::InvalidValue(format!(
                    "{count} transitions leave AGENT_LOCATION; combine them into one, e.g. a \
                     jps.RoundRobinTransition."
                )));
            }
        }
        check_connected(transitions, stages)?;

        let mut entry = None;
        let mut transitions_by_stage = BTreeMap::new();
        for RouteTransitionDescription { source, transition } in transitions {
            let leaving = Transition::new(transition, stages)?;
            match *source {
                Some(source) => {
                    transitions_by_stage.insert(source, Some(leaving));
                }
                None => entry = Some(leaving),
            }
            for next in transition.next_ids() {
                transitions_by_stage.entry(next).or_insert(None);
            }
        }
        let entry = entry.ok_or_else(|| internal("No transition leaves AGENT_LOCATION."))?;
        Ok(Self {
            id,
            name,
            entry,
            transitions: transitions_by_stage,
        })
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
        match self.transitions.get_mut(&reached) {
            Some(Some(transition)) => transition.next_stage(stages).map(Some),
            Some(None) => Ok(None),
            None => Err(Error::Internal(format!(
                "Target {reached} is not part of route {}.",
                self.id
            ))),
        }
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
