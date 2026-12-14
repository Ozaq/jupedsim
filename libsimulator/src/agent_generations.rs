// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{
    error::Result,
    generic_agent::{AgentId, GenericAgent},
    geometry::Location,
    workers::Workers,
};

/// The agents of a simulation. A step computes the next generation of them from the current one.
///
/// [`Self::step`] does that in one go. A simulation, whose models may look at the current agents
/// while the next ones are computed, does it in three parts, so that it needs exclusive access only
/// before and after: [`Self::take_next`], [`Self::compute_next`], and then [`Self::finish_step`] or
/// [`Self::abandon_step`].
#[derive(Clone, Debug, Default)]
pub struct AgentGenerations {
    current: Vec<GenericAgent>,
    previous: Vec<GenericAgent>,
}

impl AgentGenerations {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn current(&self) -> &[GenericAgent] {
        &self.current
    }

    pub fn current_mut(&mut self) -> &mut Vec<GenericAgent> {
        &mut self.current
    }

    /// The current agent with this id, if there is one. Requires [`Self::is_sorted_by_id`].
    pub fn find(&self, id: AgentId) -> Option<&GenericAgent> {
        index_of(&self.current, id).map(|index| &self.current[index])
    }

    /// The current agent with this id, if there is one. Requires [`Self::is_sorted_by_id`].
    pub fn find_mut(&mut self, id: AgentId) -> Option<&mut GenericAgent> {
        index_of(&self.current, id).map(|index| &mut self.current[index])
    }

    pub fn previous(&self) -> PreviousGeneration<'_> {
        PreviousGeneration(&self.previous)
    }

    /// The current agents to be changed, and the previous generation.
    pub fn current_mut_and_previous(&mut self) -> (&mut [GenericAgent], PreviousGeneration<'_>) {
        (&mut self.current, PreviousGeneration(&self.previous))
    }

    /// Whether the current agents are sorted by id. They are in a simulation: ids only grow,
    /// agents are appended, and removal keeps their order.
    pub fn is_sorted_by_id(&self) -> bool {
        self.current.is_sorted_by_key(|agent| agent.id)
    }

    /// Calls `compute_next` with each current agent and the same agent in the next generation,
    /// which starts as a copy of it. Then makes the next generation the current one. If
    /// `compute_next` fails, the current agents stay as they are.
    pub fn step(
        &mut self,
        compute_next: impl FnMut(&GenericAgent, &mut GenericAgent) -> Result<()>,
    ) -> Result<()> {
        let mut next = self.take_next();
        let result = self.compute_next(&mut next, compute_next);
        match result {
            Ok(()) => self.finish_step(next),
            Err(_) => self.abandon_step(next),
        }
        result
    }

    /// Room for the next generation: as many agents as there are now, whatever they are. Until the
    /// step is finished or abandoned there is no previous generation.
    pub fn take_next(&mut self) -> Vec<GenericAgent> {
        let mut next = std::mem::take(&mut self.previous);
        next.truncate(self.current.len());
        next.extend_from_slice(&self.current[next.len()..]);
        next
    }

    /// Calls `compute_next` with each current agent and a copy of it, the same agent in `next`, which
    /// has to come from [`Self::take_next`].
    pub fn compute_next(
        &self,
        next: &mut [GenericAgent],
        mut compute_next: impl FnMut(&GenericAgent, &mut GenericAgent) -> Result<()>,
    ) -> Result<()> {
        debug_assert_eq!(self.current.len(), next.len());
        self.current
            .iter()
            .zip(next)
            .try_for_each(|(current, next)| {
                next.clone_from(current);
                compute_next(current, next)
            })
    }

    /// [`Self::compute_next`] with the help of `workers`, see [`Workers::try_for_each`]. The outcome is
    /// the same, down to the last bit: every agent is computed from the current generation, which
    /// nobody changes meanwhile, and writes only to its own place in `next`.
    pub fn compute_next_with(
        &self,
        workers: &Workers,
        next: &mut [GenericAgent],
        compute_next: impl Fn(&GenericAgent, &mut GenericAgent) -> Result<()> + Sync,
    ) -> Result<()> {
        debug_assert_eq!(self.current.len(), next.len());
        workers.try_for_each("Step Agents", next, |index, next| {
            let current = &self.current[index];
            next.clone_from(current);
            compute_next(current, next)
        })
    }

    /// Makes `next` the current generation and the current one the previous.
    pub fn finish_step(&mut self, next: Vec<GenericAgent>) {
        self.previous = std::mem::replace(&mut self.current, next);
    }

    /// Leaves the current agents as they are. Takes `next` back to use its memory again.
    pub fn abandon_step(&mut self, next: Vec<GenericAgent>) {
        self.previous = next;
    }
}

/// The agents before the last step.
#[derive(Clone, Copy, Debug)]
pub struct PreviousGeneration<'a>(&'a [GenericAgent]);

impl PreviousGeneration<'_> {
    /// Where the agent `id` was; `None` if it got added afterwards. Requires
    /// [`AgentGenerations::is_sorted_by_id`].
    pub fn location(self, id: AgentId) -> Option<Location> {
        index_of(self.0, id).map(|index| self.0[index].location)
    }
}

fn index_of(agents: &[GenericAgent], id: AgentId) -> Option<usize> {
    agents.binary_search_by_key(&id, |agent| agent.id).ok()
}
