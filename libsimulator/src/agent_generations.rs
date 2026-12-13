// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    any::Any,
    panic::{AssertUnwindSafe, catch_unwind, resume_unwind},
    sync::{
        Mutex, PoisonError,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use crate::{
    error::Result,
    generic_agent::{AgentId, GenericAgent},
    geometry::Location,
    logger::{self, Message},
    tracing,
    workers::Workers,
};

/// What a worker thread has to take off the calling one to be worth waking.
const WORTH_A_WORKER: Duration = Duration::from_micros(30);

/// Into how many parts the agents are divided, per thread. Agents in a crowd take several times as long
/// as those that walk alone, and some cores are slower than others: whoever is done early takes
/// another part.
const PARTS_PER_THREAD: usize = 16;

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

    /// The next generation, as a copy of the current one. Until the step is finished or abandoned
    /// there is no previous generation.
    pub fn take_next(&mut self) -> Vec<GenericAgent> {
        let mut next = std::mem::take(&mut self.previous);
        next.clone_from(&self.current);
        next
    }

    /// Calls `compute_next` with each current agent and the same agent in `next`, which has to
    /// come from [`Self::take_next`].
    pub fn compute_next(
        &self,
        next: &mut [GenericAgent],
        mut compute_next: impl FnMut(&GenericAgent, &mut GenericAgent) -> Result<()>,
    ) -> Result<()> {
        debug_assert_eq!(self.current.len(), next.len());
        self.current
            .iter()
            .zip(next)
            .try_for_each(|(current, next)| compute_next(current, next))
    }

    /// [`Self::compute_next`] with the help of `workers`, if the agents are work enough for that. The
    /// outcome is the same, down to the last bit: every agent is computed from the current generation,
    /// which nobody changes meanwhile, and writes only to its own place in `next`.
    pub fn compute_next_with(
        &self,
        workers: &Workers,
        next: &mut [GenericAgent],
        compute_next: impl Fn(&GenericAgent, &mut GenericAgent) -> Result<()> + Sync,
    ) -> Result<()> {
        debug_assert_eq!(self.current.len(), next.len());
        let count = self.current.len();
        let started = Instant::now();
        // How long an agent takes differs a lot between models, crowds and machines. So this thread
        // begins alone, and looks after 4, 8, 16, ... agents how much the others will probably be.
        let mut done = 0;
        let mut look_at = 4;
        while done < count {
            let until = count.min(look_at);
            let mut agents = self.current[done..until].iter().zip(&mut next[done..until]);
            agents.try_for_each(|(current, next)| compute_next(current, next))?;
            done = until;
            look_at *= 2;

            let left = started.elapsed().as_secs_f64() / done as f64 * (count - done) as f64;
            let helpers = (left / WORTH_A_WORKER.as_secs_f64()) as usize;
            if helpers > 0 {
                let (current, next) = (&self.current[done..], &mut next[done..]);
                let helpers = helpers.min(workers.count());
                return compute_together(workers, helpers, current, next, compute_next);
            }
        }
        Ok(())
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

/// What a part of the agents led to besides their next states, if anything.
struct Incident {
    part: usize,
    messages: Vec<Message>,
    outcome: std::result::Result<Result<()>, Box<dyn Any + Send>>,
}

/// Calls `compute_next` for all agents on this thread and up to `helpers` others.
///
/// What would tell the order in which they were computed is put back in order afterwards, on this
/// thread: messages are logged agent by agent, up to the first agent that failed, whose error is
/// returned. A panic counts as an error.
fn compute_together(
    workers: &Workers,
    helpers: usize,
    current: &[GenericAgent],
    next: &mut [GenericAgent],
    compute_next: impl Fn(&GenericAgent, &mut GenericAgent) -> Result<()> + Sync,
) -> Result<()> {
    let part_size = current
        .len()
        .div_ceil((helpers + 1) * PARTS_PER_THREAD)
        .max(1);
    let parts = current
        .chunks(part_size)
        .zip(next.chunks_mut(part_size))
        .enumerate();
    let parts = Mutex::new(parts);
    let incidents = Mutex::new(Vec::new());
    let failed = AtomicBool::new(false);

    workers.work_together(helpers, || {
        let _event = tracing::event("Step Agents");
        // Parts are taken in order. So once one failed, all before it are in work or done, and only
        // those are needed to know the first error.
        while !failed.load(Ordering::Relaxed) {
            let taken = parts.lock().unwrap_or_else(PoisonError::into_inner).next();
            let Some((part, (current, next))) = taken else {
                break;
            };
            let (outcome, messages) = logger::capture(|| {
                catch_unwind(AssertUnwindSafe(|| {
                    let mut agents = current.iter().zip(next);
                    agents.try_for_each(|(current, next)| compute_next(current, next))
                }))
            });
            if !matches!(outcome, Ok(Ok(()))) {
                failed.store(true, Ordering::Relaxed);
            } else if messages.is_empty() {
                continue;
            }
            let incident = Incident {
                part,
                messages,
                outcome,
            };
            incidents
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .push(incident);
        }
    })?;

    let mut incidents = incidents
        .into_inner()
        .unwrap_or_else(PoisonError::into_inner);
    incidents.sort_unstable_by_key(|incident| incident.part);
    for incident in incidents {
        incident.messages.iter().try_for_each(Message::log)?;
        incident
            .outcome
            .unwrap_or_else(|panic| resume_unwind(panic))?;
    }
    Ok(())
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
