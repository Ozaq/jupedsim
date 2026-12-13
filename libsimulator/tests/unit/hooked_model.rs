// SPDX-License-Identifier: LGPL-3.0-or-later
//! A model whose callbacks first run what a test hands them, e.g. a call back into the simulation,
//! as a model written in Python may do it.
//!
//! A model has to be `Send`, which a closure that holds the simulation cannot be. So the hooks belong
//! to the thread, i.e. to the test, instead of the model.

use std::{cell::RefCell, collections::HashMap, rc::Rc};

use simulator::{
    Result,
    agent_view::{AgentStep, AgentView, NeighborStateMapper},
    generic_agent::GenericAgent,
    kernel::Vector,
    operational_models::{
        CollisionFreeSpeedModelTordeux2016, OperationalModel, OperationalModelState,
        OperationalModelType,
    },
};

use crate::simulation_fixtures::model;

/// A callback of the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Hook {
    Check,
    Seed,
    Compute,
    /// Mapping the state of a neighbor. Only in effect while there is such a hook.
    Map,
}

type Action = Rc<dyn Fn() -> Result<()>>;

thread_local! {
    static HOOKS: RefCell<HashMap<Hook, Action>> = RefCell::default();
}

/// Runs `action` first thing in `hook`, whose error becomes the one of the callback.
pub fn set_hook(hook: Hook, action: impl Fn() -> Result<()> + 'static) {
    HOOKS.with_borrow_mut(|hooks| hooks.insert(hook, Rc::new(action)));
}

/// Has to be called at the end of a test whose hooks hold the simulation.
pub fn clear_hooks() {
    let hooks = HOOKS.take();
    drop(hooks);
}

fn has_hook(hook: Hook) -> bool {
    HOOKS.with_borrow(|hooks| hooks.contains_key(&hook))
}

fn run(hook: Hook) -> Result<()> {
    let action = HOOKS.with_borrow(|hooks| hooks.get(&hook).cloned());
    action.map_or(Ok(()), |action| action())
}

pub struct HookedModel(CollisionFreeSpeedModelTordeux2016);

impl HookedModel {
    pub fn new() -> Self {
        Self(model())
    }
}

struct HookedMapper;

impl NeighborStateMapper for HookedMapper {
    fn map_to_current_state(&self, state: &OperationalModelState) -> Result<OperationalModelState> {
        run(Hook::Map)?;
        Ok(state.clone())
    }
}

impl OperationalModel for HookedModel {
    fn model_type(&self) -> OperationalModelType {
        self.0.model_type()
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        run(Hook::Compute)?;
        if has_hook(Hook::Map) {
            let step = step.with_neighbor_state_mapping(&HookedMapper);
            return self.0.compute_next_state(current, next, &step);
        }
        self.0.compute_next_state(current, next, step)
    }

    /// The hooks belong to the thread of the test.
    fn supports_parallel_step(&self) -> bool {
        false
    }

    fn check_model_constraint(&self, agent: &GenericAgent, view: &AgentView<'_>) -> Result<()> {
        run(Hook::Check)?;
        self.0.check_model_constraint(agent, view)
    }

    fn seed_agent_state(&mut self, state: &mut OperationalModelState) -> Result<()> {
        run(Hook::Seed)?;
        self.0.seed_agent_state(state)
    }
}
