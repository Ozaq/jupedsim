// SPDX-License-Identifier: LGPL-3.0-or-later

use std::{
    collections::{BTreeMap, HashMap},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
};

use atomic_refcell::{AtomicRef, AtomicRefCell, AtomicRefMut};

use crate::{
    agent_generations::AgentGenerations,
    agent_removal_system,
    environment_query::Environment,
    error::{Error, Result},
    floorfield_routing_engine::{FloorfieldOptions, GridInfo, SpeedGrid, TravelTimeGrid},
    generic_agent::{AgentId, GenericAgent},
    geometry::{AreaPiece, Geometry, Location, RegionId},
    id_and_name::id_and_name,
    kernel::Point,
    neighborhood_search::NeighborhoodSearch,
    operational_decision_system::OperationalDecisionSystem,
    operational_models::{OperationalModel, OperationalModelState, OperationalModelType},
    polygon::Polygon,
    records::{RemovalRecord, TargetReachedRecord},
    route::{Route, RouteId, RouteTransitionDescription},
    routing_engine::RoutingEngine,
    routing_target::RoutingTarget,
    simulation_clock::SimulationClock,
    stage::{Stage, StageId},
    stage_description::{StageArea, StageDescription},
    stage_manager::StageManager,
    strategical_desicion_system::{self, follow},
    tactical_decision_system,
    timing::Timer,
    tracing,
    workers::{Workers, lock},
};

/// Log levels of the timer probes.
mod log_level {
    pub const GENERAL: i32 = 1;
    pub const DETAILED: i32 = 2;
    pub const DEBUG: i32 = 3;
}

/// Agents walking on a geometry.
///
/// Models may call back into the simulation that runs them. So all methods take `&self`, and the
/// parts are borrowed for as short as possible: while a model runs, its agents are only borrowed
/// shared. Methods that change the simulation fail while another one of them runs, see
/// [`Self::check_can_enter`]; those that only read may be called at any time.
///
/// What a method returns by `AtomicRef` or `AtomicRefMut` has to be dropped before the next call that
/// changes the simulation, which fails otherwise.
///
/// The parts are `AtomicRefCell`s, i.e. `RefCell`s that several threads may share: a model written in
/// Python can let other threads use the simulation it is called by. None of them ever waits for
/// another one; a part that is in use fails to borrow, as it does within one thread. Threads that
/// should wait for each other have to see to that themselves.
pub struct Simulation {
    clock: Mutex<SimulationClock>,
    operational_decision_system: OperationalDecisionSystem,
    stage_manager: AtomicRefCell<StageManager>,
    neighborhood_search: AtomicRefCell<NeighborhoodSearch>,
    geometry: Arc<Geometry>,
    /// `None` once the simulation is closed.
    routing_engine: AtomicRefCell<Option<RoutingEngine>>,
    agents: AtomicRefCell<AgentGenerations>,
    /// Agents that reached an exit or were marked, removed at the beginning of the next iteration.
    marked_for_removal: AtomicRefCell<Vec<RemovalRecord>>,
    reached_targets: AtomicRefCell<Vec<TargetReachedRecord>>,
    removals: AtomicRefCell<Vec<RemovalRecord>>,
    routes: AtomicRefCell<HashMap<RouteId, Route>>,
    /// Only named agents.
    agent_ids_by_name: AtomicRefCell<HashMap<String, AgentId>>,
    timer: Timer,
    /// The entry point that is running and must not be re-entered, by the name its callers know it
    /// under. Entry points that change the simulation must not run while one of them does: they
    /// work on the agent containers, and some of them run callbacks of the model, which may call
    /// back into the simulation. Entry points that only read may run at any time.
    running: Mutex<Option<&'static str>>,
    /// A closed simulation rejects every entry point but `close()` and the timer's.
    closed: AtomicBool,
}

/// Marks an entry point that must not be re-entered as running, for as long as it lives: until scope
/// exit, which includes an error returned out of the iteration pipeline or out of a callback of the
/// model.
struct ReentrancyGuard<'a> {
    running: &'a Mutex<Option<&'static str>>,
}

impl<'a> ReentrancyGuard<'a> {
    /// Fails if another entry point is running.
    fn new(running: &'a Mutex<Option<&'static str>>, operation: &'static str) -> Result<Self> {
        let mut current = lock(running);
        if let Some(current) = *current {
            return Err(still_running(current, operation));
        }
        *current = Some(operation);
        Ok(Self { running })
    }
}

impl Drop for ReentrancyGuard<'_> {
    fn drop(&mut self) {
        *lock(self.running) = None;
    }
}

fn still_running(running: &str, operation: &str) -> Error {
    Error::Simulation(format!(
        "{operation} is not allowed while {running} is running"
    ))
}

/// The pieces of `areas`, each clipped to its region.
fn pieces_of(geometry: &Geometry, areas: &[StageArea]) -> Result<Vec<AreaPiece>> {
    if areas.is_empty() {
        return Err(Error::InvalidValue(
            "A target needs at least one area.".to_owned(),
        ));
    }
    let mut pieces = Vec::new();
    for area in areas {
        pieces.extend(geometry.clip_to_region(&area.polygon, area.region_id)?);
    }
    Ok(pieces)
}

fn closed(operation: &str) -> Error {
    Error::Simulation(format!("{operation} is not allowed in state Closed"))
}

/// The parts of a [`Simulation`] that change, borrowed to be changed. Never held while a callback of
/// the model runs.
struct Parts<'a> {
    stage_manager: AtomicRefMut<'a, StageManager>,
    neighborhood_search: AtomicRefMut<'a, NeighborhoodSearch>,
    routing_engine: AtomicRefMut<'a, RoutingEngine>,
    agents: AtomicRefMut<'a, AgentGenerations>,
    marked_for_removal: AtomicRefMut<'a, Vec<RemovalRecord>>,
    reached_targets: AtomicRefMut<'a, Vec<TargetReachedRecord>>,
    removals: AtomicRefMut<'a, Vec<RemovalRecord>>,
    routes: AtomicRefMut<'a, HashMap<RouteId, Route>>,
    agent_ids_by_name: AtomicRefMut<'a, HashMap<String, AgentId>>,
}

impl Parts<'_> {
    /// Records which of the agents from index `first` on reached their target.
    fn record_reached(&mut self, first: usize, time: f64) -> Result<()> {
        let (agents, previous) = self.agents.current_mut_and_previous();
        strategical_desicion_system::record_reached(
            &mut agents[first..],
            previous,
            &self.routing_engine.floorfield,
            &self.stage_manager,
            time,
            &mut self.reached_targets,
            &mut self.marked_for_removal,
        )
    }

    /// Adds `agent`, with its orientation, and returns its id.
    fn emplace_agent(&mut self, agent: GenericAgent, time: f64) -> Result<AgentId> {
        let id = agent.id;
        if !agent.name.is_empty() {
            self.agent_ids_by_name.insert(agent.name.clone(), id);
        }
        let agents = self.agents.current_mut();
        let added = agents.len();
        agents.push(agent);
        self.neighborhood_search.add_last(agents);
        debug_assert!(self.agents.is_sorted_by_id());
        self.record_reached(added, time)?;
        let added = &mut self.agents.current_mut()[added..];
        tactical_decision_system::run(&mut self.routing_engine, added, &Workers::none())?;
        Ok(id)
    }

    /// `first_stage`, which has to be part of route `route_id`, or the stage the route's first
    /// transition leads to.
    fn first_stage(&mut self, route_id: RouteId, first_stage: Option<StageId>) -> Result<StageId> {
        let route = self
            .routes
            .get_mut(&route_id)
            .ok_or_else(|| unknown_route(route_id))?;
        match first_stage {
            Some(stage_id) => {
                check_stage_in(route, stage_id, &self.stage_manager)?;
                Ok(stage_id)
            }
            None => route.first_stage(&self.stage_manager),
        }
    }
}

/// The agent `id`. Fails if it leaves the simulation.
fn reroutable(agents: &mut AgentGenerations, id: AgentId) -> Result<&mut GenericAgent> {
    let agent = agents.find_mut(id).ok_or_else(|| unknown_agent(id))?;
    if agent.leaving {
        return Err(Error::Simulation(format!(
            "Agent {} leaves the simulation at the beginning of the next iteration; it cannot be \
             rerouted.",
            id_and_name(id, &agent.name)
        )));
    }
    Ok(agent)
}

/// Fails unless the stage exists and is part of `route`.
fn check_stage_in(route: &Route, id: StageId, stage_manager: &StageManager) -> Result<()> {
    let stage = stage_manager.stage(id)?;
    if route.contains(id) {
        return Ok(());
    }
    Err(Error::InvalidValue(format!(
        "Target {} is not part of route {}.",
        id_and_name(id, &stage.name),
        id_and_name(route.id, &route.name)
    )))
}

fn unknown_route(id: RouteId) -> Error {
    Error::NotFound(format!("Unknown route id {id}."))
}

fn unknown_agent(id: AgentId) -> Error {
    Error::NotFound(format!("Trying to access unknown Agent {id}"))
}

impl Simulation {
    const NEIGHBORHOOD_CELL_SIZE: f64 = 2.2;

    /// Shares ownership of the geometry, which is never modified: several simulations, or a
    /// simulation and a routing engine, may use the same geometry. [`Self::geo`] shares it too.
    pub fn new(
        operational_model: Box<dyn OperationalModel>,
        geometry: Arc<Geometry>,
        dt: f64,
        floorfield_options: FloorfieldOptions,
    ) -> Result<Self> {
        Ok(Self {
            clock: Mutex::new(SimulationClock::new(dt)),
            operational_decision_system: OperationalDecisionSystem::new(operational_model),
            stage_manager: AtomicRefCell::default(),
            neighborhood_search: AtomicRefCell::new(NeighborhoodSearch::new(
                Self::NEIGHBORHOOD_CELL_SIZE,
            )),
            routing_engine: AtomicRefCell::new(Some(RoutingEngine::new(
                Arc::clone(&geometry),
                floorfield_options,
            )?)),
            geometry,
            agents: AtomicRefCell::default(),
            marked_for_removal: AtomicRefCell::default(),
            reached_targets: AtomicRefCell::default(),
            removals: AtomicRefCell::default(),
            routes: AtomicRefCell::default(),
            agent_ids_by_name: AtomicRefCell::default(),
            timer: Timer::new(),
            running: Mutex::new(None),
            closed: AtomicBool::new(false),
        })
    }

    /// Lets up to `worker_count` threads help the one that calls [`Self::iterate`], in steps where
    /// that pays off. The results do not depend on it, nor do errors and messages. Without this, there
    /// are none. Fails for more than [`Workers::MAX_COUNT`].
    pub fn with_worker_count(self, worker_count: usize) -> Result<Self> {
        let workers = Workers::new(worker_count)?;
        Ok(Self {
            operational_decision_system: self.operational_decision_system.with_workers(workers),
            ..self
        })
    }

    pub fn worker_count(&self) -> Result<usize> {
        self.check_open("worker_count")?;
        Ok(self.operational_decision_system.workers().count())
    }

    /// An independent copy that goes on exactly as this simulation would: with equal calls, both give
    /// equal results, bit for bit. What happens to one of them never shows in the other.
    ///
    /// Agents, stages and routes keep their ids, so that an id noted before finds the same thing in
    /// both. Those added later get ids that are unique in the process, as always: an agent added to
    /// both has another id in each.
    ///
    /// The geometry is shared, and so are the floor fields until one of the two changes them. The
    /// timers of the copy start at zero, with the log level of this simulation.
    pub fn fork(&self) -> Result<Self> {
        self.fork_with(|model, _| model.fork())
    }

    /// [`Self::fork`], with `copy_model` instead of [`OperationalModel::fork`]. It also gets the
    /// agents of the copy, for a model whose agents have states that share something when cloned, see
    /// [`CustomModelState`](crate::operational_models::CustomModelState).
    ///
    /// `copy_model` may call back into this simulation, like a callback of the model.
    pub fn fork_with(
        &self,
        copy_model: impl FnOnce(
            &dyn OperationalModel,
            &mut [GenericAgent],
        ) -> Result<Box<dyn OperationalModel>>,
    ) -> Result<Self> {
        let _guard = self.enter("fork")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Fork", log_level::DETAILED);
        // Without the previous generation: until the next step replaces it, only agents added later are
        // looked up there, which it does not have.
        let mut agents = AgentGenerations::new();
        agents
            .current_mut()
            .extend_from_slice(self.read(&self.agents, "fork")?.current());
        let operational_decision_system = self
            .operational_decision_system
            .fork_with(|model| copy_model(model, agents.current_mut()))?;
        let routing_engine = self.routing_engine("fork")?.clone();
        Ok(Self {
            clock: Mutex::new(self.now()),
            operational_decision_system,
            stage_manager: self.copied(&self.stage_manager)?,
            neighborhood_search: self.copied(&self.neighborhood_search)?,
            geometry: Arc::clone(&self.geometry),
            routing_engine: AtomicRefCell::new(Some(routing_engine)),
            agents: AtomicRefCell::new(agents),
            marked_for_removal: self.copied(&self.marked_for_removal)?,
            reached_targets: self.copied(&self.reached_targets)?,
            removals: self.copied(&self.removals)?,
            routes: self.copied(&self.routes)?,
            agent_ids_by_name: self.copied(&self.agent_ids_by_name)?,
            timer: self.timer.fresh(),
            running: Mutex::new(None),
            closed: AtomicBool::new(false),
        })
    }

    /// A part of a fork.
    fn copied<T: Clone>(&self, part: &AtomicRefCell<T>) -> Result<AtomicRefCell<T>> {
        Ok(AtomicRefCell::new(self.read(part, "fork")?.clone()))
    }

    fn now(&self) -> SimulationClock {
        *lock(&self.clock)
    }

    /// Fails if the simulation is closed. Every entry point that only reads starts with this.
    fn check_open(&self, operation: &str) -> Result<()> {
        if self.closed.load(Ordering::Acquire) {
            return Err(closed(operation));
        }
        Ok(())
    }

    /// [`Self::check_can_enter`], then `operation` is that entry point until the guard returned goes
    /// out of scope. Every entry point that changes the simulation starts with this, whether or not
    /// it runs callbacks itself.
    ///
    /// Also fails, before anything changes, if the caller still holds an `AtomicRef` to a part of the
    /// simulation.
    fn enter(&self, operation: &'static str) -> Result<ReentrancyGuard<'_>> {
        self.check_can_enter(operation)?;
        drop(self.parts(operation)?);
        ReentrancyGuard::new(&self.running, operation)
    }

    /// Why a part of the simulation that is borrowed already cannot be borrowed for `operation`.
    fn in_use(&self, operation: &str) -> Error {
        match *lock(&self.running) {
            Some(running) if running != operation => still_running(running, operation),
            _ => Error::Simulation(format!(
                "{operation} is not allowed while data of the simulation is borrowed"
            )),
        }
    }

    fn read<'a, T>(&self, part: &'a AtomicRefCell<T>, operation: &str) -> Result<AtomicRef<'a, T>> {
        part.try_borrow().map_err(|_| self.in_use(operation))
    }

    fn change<'a, T>(
        &self,
        part: &'a AtomicRefCell<T>,
        operation: &str,
    ) -> Result<AtomicRefMut<'a, T>> {
        part.try_borrow_mut().map_err(|_| self.in_use(operation))
    }

    fn parts(&self, operation: &str) -> Result<Parts<'_>> {
        let routing_engine = self.change(&self.routing_engine, operation)?;
        Ok(Parts {
            stage_manager: self.change(&self.stage_manager, operation)?,
            neighborhood_search: self.change(&self.neighborhood_search, operation)?,
            routing_engine: AtomicRefMut::filter_map(routing_engine, Option::as_mut)
                .ok_or_else(|| closed(operation))?,
            agents: self.change(&self.agents, operation)?,
            marked_for_removal: self.change(&self.marked_for_removal, operation)?,
            reached_targets: self.change(&self.reached_targets, operation)?,
            removals: self.change(&self.removals, operation)?,
            routes: self.change(&self.routes, operation)?,
            agent_ids_by_name: self.change(&self.agent_ids_by_name, operation)?,
        })
    }

    fn routing_engine(&self, operation: &str) -> Result<AtomicRef<'_, RoutingEngine>> {
        AtomicRef::filter_map(self.read(&self.routing_engine, operation)?, Option::as_ref)
            .ok_or_else(|| closed(operation))
    }

    /// Fails if the geometry has no region `region_id`.
    fn check_region(&self, region_id: RegionId) -> Result<()> {
        if region_id.0 >= self.geometry.region_count() {
            return Err(Error::NotFound(format!("Unknown region ID {region_id}")));
        }
        Ok(())
    }

    /// Fails unless `location` lies on this simulation's geometry.
    fn check_on_own_geometry(&self, location: &Location, what: &str) -> Result<()> {
        if location.belongs_to(&self.geometry) {
            return Ok(());
        }
        Err(Error::InvalidValue(format!(
            "{what} {location} belongs to another geometry."
        )))
    }

    /// Fails unless `location` lies on this simulation's geometry, where the floor field can route
    /// from it. The precondition of every entry point that routes from a location or to it: no
    /// routing query fails later for where it is asked.
    fn check_routable(&self, location: &Location, what: &str, operation: &str) -> Result<()> {
        self.check_on_own_geometry(location, what)?;
        if self.routing_engine(operation)?.can_route_from(location) {
            return Ok(());
        }
        Err(Error::InvalidValue(format!(
            "{what} {location} cannot be routed: the floor field has no walkable cell within two \
             cells of it."
        )))
    }

    /// Fails if another agent has `name`.
    fn check_agent_name(&self, name: &str) -> Result<()> {
        if !name.is_empty() && self.agent_named(name)?.is_some() {
            return Err(Error::InvalidValue(format!(
                "The agent name '{name}' is already used."
            )));
        }
        Ok(())
    }

    /// Fails if the model does not accept the new `agent`, which is not in the simulation yet, and
    /// lets the model seed its state otherwise.
    ///
    /// Seeding is the last thing that can reject an agent, so this comes before whatever leaves a
    /// trace; and only once the agent is validated, so that a rejected one takes no stream from the
    /// model's sequence.
    fn admit(&self, agent: &mut GenericAgent) -> Result<()> {
        let state_type = agent.state.model_type();
        let model_type = self.operational_decision_system.model_type();
        if state_type != model_type {
            return Err(Error::InvalidType(format!(
                "Agent model data of type '{state_type}' does not match the simulation's \
                 operational model '{model_type}'"
            )));
        }
        self.operational_decision_system.validate_agent(
            agent,
            &*self.read(&self.neighborhood_search, "add_agent")?,
            &self.geometry,
            self.read(&self.agents, "add_agent")?.current(),
        )?;
        self.operational_decision_system
            .seed_agent_state(&mut agent.state)
    }

    /// Fails if an entry point that must not be re-entered is running.
    pub fn check_not_running(&self, operation: &str) -> Result<()> {
        match *lock(&self.running) {
            Some(running) => Err(still_running(running, operation)),
            None => Ok(()),
        }
    }

    /// Fails if the simulation is closed, or if an entry point that must not be re-entered is
    /// running: how `operation`, an entry point that changes the simulation, would fail first. Lets
    /// a caller that does work of its own before calling it fail before that work.
    pub fn check_can_enter(&self, operation: &str) -> Result<()> {
        self.check_open(operation)?;
        self.check_not_running(operation)
    }

    pub fn clock(&self) -> Result<SimulationClock> {
        self.check_open("clock")?;
        Ok(self.now())
    }

    pub fn set_tracing(&self, on: bool) -> Result<()> {
        self.check_open("set_tracing")?;
        if on {
            tracing::enable();
        } else {
            tracing::disable();
        }
        Ok(())
    }

    pub fn iterate(&self) -> Result<()> {
        let _guard = self.enter("iterate")?;
        let _total = self
            .timer
            .scoped_timer_and_trace("Total Iteration", log_level::GENERAL);

        self.route_agents()?;
        {
            let _timer = self
                .timer
                .scoped_timer_and_trace("Operational Decision System", log_level::GENERAL);
            self.move_agents()?;
        }
        let clock = {
            let mut clock = lock(&self.clock);
            clock.advance();
            *clock
        };

        let _timer = self
            .timer
            .scoped_timer_and_trace("Strategical Decision System", log_level::GENERAL);
        self.parts("iterate")?
            .record_reached(0, clock.elapsed_time())
    }

    /// What an iteration does before the model runs: agents leave, and the others learn where to go.
    fn route_agents(&self) -> Result<()> {
        let mut parts = self.parts("iterate")?;
        let parts = &mut parts;
        parts.reached_targets.clear();
        {
            let _timer = self
                .timer
                .scoped_timer_and_trace("Agent Removal System", log_level::DETAILED);
            parts.removals.clear();
            std::mem::swap(&mut *parts.removals, &mut *parts.marked_for_removal);
            if !parts.removals.is_empty() {
                agent_removal_system::run(
                    parts.agents.current_mut(),
                    &mut parts.stage_manager,
                    &mut parts.agent_ids_by_name,
                )?;
                debug_assert!(parts.agents.is_sorted_by_id());
            }
        }
        {
            let _timer = self
                .timer
                .scoped_timer_and_trace("Neighborhood Search", log_level::DETAILED);
            parts.neighborhood_search.update(parts.agents.current());
        }
        {
            let _timer = self
                .timer
                .scoped_timer_and_trace("Strategical Decision System", log_level::GENERAL);
            strategical_desicion_system::run(
                &mut parts.routes,
                parts.agents.current_mut(),
                &mut parts.stage_manager,
            )?;
        }
        let _timer = self
            .timer
            .scoped_timer_and_trace("Tactical Decision System", log_level::GENERAL);
        parts.routing_engine.forget_unused_locations();
        tactical_decision_system::run(
            &mut parts.routing_engine,
            parts.agents.current_mut(),
            self.operational_decision_system.workers(),
        )
    }

    /// Lets the model move all agents. If it fails, they stay as they are.
    fn move_agents(&self) -> Result<()> {
        let mut next = self.change(&self.agents, "iterate")?.take_next();
        // The model may call back: only shared borrows from here on.
        let moved = self.operational_decision_system.compute_next(
            self.now().dt(),
            &*self.read(&self.neighborhood_search, "iterate")?,
            &self.geometry,
            &*self.read(&self.agents, "iterate")?,
            &mut next,
        );
        // Fails if the model kept a reference to a part of the simulation. Nothing has changed then.
        let parts = self.parts("iterate");
        if let Err(error) = moved {
            if let Ok(mut parts) = parts {
                parts.agents.abandon_step(next);
            }
            return Err(error);
        }
        let mut parts = parts?;
        parts.agents.finish_step(next);
        // Agents moved during the operational step; rebuild the grid so cell membership reflects
        // the new positions for queries before the next iteration (agents_in_range, add_agent
        // validation).
        let parts = &mut parts;
        parts.neighborhood_search.update(parts.agents.current());
        debug_assert!(parts.agents.is_sorted_by_id());
        Ok(())
    }

    /// Closes the simulation freeing memory. Every entry point (except timer's) fails afterwards.
    /// Closing twice is fine, closing from within an operation is not.
    ///
    /// The model and the states of the agents are dropped, too: those written in Python may refer to
    /// this simulation, and would keep it alive. Agents that the caller holds a reference to stay.
    pub fn close(&self) -> Result<()> {
        // Dropped after everything borrowed here: that may run code of the model, which may ask the
        // simulation something.
        let _model_and_agents = {
            let _guard = ReentrancyGuard::new(&self.running, "close")?;
            let mut routing_engine = self.change(&self.routing_engine, "close")?;
            let model = self.operational_decision_system.take_model()?;
            self.closed.store(true, Ordering::Release);
            *routing_engine = None;
            let mut taken = AgentGenerations::new();
            if let Ok(mut agents) = self.agents.try_borrow_mut()
                && let Ok(mut neighborhood_search) = self.neighborhood_search.try_borrow_mut()
            {
                std::mem::swap(&mut taken, &mut *agents);
                *neighborhood_search = NeighborhoodSearch::new(Self::NEIGHBORHOOD_CELL_SIZE);
            }
            (model, taken)
        };
        Ok(())
    }

    /// `name` has to be unique among the stages, unless empty, which means no name.
    pub fn add_stage(&self, description: &StageDescription, name: String) -> Result<StageId> {
        let _guard = self.enter("add_target")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Add Target", log_level::DETAILED);
        let mut parts = self.parts("add_target")?;
        if !name.is_empty() && parts.stage_manager.stages().any(|stage| stage.name == name) {
            return Err(Error::InvalidValue(format!(
                "The target name '{name}' is already used."
            )));
        }
        let pieces = pieces_of(&self.geometry, &description.areas)?;
        let destination = parts.routing_engine.register_destination(&pieces)?;
        parts
            .stage_manager
            .add_stage(Stage::new(description.kind, destination, name))
    }

    /// See [`Route::new`] for what `transitions` must hold. `name` has to be unique among the
    /// routes, unless empty, which means no name.
    pub fn add_route(
        &self,
        transitions: &[RouteTransitionDescription],
        name: String,
    ) -> Result<RouteId> {
        let _guard = self.enter("add_route")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Add Route", log_level::DETAILED);
        let mut parts = self.parts("add_route")?;
        if !name.is_empty() && parts.routes.values().any(|route| route.name == name) {
            return Err(Error::InvalidValue(format!(
                "The route name '{name}' is already used."
            )));
        }
        let route = Route::new(transitions, name, &parts.stage_manager)?;
        let id = route.id;
        parts.routes.insert(id, route);
        Ok(id)
    }

    /// Removes the agent at the beginning of the next iteration. Nothing changes for an agent that
    /// is about to leave already.
    pub fn mark_agent_for_removal(&self, id: AgentId) -> Result<()> {
        let _guard = self.enter("mark_agent_for_removal")?;
        let _event = tracing::event("Simulation::mark_agent_for_removal");
        let mut parts = self.parts("mark_agent_for_removal")?;
        let agent = parts
            .agents
            .find_mut(id)
            .ok_or_else(|| Error::NotFound(format!("Unknown agent id {id}")))?;
        if !agent.leaving {
            agent.leaving = true;
            parts.marked_for_removal.push(RemovalRecord {
                agent_id: id,
                exit: None,
                time: self.now().elapsed_time(),
            });
        }
        Ok(())
    }

    /// The targets reached in the most recent iteration, and by the agents added since.
    pub fn reached_targets(&self) -> Result<Vec<TargetReachedRecord>> {
        self.check_open("reached_targets")?;
        Ok(self.read(&self.reached_targets, "reached_targets")?.clone())
    }

    /// The agents removed at the beginning of the most recent iteration.
    pub fn removed_agents(&self) -> Result<Vec<RemovalRecord>> {
        self.check_open("removed_agents")?;
        Ok(self.read(&self.removals, "removed_agents")?.clone())
    }

    pub fn agent_count(&self) -> Result<usize> {
        self.check_open("agent_count")?;
        Ok(self.read(&self.agents, "agent_count")?.current().len())
    }

    pub fn elapsed_time(&self) -> Result<f64> {
        self.check_open("elapsed_time")?;
        Ok(self.now().elapsed_time())
    }

    pub fn dt(&self) -> Result<f64> {
        self.check_open("dt")?;
        Ok(self.now().dt())
    }

    pub fn iteration(&self) -> Result<u64> {
        self.check_open("iteration")?;
        Ok(self.now().iteration())
    }

    /// Lets the agent follow `route_id`, from `first_stage` on, or from where the route's first
    /// transition leads if none is given. The agent reaches its new target after the next step at
    /// the earliest, even if it stands in it already. Every way to reroute fails for an agent that
    /// leaves the simulation: it reached an exit, or was marked for removal.
    pub fn reroute(
        &self,
        agent_id: AgentId,
        route_id: RouteId,
        first_stage: Option<StageId>,
    ) -> Result<()> {
        let _guard = self.enter("reroute")?;
        let mut parts = self.parts("reroute")?;
        // Checked first: choosing a stage takes a turn in the route's first transition.
        reroutable(&mut parts.agents, agent_id)?;
        let stage_id = parts.first_stage(route_id, first_stage)?;
        let parts = &mut parts;
        let agent = reroutable(&mut parts.agents, agent_id)?;
        follow(agent, route_id, stage_id, &mut parts.stage_manager)
    }

    /// Lets the agent go on from `first_stage` along the route it follows.
    pub fn reroute_to_stage(&self, agent_id: AgentId, first_stage: StageId) -> Result<()> {
        let _guard = self.enter("reroute")?;
        let mut parts = self.parts("reroute")?;
        let Some(route_id) = reroutable(&mut parts.agents, agent_id)?.route_id() else {
            return Err(Error::InvalidValue(
                "The agent has no route; pass route=.".to_owned(),
            ));
        };
        let stage_id = parts.first_stage(route_id, Some(first_stage))?;
        let parts = &mut parts;
        let agent = reroutable(&mut parts.agents, agent_id)?;
        follow(agent, route_id, stage_id, &mut parts.stage_manager)
    }

    /// Steers the agent to `steer_to`, off its route.
    pub fn reroute_to_location(&self, agent_id: AgentId, steer_to: &Location) -> Result<()> {
        let _guard = self.enter("reroute")?;
        self.check_routable(steer_to, "steer_to", "reroute")?;
        let mut parts = self.parts("reroute")?;
        let parts = &mut parts;
        let agent = reroutable(&mut parts.agents, agent_id)?;
        let left = agent.stage_id();
        agent.current_target = RoutingTarget::Location(*steer_to);
        agent.target_reached = false;
        if let Some(left) = left {
            parts.stage_manager.handle_remove_agent(left)?;
        }
        Ok(())
    }

    /// Ids of the agents within `distance` of `from` that are neighbors in the sense of the
    /// operational models: in plain sight over the surface, see [`Geometry::no_geometry_between`].
    /// Agents on a floor above or below are not.
    pub fn agents_in_range(&self, from: &Location, distance: f64) -> Result<Vec<AgentId>> {
        self.check_open("agents_in_range")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Agents in Range", log_level::DEBUG);
        self.check_on_own_geometry(from, "location")?;
        let agents = self.read(&self.agents, "agents_in_range")?;
        let mut neighbor_ids = Vec::new();
        self.read(&self.neighborhood_search, "agents_in_range")?
            .try_for_each_in_range(agents.current(), from.xy(), distance, |agent| {
                if self.geometry.no_geometry_between(from, &agent.location)? {
                    neighbor_ids.push(agent.id);
                }
                Ok::<_, Error>(())
            })?;
        Ok(neighbor_ids)
    }

    /// Ids of the agents inside `polygon`, clipped to region `region_id` as a stage area is.
    /// Fails if `polygon` does not intersect that region.
    pub fn agents_in_polygon(
        &self,
        polygon: &Polygon,
        region_id: RegionId,
    ) -> Result<Vec<AgentId>> {
        self.check_open("agents_in_polygon")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Agents in Polygon", log_level::DEBUG);
        let agents = self.read(&self.agents, "agents_in_polygon")?;
        let neighborhood_search = self.read(&self.neighborhood_search, "agents_in_polygon")?;
        let mut ids = Vec::new();
        for piece in self.geometry.clip_to_region(polygon, region_id)? {
            let clipped = Polygon::from_valid_ring(piece.polygon);
            let (center, radius) = clipped.containing_circle();
            ids.extend(
                neighborhood_search
                    .in_range(agents.current(), center, radius)
                    .into_iter()
                    .filter(|agent| {
                        agent.location.region() == region_id
                            && clipped.is_inside(agent.location.xy())
                    })
                    .map(|agent| agent.id),
            );
        }
        Ok(ids)
    }

    /// Adds an agent at `location` that follows `route_id`, see [`Self::reroute`]. An agent added
    /// inside its first stage has reached it; it moves on in the next iteration.
    /// `name` has to be unique among the agents, unless empty, which means no name; it is free
    /// again once its agent has left.
    pub fn add_agent(
        &self,
        location: &Location,
        route_id: RouteId,
        first_stage: Option<StageId>,
        state: OperationalModelState,
        name: String,
    ) -> Result<AgentId> {
        let _guard = self.enter("add_agent")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Add Agent", log_level::DETAILED);
        self.check_routable(location, "location", "add_agent")?;
        self.check_agent_name(&name)?;
        {
            let route = self.route(route_id)?;
            if let Some(stage_id) = first_stage {
                let stage_manager = self.read(&self.stage_manager, "add_agent")?;
                check_stage_in(&route, stage_id, &stage_manager)?;
            }
        }
        let mut agent = GenericAgent::new(*location, state);
        agent.name = name;
        self.admit(&mut agent)?;
        // Only now, so that a rejected agent takes no turn in the route's first transition: nothing
        // from here on can reject it.
        let mut parts = self.parts("add_agent")?;
        let stage_id = parts.first_stage(route_id, first_stage)?;
        follow(&mut agent, route_id, stage_id, &mut parts.stage_manager)?;
        parts.emplace_agent(agent, self.now().elapsed_time())
    }

    /// Adds an agent at `location` that is steered to `steer_to`. For `name` see
    /// [`Self::add_agent`].
    pub fn add_steered_agent(
        &self,
        location: &Location,
        steer_to: &Location,
        state: OperationalModelState,
        name: String,
    ) -> Result<AgentId> {
        let _guard = self.enter("add_agent")?;
        let _timer = self
            .timer
            .scoped_timer_and_trace("Add Agent", log_level::DETAILED);
        self.check_routable(location, "location", "add_agent")?;
        self.check_routable(steer_to, "steer_to", "add_agent")?;
        self.check_agent_name(&name)?;
        let mut agent = GenericAgent::new(*location, state);
        agent.name = name;
        agent.current_target = RoutingTarget::Location(*steer_to);
        self.admit(&mut agent)?;
        self.parts("add_agent")?
            .emplace_agent(agent, self.now().elapsed_time())
    }

    /// The agent named `name`, if there is one; never one for the empty name.
    pub fn agent_named(&self, name: &str) -> Result<Option<AgentId>> {
        self.check_open("agent_named")?;
        let ids = self.read(&self.agent_ids_by_name, "agent_named")?;
        Ok(ids.get(name).copied())
    }

    /// See [`Geometry::get_location`].
    pub fn get_location(&self, xy: Point, region_id: RegionId) -> Result<Location> {
        self.check_open("get_location")?;
        self.geometry.get_location(xy, region_id)
    }

    /// Whether agent `id` is in the simulation.
    pub fn has_agent(&self, id: AgentId) -> Result<bool> {
        self.check_open("has_agent")?;
        Ok(self.read(&self.agents, "has_agent")?.find(id).is_some())
    }

    pub fn agent(&self, id: AgentId) -> Result<AtomicRef<'_, GenericAgent>> {
        self.check_open("agent")?;
        let _event = tracing::event("Simulation::agent");
        self.agent_again(id)
    }

    /// Like [`Self::agent`], for callers that keep the id instead of the reference, as the Python
    /// objects do: the trace shows how often an agent was asked for, not how often such a caller
    /// had to find it again.
    pub fn agent_again(&self, id: AgentId) -> Result<AtomicRef<'_, GenericAgent>> {
        self.check_open("agent")?;
        let agents = self.read(&self.agents, "agent")?;
        AtomicRef::filter_map(agents, |agents| agents.find(id)).ok_or_else(|| unknown_agent(id))
    }

    /// What the models see of the simulation. May be asked for at any time, also by a model while it
    /// runs: a model that cannot keep the view it was called with, as one written in Python, makes
    /// its own from this and the agent.
    pub fn environment(&self) -> Result<Environment<'_>> {
        Ok(Environment::new(
            &self.geometry,
            self.read(&self.neighborhood_search, "environment")?,
            self.read(&self.agents, "environment")?,
        ))
    }

    /// The agent, to change its state. Fails while a model runs.
    pub fn agent_mut(&self, id: AgentId) -> Result<AtomicRefMut<'_, GenericAgent>> {
        self.check_open("agent")?;
        let _event = tracing::event("Simulation::agent");
        self.agent_again_mut(id)
    }

    /// [`Self::agent_again`], to change the agent's state.
    pub fn agent_again_mut(&self, id: AgentId) -> Result<AtomicRefMut<'_, GenericAgent>> {
        self.check_open("agent")?;
        let agents = self.change(&self.agents, "agent")?;
        AtomicRefMut::filter_map(agents, |agents| agents.find_mut(id))
            .ok_or_else(|| unknown_agent(id))
    }

    /// All agents, by ascending id.
    pub fn agents(&self) -> Result<AtomicRef<'_, [GenericAgent]>> {
        self.check_open("agents")?;
        let agents = self.read(&self.agents, "agents")?;
        Ok(AtomicRef::map(agents, AgentGenerations::current))
    }

    pub fn model_type(&self) -> Result<OperationalModelType> {
        self.check_open("model_type")?;
        Ok(self.operational_decision_system.model_type())
    }

    pub fn stage(&self, id: StageId) -> Result<AtomicRef<'_, Stage>> {
        self.check_open("target")?;
        // The error says more than the `None` that `AtomicRef::filter_map` takes.
        let stage_manager = self.read(&self.stage_manager, "target")?;
        stage_manager.stage(id)?;
        AtomicRef::filter_map(stage_manager, |stages| stages.stage(id).ok())
            .ok_or_else(|| Error::NotFound(format!("Unknown target id {id}.")))
    }

    /// Ids of all stages, in ascending order.
    pub fn stage_ids(&self) -> Result<Vec<StageId>> {
        self.check_open("targets")?;
        let stage_manager = self.read(&self.stage_manager, "targets")?;
        Ok(stage_manager.stages().map(|stage| stage.id).collect())
    }

    pub fn route(&self, id: RouteId) -> Result<AtomicRef<'_, Route>> {
        self.check_open("route")?;
        let routes = self.read(&self.routes, "route")?;
        AtomicRef::filter_map(routes, |routes| routes.get(&id)).ok_or_else(|| unknown_route(id))
    }

    /// Ids of all routes, in ascending order.
    pub fn route_ids(&self) -> Result<Vec<RouteId>> {
        self.check_open("route_ids")?;
        let mut ids: Vec<RouteId> = self
            .read(&self.routes, "route_ids")?
            .keys()
            .copied()
            .collect();
        ids.sort_unstable();
        Ok(ids)
    }

    /// Travel times to the area of stage `stage_id` over the grid of every region, by region id.
    pub fn travel_times(&self, stage_id: StageId) -> Result<BTreeMap<RegionId, TravelTimeGrid>> {
        let _guard = self.enter("travel_times")?;
        let parts = self.parts("travel_times")?;
        let destination = parts.stage_manager.stage(stage_id)?.destination;
        self.geometry
            .region_ids()
            .map(|region_id| {
                let engine = &parts.routing_engine.floorfield;
                Ok((region_id, engine.travel_times(region_id, destination)?))
            })
            .collect()
    }

    /// Travel time in seconds from `from` to the area of stage `stage_id`, see
    /// `FloorfieldRoutingEngine::travel_time`.
    pub fn travel_time(&self, stage_id: StageId, from: &Location) -> Result<f64> {
        let _guard = self.enter("travel_time")?;
        self.check_routable(from, "location", "travel_time")?;
        let parts = self.parts("travel_time")?;
        let destination = parts.stage_manager.stage(stage_id)?.destination;
        let engine = &parts.routing_engine.floorfield;
        engine.travel_time(from, destination)
    }

    /// Speed fields every stage without an override is routed with, by region id.
    pub fn default_speed_fields(&self) -> Result<BTreeMap<RegionId, SpeedGrid>> {
        self.check_open("default_speed_fields")?;
        let engine = self.routing_engine("default_speed_fields")?;
        self.geometry
            .region_ids()
            .map(|region_id| Ok((region_id, engine.default_speed(region_id)?)))
            .collect()
    }

    /// Placement of the floor field grid of `region_id`, which its travel times and speed fields
    /// lie on. Fails for an unknown region.
    pub fn grid_info(&self, region_id: RegionId) -> Result<GridInfo> {
        self.check_open("grid_info")?;
        self.check_region(region_id)?;
        self.routing_engine("grid_info")?.grid_info(region_id)
    }

    /// Replaces the default speed field of `region_id`, see
    /// `FloorfieldRoutingEngine::set_default_speed` for what `values` must hold.
    pub fn set_default_speed_field(&self, region_id: RegionId, values: &[f64]) -> Result<()> {
        let _guard = self.enter("set_default_speed_field")?;
        self.check_region(region_id)?;
        self.parts("set_default_speed_field")?
            .routing_engine
            .set_default_speed(region_id, values)
    }

    /// The speed fields of stage `stage_id`'s own, by region id: `None` where it is routed with the
    /// default.
    pub fn custom_speed_fields(
        &self,
        stage_id: StageId,
    ) -> Result<BTreeMap<RegionId, Option<SpeedGrid>>> {
        self.check_open("custom_speed_fields")?;
        let destination = self
            .read(&self.stage_manager, "custom_speed_fields")?
            .stage(stage_id)?
            .destination;
        let engine = &self.routing_engine("custom_speed_fields")?.floorfield;
        self.geometry
            .region_ids()
            .map(|region_id| {
                // With an override in place, the destination's speed field is that override.
                let grid = if engine.has_speed_override(region_id, destination)? {
                    Some(engine.speed(region_id, destination)?)
                } else {
                    None
                };
                Ok((region_id, grid))
            })
            .collect()
    }

    /// Whether stage `stage_id` has a speed field of its own in `region_id`, without copying it.
    /// Fails for an unknown region.
    pub fn has_custom_speed_field(&self, stage_id: StageId, region_id: RegionId) -> Result<bool> {
        self.check_open("has_custom_speed_field")?;
        self.check_region(region_id)?;
        let destination = self
            .read(&self.stage_manager, "has_custom_speed_field")?
            .stage(stage_id)?
            .destination;
        let engine = &self.routing_engine("has_custom_speed_field")?.floorfield;
        engine.has_speed_override(region_id, destination)
    }

    /// Routes agents to the area of stage `stage_id` with `values` in `region_id` instead of the
    /// default speed field. Other stages are not affected.
    pub fn set_custom_speed_field(
        &self,
        stage_id: StageId,
        region_id: RegionId,
        values: &[f64],
    ) -> Result<()> {
        let _guard = self.enter("set_custom_speed_field")?;
        self.check_region(region_id)?;
        let mut parts = self.parts("set_custom_speed_field")?;
        let destination = parts.stage_manager.stage(stage_id)?.destination;
        let engine = &mut parts.routing_engine.floorfield;
        engine.set_speed_override(region_id, destination, values)
    }

    /// Routes agents to the area of stage `stage_id` with the default speed field of `region_id`
    /// again.
    pub fn clear_custom_speed_field(&self, stage_id: StageId, region_id: RegionId) -> Result<()> {
        let _guard = self.enter("clear_custom_speed_field")?;
        self.check_region(region_id)?;
        let mut parts = self.parts("clear_custom_speed_field")?;
        let destination = parts.stage_manager.stage(stage_id)?.destination;
        let engine = &mut parts.routing_engine.floorfield;
        engine.clear_speed_override(region_id, destination)
    }

    /// The geometry this simulation runs on.
    pub fn geo(&self) -> Result<&Arc<Geometry>> {
        self.check_open("geo")?;
        Ok(&self.geometry)
    }

    pub fn push_timer(&self, name: &str, log_level: i32) {
        self.timer.push_timer_probe(name, log_level);
    }

    pub fn pop_timer(&self, name: &str) {
        self.timer.pop_timer_probe(name);
    }

    pub fn set_timer_log_level(&self, level: i32) {
        self.timer.set_log_level(level);
    }

    /// In microseconds, see [`Timer::duration`].
    pub fn timer_duration(&self, name: &str) -> u64 {
        self.timer.duration(name)
    }

    /// In microseconds, see [`Timer::durations`].
    pub fn timer_durations(&self) -> BTreeMap<String, u64> {
        self.timer.durations()
    }
}
