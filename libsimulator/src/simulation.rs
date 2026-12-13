// SPDX-License-Identifier: LGPL-3.0-or-later
// Skeleton: remove with the last todo!().
#![allow(dead_code, unused_variables)]

use std::{
    cell::{Cell, Ref, RefCell, RefMut},
    collections::{BTreeMap, HashMap},
    sync::Arc,
};

use crate::{
    agent_generations::AgentGenerations,
    error::Result,
    floorfield_routing_engine::{FloorfieldOptions, GridInfo, SpeedGrid, TravelTimeGrid},
    generic_agent::{AgentId, GenericAgent},
    geometry::{Geometry, Location},
    kernel::Point,
    neighborhood_search::NeighborhoodSearch,
    operational_decision_system::OperationalDecisionSystem,
    operational_models::{OperationalModel, OperationalModelState, OperationalModelType},
    polygon::Polygon,
    records::{RemovalRecord, TargetReachedRecord},
    route::{Route, RouteId, RouteTransitionDescription},
    routing_engine::RoutingEngine,
    simulation_clock::SimulationClock,
    stage::{Stage, StageId},
    stage_description::StageDescription,
    stage_manager::StageManager,
    timing::Timer,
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
/// What a method returns by `Ref` has to be dropped before the next call that changes the
/// simulation.
pub struct Simulation {
    clock: Cell<SimulationClock>,
    operational_decision_system: OperationalDecisionSystem,
    stage_manager: RefCell<StageManager>,
    neighborhood_search: RefCell<NeighborhoodSearch>,
    geometry: Arc<Geometry>,
    /// `None` once the simulation is closed.
    routing_engine: RefCell<Option<RoutingEngine>>,
    agents: RefCell<AgentGenerations>,
    /// Agents that reached an exit or were marked, removed at the beginning of the next iteration.
    marked_for_removal: RefCell<Vec<RemovalRecord>>,
    reached_targets: RefCell<Vec<TargetReachedRecord>>,
    removals: RefCell<Vec<RemovalRecord>>,
    routes: RefCell<HashMap<RouteId, Route>>,
    /// Only named agents.
    agent_ids_by_name: RefCell<HashMap<String, AgentId>>,
    timer: Timer,
    /// The entry point that is running and must not be re-entered, by the name its callers know it
    /// under. Entry points that change the simulation must not run while one of them does: they
    /// work on the agent containers, and some of them run callbacks of the model, which may call
    /// back into the simulation. Entry points that only read may run at any time.
    running: Cell<Option<&'static str>>,
    /// A closed simulation rejects every entry point but `close()` and the timer's.
    closed: Cell<bool>,
}

/// Marks an entry point that must not be re-entered as running, for as long as it lives: until scope
/// exit, which includes an error returned out of the iteration pipeline or out of a callback of the
/// model.
struct ReentrancyGuard<'a> {
    running: &'a Cell<Option<&'static str>>,
}

impl<'a> ReentrancyGuard<'a> {
    fn new(running: &'a Cell<Option<&'static str>>, operation: &'static str) -> Self {
        running.set(Some(operation));
        Self { running }
    }
}

impl Drop for ReentrancyGuard<'_> {
    fn drop(&mut self) {
        self.running.set(None);
    }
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
            clock: Cell::new(SimulationClock::new(dt)),
            operational_decision_system: OperationalDecisionSystem::new(operational_model),
            stage_manager: RefCell::default(),
            neighborhood_search: RefCell::new(NeighborhoodSearch::new(
                Self::NEIGHBORHOOD_CELL_SIZE,
            )),
            routing_engine: RefCell::new(Some(RoutingEngine::new(
                Arc::clone(&geometry),
                floorfield_options,
            )?)),
            geometry,
            agents: RefCell::default(),
            marked_for_removal: RefCell::default(),
            reached_targets: RefCell::default(),
            removals: RefCell::default(),
            routes: RefCell::default(),
            agent_ids_by_name: RefCell::default(),
            timer: Timer::new(),
            running: Cell::new(None),
            closed: Cell::new(false),
        })
    }

    /// Fails if an entry point that must not be re-entered is running.
    pub fn check_not_running(&self, operation: &str) -> Result<()> {
        todo!()
    }

    /// Fails if the simulation is closed, or if an entry point that must not be re-entered is
    /// running: how `operation`, an entry point that changes the simulation, would fail first. Lets
    /// a caller that does work of its own before calling it fail before that work.
    pub fn check_can_enter(&self, operation: &str) -> Result<()> {
        todo!()
    }

    pub fn clock(&self) -> Result<SimulationClock> {
        todo!()
    }

    pub fn set_tracing(&self, on: bool) -> Result<()> {
        todo!()
    }

    pub fn iterate(&self) -> Result<()> {
        todo!()
    }

    /// Closes the simulation freeing memory. Every entry point (except timer's) fails afterwards.
    /// Closing twice is fine, closing from within an operation is not.
    pub fn close(&self) -> Result<()> {
        todo!()
    }

    /// `name` has to be unique among the stages, unless empty, which means no name.
    pub fn add_stage(&self, description: &StageDescription, name: String) -> Result<StageId> {
        todo!()
    }

    /// See [`Route::new`] for what `transitions` must hold. `name` has to be unique among the
    /// routes, unless empty, which means no name.
    pub fn add_route(
        &self,
        transitions: &[RouteTransitionDescription],
        name: String,
    ) -> Result<RouteId> {
        todo!()
    }

    /// Removes the agent at the beginning of the next iteration. Nothing changes for an agent that
    /// is about to leave already.
    pub fn mark_agent_for_removal(&self, id: AgentId) -> Result<()> {
        todo!()
    }

    /// The targets reached in the most recent iteration, and by the agents added since.
    pub fn reached_targets(&self) -> Result<Vec<TargetReachedRecord>> {
        todo!()
    }

    /// The agents removed at the beginning of the most recent iteration.
    pub fn removed_agents(&self) -> Result<Vec<RemovalRecord>> {
        todo!()
    }

    pub fn agent_count(&self) -> Result<usize> {
        todo!()
    }

    pub fn elapsed_time(&self) -> Result<f64> {
        todo!()
    }

    pub fn dt(&self) -> Result<f64> {
        todo!()
    }

    pub fn iteration(&self) -> Result<u64> {
        todo!()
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
        todo!()
    }

    /// Lets the agent go on from `first_stage` along the route it follows.
    pub fn reroute_to_stage(&self, agent_id: AgentId, first_stage: StageId) -> Result<()> {
        todo!()
    }

    /// Steers the agent to `steer_to`, off its route.
    pub fn reroute_to_location(&self, agent_id: AgentId, steer_to: &Location) -> Result<()> {
        todo!()
    }

    /// Ids of the agents within `distance` of `from` that are neighbors in the sense of the
    /// operational models: in plain sight over the surface, see [`Geometry::no_geometry_between`].
    /// Agents on a floor above or below are not.
    pub fn agents_in_range(&self, from: &Location, distance: f64) -> Result<Vec<AgentId>> {
        todo!()
    }

    /// Ids of the agents inside `polygon`, clipped to region `region_id` as a stage area is.
    /// Fails if `polygon` does not intersect that region.
    pub fn agents_in_polygon(&self, polygon: &Polygon, region_id: usize) -> Result<Vec<AgentId>> {
        todo!()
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
        todo!()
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
        todo!()
    }

    /// The agent named `name`, if there is one; never one for the empty name.
    pub fn agent_named(&self, name: &str) -> Result<Option<AgentId>> {
        todo!()
    }

    /// See [`Geometry::get_location`].
    pub fn get_location(&self, xy: Point, region_id: usize) -> Result<Location> {
        todo!()
    }

    /// Whether agent `id` is in the simulation.
    pub fn has_agent(&self, id: AgentId) -> Result<bool> {
        todo!()
    }

    pub fn agent(&self, id: AgentId) -> Result<Ref<'_, GenericAgent>> {
        todo!()
    }

    /// The agent, to change its state. Fails while a model runs.
    pub fn agent_mut(&self, id: AgentId) -> Result<RefMut<'_, GenericAgent>> {
        todo!()
    }

    /// All agents, by ascending id.
    pub fn agents(&self) -> Result<Ref<'_, [GenericAgent]>> {
        todo!()
    }

    pub fn model_type(&self) -> Result<OperationalModelType> {
        todo!()
    }

    pub fn stage(&self, id: StageId) -> Result<Ref<'_, Stage>> {
        todo!()
    }

    /// Ids of all stages, in ascending order.
    pub fn stage_ids(&self) -> Result<Vec<StageId>> {
        todo!()
    }

    pub fn route(&self, id: RouteId) -> Result<Ref<'_, Route>> {
        todo!()
    }

    /// Ids of all routes, in ascending order.
    pub fn route_ids(&self) -> Result<Vec<RouteId>> {
        todo!()
    }

    /// Travel times to the area of stage `stage_id` over the grid of every region, by region id.
    pub fn travel_times(&self, stage_id: StageId) -> Result<BTreeMap<usize, TravelTimeGrid>> {
        todo!()
    }

    /// Travel time in seconds from `from` to the area of stage `stage_id`, see
    /// `FloorfieldRoutingEngine::travel_time`.
    pub fn travel_time(&self, stage_id: StageId, from: &Location) -> Result<f64> {
        todo!()
    }

    /// Speed fields every stage without an override is routed with, by region id.
    pub fn default_speed_fields(&self) -> Result<BTreeMap<usize, SpeedGrid>> {
        todo!()
    }

    /// Placement of the floor field grid of `region_id`, which its travel times and speed fields
    /// lie on. Fails for an unknown region.
    pub fn grid_info(&self, region_id: usize) -> Result<GridInfo> {
        todo!()
    }

    /// Replaces the default speed field of `region_id`, see
    /// `FloorfieldRoutingEngine::set_default_speed` for what `values` must hold.
    pub fn set_default_speed_field(&self, region_id: usize, values: &[f64]) -> Result<()> {
        todo!()
    }

    /// The speed fields of stage `stage_id`'s own, by region id: `None` where it is routed with the
    /// default.
    pub fn custom_speed_fields(
        &self,
        stage_id: StageId,
    ) -> Result<BTreeMap<usize, Option<SpeedGrid>>> {
        todo!()
    }

    /// Whether stage `stage_id` has a speed field of its own in `region_id`, without copying it.
    /// Fails for an unknown region.
    pub fn has_custom_speed_field(&self, stage_id: StageId, region_id: usize) -> Result<bool> {
        todo!()
    }

    /// Routes agents to the area of stage `stage_id` with `values` in `region_id` instead of the
    /// default speed field. Other stages are not affected.
    pub fn set_custom_speed_field(
        &self,
        stage_id: StageId,
        region_id: usize,
        values: &[f64],
    ) -> Result<()> {
        todo!()
    }

    /// Routes agents to the area of stage `stage_id` with the default speed field of `region_id`
    /// again.
    pub fn clear_custom_speed_field(&self, stage_id: StageId, region_id: usize) -> Result<()> {
        todo!()
    }

    /// The geometry this simulation runs on.
    pub fn geo(&self) -> Result<&Arc<Geometry>> {
        todo!()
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
