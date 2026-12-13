// SPDX-License-Identifier: LGPL-3.0-or-later

use atomic_refcell::AtomicRef;

use crate::{
    agent_generations::AgentGenerations,
    error::Result,
    generic_agent::GenericAgent,
    geometry::{Geometry, Location, Walk},
    kernel::{Point, Vector},
    line_segment::LineSegment,
    neighborhood_search::NeighborhoodSearch,
};

/// The geometry and the agents on it, as the models ask for them.
#[derive(Clone, Copy, Debug)]
pub struct EnvironmentQuery<'a> {
    geometry: &'a Geometry,
    neighborhood_search: &'a NeighborhoodSearch,
    agents: &'a [GenericAgent],
}

impl<'a> EnvironmentQuery<'a> {
    /// `neighborhood_search` has to be built from `agents`.
    pub fn new(
        geometry: &'a Geometry,
        neighborhood_search: &'a NeighborhoodSearch,
        agents: &'a [GenericAgent],
    ) -> Self {
        Self {
            geometry,
            neighborhood_search,
            agents,
        }
    }

    /// All agents within `radius` of `from`.
    /// Note: No z filtering is applied.
    pub fn agents_in_range(&self, from: Point, radius: f64) -> Vec<&'a GenericAgent> {
        self.neighborhood_search.in_range(self.agents, from, radius)
    }

    /// Calls `visit` with the agents of [`Self::agents_in_range`], in the same order, until it
    /// fails.
    pub fn try_for_each_agent_in_range(
        &self,
        from: Point,
        radius: f64,
        visit: impl FnMut(&'a GenericAgent) -> Result<()>,
    ) -> Result<()> {
        self.neighborhood_search
            .try_for_each_in_range(self.agents, from, radius, visit)
    }

    /// Whether the straight horizontal step `direction` from `who` is free of geometry.
    pub fn no_geometry_along(&self, who: &Location, direction: Vector) -> Result<bool> {
        self.geometry.no_geometry_along(who, direction)
    }

    /// Whether `who` can see `other`.
    pub fn no_geometry_between(&self, who: &Location, other: &Location) -> Result<bool> {
        self.geometry.no_geometry_between(who, other)
    }

    /// True if no wall or seam lies within `distance` of `who`. May answer false although there is
    /// none: it relies on a coarse lower bound.
    pub fn no_geometry_in_range(&self, who: &Location, distance: f64) -> Result<bool> {
        Ok(self.geometry.clearance(who)? > distance)
    }

    pub fn line_segments_in_range(
        &self,
        who: &Location,
        distance: f64,
    ) -> Result<Vec<LineSegment>> {
        self.geometry.line_segments_in_range(who, distance)
    }

    pub fn walk_on_surface(&self, who: &Location, direction: Vector) -> Result<Walk> {
        who.walk_on_surface(self.geometry, direction)
    }

    pub fn wall_along(&self, who: &Location, direction: Vector) -> Result<Option<LineSegment>> {
        who.wall_along(self.geometry, direction)
    }
}

/// The surroundings of the agents, see
/// [`Simulation::environment`](crate::simulation::Simulation::environment). Has to be dropped before the next
/// call that changes the simulation.
pub struct Environment<'a> {
    geometry: &'a Geometry,
    neighborhood_search: AtomicRef<'a, NeighborhoodSearch>,
    agents: AtomicRef<'a, AgentGenerations>,
}

impl<'a> Environment<'a> {
    pub(crate) fn new(
        geometry: &'a Geometry,
        neighborhood_search: AtomicRef<'a, NeighborhoodSearch>,
        agents: AtomicRef<'a, AgentGenerations>,
    ) -> Self {
        Self {
            geometry,
            neighborhood_search,
            agents,
        }
    }

    pub fn query(&self) -> EnvironmentQuery<'_> {
        EnvironmentQuery::new(
            self.geometry,
            &self.neighborhood_search,
            self.agents.current(),
        )
    }
}
