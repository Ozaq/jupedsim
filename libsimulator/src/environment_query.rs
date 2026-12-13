// SPDX-License-Identifier: LGPL-3.0-or-later

use atomic_refcell::AtomicRef;

use crate::{
    agent_generations::AgentGenerations,
    error::Result,
    generic_agent::GenericAgent,
    geometry::{Geometry, Location, Sight, Walk},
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

    /// See [`Geometry::clearance`].
    pub fn clearance(&self, who: &Location) -> Result<f64> {
        self.geometry.clearance(who)
    }

    /// What can be seen from `who`, where the clearance is `clearance`.
    pub fn sight_from(&self, who: &'a Location, clearance: f64) -> Sight<'a> {
        Sight {
            geometry: self.geometry,
            from: who,
            clearance,
        }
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
