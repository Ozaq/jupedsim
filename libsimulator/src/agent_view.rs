// SPDX-License-Identifier: LGPL-3.0-or-later
//! What the operational models get to see.

use std::ops::{Deref, DerefMut};

use crate::{
    environment_query::EnvironmentQuery,
    error::Result,
    generic_agent::GenericAgent,
    geometric_functions,
    geometry::{INTERACTION_HEIGHT, Location, Walk},
    kernel::{Point, Vector, at_offset, distance},
    line_segment::LineSegment,
    operational_models::OperationalModelState,
};

/// The state a neighbor is seen with.
///
/// Like a `Cow`, but as small as a reference: models collect many neighbors in every step.
#[derive(Clone, Debug)]
pub enum NeighborState<'a> {
    /// The state of the neighbor itself.
    Stored(&'a OperationalModelState),
    /// What a [`NeighborStateMapper`] made of it.
    Mapped(Box<OperationalModelState>),
}

impl Deref for NeighborState<'_> {
    type Target = OperationalModelState;

    fn deref(&self) -> &Self::Target {
        match self {
            Self::Stored(state) => state,
            Self::Mapped(state) => state,
        }
    }
}

/// A neighbouring agent as seen from the agent that asked for it.
#[derive(Clone, Debug)]
pub struct NeighborView<'a> {
    pub relative_position: Vector,
    pub state: NeighborState<'a>,
    /// Only [`AgentView`] has access to it: agents do not know absolute positions.
    location: &'a Location,
}

impl<'a> NeighborView<'a> {
    /// Where the neighbor stands. Not for models, but for those who implement views of their own.
    pub fn location(&self) -> &'a Location {
        self.location
    }
}

/// A wall segment as seen from the agent that asked for it. It carries what agents typically
/// use/compute to avoid repetitions plus harmonizes computation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WallView {
    /// The segment itself, relative to the agent.
    pub segment: LineSegment,
    /// The point on the segment closest to the agent.
    pub closest_point: Point,
    /// Distance to that point.
    pub distance: f64,
    /// Unit vector pointing from the wall towards the agent, i.e. the direction a repulsion acts
    /// in. Zero for an agent standing exactly on the wall, where no direction exists.
    pub normal: Vector,
}

impl WallView {
    /// `segment` as seen from `origin`.
    fn new(origin: Point, segment: LineSegment) -> Self {
        let segment = LineSegment::new(
            at_offset(segment.p1 - origin),
            at_offset(segment.p2 - origin),
        );
        let closest_point = segment.shortest_point(Point::ORIGIN);
        Self {
            segment,
            closest_point,
            distance: distance(closest_point, Point::ORIGIN),
            normal: (Point::ORIGIN - closest_point).normalized(),
        }
    }

    /// Whether the wall blocks `line_of_sight`, which is relative to the agent as well.
    pub fn intersects(&self, line_of_sight: LineSegment) -> bool {
        geometric_functions::intersects(line_of_sight, self.segment)
    }
}

/// The walls [`AgentView::walls_ahead`] found, three at most. They are kept inline, as models ask
/// for them in every step of every agent.
#[derive(Clone, Copy, Debug, Default)]
pub struct WallsAhead {
    walls: [WallView; 3],
    count: usize,
}

impl WallsAhead {
    fn push(&mut self, wall: WallView) {
        self.walls[self.count] = wall;
        self.count += 1;
    }
}

impl Deref for WallsAhead {
    type Target = [WallView];

    fn deref(&self) -> &Self::Target {
        &self.walls[..self.count]
    }
}

impl DerefMut for WallsAhead {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.walls[..self.count]
    }
}

impl IntoIterator for WallsAhead {
    type Item = WallView;
    type IntoIter = std::iter::Take<std::array::IntoIter<WallView, 3>>;

    fn into_iter(self) -> Self::IntoIter {
        self.walls.into_iter().take(self.count)
    }
}

/// Substitutes the model state neighbors are seen with.
///
/// A model that delegates a step to another model hands over a view of the world, but the delegate
/// expects neighbors to carry its own state type. An implementation maps each neighbor's stored
/// state to one the delegate understands.
pub trait NeighborStateMapper {
    fn map_to_current_state(&self, state: &OperationalModelState) -> Result<OperationalModelState>;
}

/// What an agent perceives of its surroundings, expressed relative to where it stands. Agents do
/// not know absolute positions as they do not need to.
#[derive(Clone, Copy)]
pub struct AgentView<'a> {
    world: EnvironmentQuery<'a>,
    agent: &'a GenericAgent,
    /// `None` in the common case, where neighbors are seen with their own state.
    neighbor_state_mapper: Option<&'a dyn NeighborStateMapper>,
}

impl<'a> AgentView<'a> {
    pub fn new(world: EnvironmentQuery<'a>, agent: &'a GenericAgent) -> Self {
        Self {
            world,
            agent,
            neighbor_state_mapper: None,
        }
    }

    /// The agent this is the view of. Not for models, but for those who implement views of their
    /// own.
    pub fn agent(&self) -> &'a GenericAgent {
        self.agent
    }

    /// All agents within `radius`, excluding this agent.
    pub fn other_agents_in_range(&self, radius: f64) -> Result<Vec<NeighborView<'a>>> {
        self.other_agents_in_range_if(radius, |_| Ok(true))
    }

    /// The agents within `radius` that `filter` accepts, excluding this agent.
    pub fn other_agents_in_range_if(
        &self,
        radius: f64,
        mut filter: impl FnMut(&NeighborView<'a>) -> Result<bool>,
    ) -> Result<Vec<NeighborView<'a>>> {
        let here = self.agent.location;
        // Growing step by step from empty took a sixth of the time of a model in a dense crowd.
        let mut neighbors = Vec::with_capacity(64);
        // The grid searches by (x, y). Only filters out the asking agent itself plus applies a
        // quick z-filter - whether agents are "too far" away in z.
        self.world
            .try_for_each_agent_in_range(here.xy(), radius, |candidate| {
                if candidate.id == self.agent.id
                    || (candidate.location.z() - here.z()).abs() > INTERACTION_HEIGHT
                {
                    return Ok(());
                }
                let neighbor = NeighborView {
                    relative_position: candidate.location.xy() - here.xy(),
                    state: match self.neighbor_state_mapper {
                        Some(mapper) => NeighborState::Mapped(Box::new(
                            mapper.map_to_current_state(&candidate.state)?,
                        )),
                        None => NeighborState::Stored(&candidate.state),
                    },
                    location: &candidate.location,
                };
                if filter(&neighbor)? {
                    neighbors.push(neighbor);
                }
                Ok(())
            })?;
        Ok(neighbors)
    }

    /// Whether neighbors are seen through a substituted state rather than their own.
    pub fn has_neighbor_mapping(&self) -> bool {
        self.neighbor_state_mapper.is_some()
    }

    /// Whether the straight line to a point at `relative_position` is free of geometry.
    pub fn no_geometry_along(&self, relative_position: Vector) -> Result<bool> {
        self.world
            .no_geometry_along(&self.agent.location, relative_position)
    }

    /// Whether `neighbor` can be seen from here. In practice whether the direct path to the
    /// neighbor can be walked on the surface.
    pub fn no_geometry_between(&self, neighbor: &NeighborView<'_>) -> Result<bool> {
        self.can_see(neighbor.location)
    }

    /// The same for the place of a neighbor, see [`NeighborView::location`].
    pub fn can_see(&self, place: &Location) -> Result<bool> {
        self.world.no_geometry_between(&self.agent.location, place)
    }

    /// Wall segments within `distance` of the agent, relative to it. They are turned into
    /// [`WallView`]s one at a time, as they are asked for.
    pub fn walls_in_range(&self, distance: f64) -> Result<impl Iterator<Item = WallView> + use<>> {
        let origin = self.agent.location.xy();
        let segments = self
            .world
            .line_segments_in_range(&self.agent.location, distance)?;
        Ok(segments
            .into_iter()
            .map(move |segment| WallView::new(origin, segment)))
    }

    /// Approximation of the walls ahead of and beside the agent: Check for walls in moving
    /// direction along the center and the "shoulders" ("half-width from the center"). Check
    /// whether shoulders are "blocked" (hit a wall). The length of `direction` is how far ahead to
    /// look. As those checks have holes in their sight, this can miss nearby walls but is a lot
    /// faster than [`Self::walls_in_range`].
    ///
    /// Gives one wall at most per line: the centre line and the two shoulder lines.
    pub fn walls_ahead(&self, direction: Vector, half_width: f64) -> Result<WallsAhead> {
        let here = &self.agent.location;
        let side = direction.normalized().rotate90_deg() * half_width;
        // As the radius check is symmetric, this covers both shoulder lines.
        if self
            .world
            .no_geometry_in_range(here, (side + direction).norm())?
        {
            return Ok(WallsAhead::default());
        }
        let mut walls = WallsAhead::default();
        let mut add = |wall: LineSegment| {
            let view = WallView::new(here.xy(), wall);
            let reversed = LineSegment::new(view.segment.p2, view.segment.p1);
            if !walls
                .iter()
                .any(|w| w.segment == view.segment || w.segment == reversed)
            {
                walls.push(view);
            }
        };
        if let Some(wall) = self.world.wall_along(here, direction)? {
            add(wall);
        }
        for offset in [side, -side] {
            match self.world.walk_on_surface(here, offset)? {
                // A wall beside the agent; the offset line would start behind it.
                Walk::Blocked(wall) => add(wall),
                Walk::Arrived(shoulder) => {
                    if let Some(wall) = self.world.wall_along(&shoulder, direction)? {
                        add(wall);
                    }
                }
            }
        }
        Ok(walls)
    }

    /// The same view, but with neighbors seen through `states`.
    pub fn with_neighbor_state_mapping<'b>(
        &self,
        states: &'b dyn NeighborStateMapper,
    ) -> AgentView<'b>
    where
        'a: 'b,
    {
        AgentView {
            neighbor_state_mapper: Some(states),
            ..*self
        }
    }
}

/// An [`AgentView`], which it dereferences to, plus what only holds for one step.
#[derive(Clone, Copy)]
pub struct AgentStep<'a> {
    view: AgentView<'a>,
    /// Duration of the step in seconds.
    pub dt: f64,
}

impl<'a> AgentStep<'a> {
    pub fn new(world: EnvironmentQuery<'a>, agent: &'a GenericAgent, dt: f64) -> Self {
        Self {
            view: AgentView::new(world, agent),
            dt,
        }
    }

    /// Unit vector along the route to the final target. Zero when the agent has already reached
    /// it.
    pub fn route_orientation(&self) -> Vector {
        self.view.agent.route_orientation
    }

    /// The same step, but with neighbors seen through `states`.
    pub fn with_neighbor_state_mapping<'b>(
        &self,
        states: &'b dyn NeighborStateMapper,
    ) -> AgentStep<'b>
    where
        'a: 'b,
    {
        AgentStep {
            view: self.view.with_neighbor_state_mapping(states),
            dt: self.dt,
        }
    }
}

impl<'a> Deref for AgentStep<'a> {
    type Target = AgentView<'a>;

    fn deref(&self) -> &Self::Target {
        &self.view
    }
}
