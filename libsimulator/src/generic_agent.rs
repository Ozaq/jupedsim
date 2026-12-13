// SPDX-License-Identifier: LGPL-3.0-or-later

use std::fmt::{self, Display, Formatter};

use crate::{
    geometry::Location, kernel::Vector, operational_models::OperationalModelState, route::RouteId,
    routing_target::RoutingTarget, stage::StageId,
};

crate::unique_id! {
    /// Identifies a [`GenericAgent`].
    pub struct AgentId;
}

#[derive(Clone, Debug)]
pub struct GenericAgent {
    pub id: AgentId,
    /// Unique among the agents of a simulation; empty if the agent has no name. Given when the
    /// agent is added and not to be changed afterwards: the simulation indexes its agents by name
    /// then (`Simulation::agent_named`) and never learns of another one.
    pub name: String,

    /// Whether the agent has reached its current target; until it moves on or is rerouted,
    /// reaching it again is not reported.
    pub target_reached: bool,
    /// Whether the agent leaves the simulation at the beginning of the next iteration: it reached
    /// an exit, or was marked for removal.
    pub leaving: bool,

    /// Where the agent stands. Only the geometry can say that, so only it can build one.
    pub location: Location,

    /// Unit vector along the route to the final target. Zero if the agent has reached it. This is
    /// evaluated by the "operational level".
    pub route_orientation: Vector,
    pub current_target: RoutingTarget,

    pub state: OperationalModelState,
}

impl GenericAgent {
    /// An agent with a new id, on no route and steered to where it stands.
    pub fn new(location: Location, state: impl Into<OperationalModelState>) -> Self {
        Self {
            id: AgentId::unique(),
            name: String::new(),
            target_reached: false,
            leaving: false,
            location,
            route_orientation: Vector::ZERO,
            current_target: RoutingTarget::Location(location),
            state: state.into(),
        }
    }

    /// The route the agent follows, `None` while it is steered to a location.
    pub fn route_id(&self) -> Option<RouteId> {
        match self.current_target {
            RoutingTarget::Stage { route_id, .. } => Some(route_id),
            RoutingTarget::Location(_) => None,
        }
    }

    /// The stage of its route the agent goes to, `None` while it is steered to a location.
    pub fn stage_id(&self) -> Option<StageId> {
        match self.current_target {
            RoutingTarget::Stage { stage_id, .. } => Some(stage_id),
            RoutingTarget::Location(_) => None,
        }
    }
}

/// Writes 0 for the route and the stage of an agent that has none.
impl Display for GenericAgent {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Agent[id={}, name='{}', route={}, stage={}, route_orientation={}, target={}, pos={}, \
             state={}]",
            self.id,
            self.name,
            self.route_id().map_or(0, RouteId::get),
            self.stage_id().map_or(0, StageId::get),
            self.route_orientation,
            self.current_target,
            self.location,
            self.state,
        )
    }
}
