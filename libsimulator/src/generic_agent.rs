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

    /// Invalid, as is `stage_id`, while the agent is steered to the location in `current_target`.
    pub route_id: RouteId,
    pub stage_id: StageId,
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
            route_id: RouteId::INVALID,
            stage_id: StageId::INVALID,
            target_reached: false,
            leaving: false,
            location,
            route_orientation: Vector::ZERO,
            current_target: RoutingTarget::Location(location),
            state: state.into(),
        }
    }
}

impl Display for GenericAgent {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Agent[id={}, name='{}', route={}, stage={}, route_orientation={}, target={}, pos={}, \
             state={}]",
            self.id,
            self.name,
            self.route_id,
            self.stage_id,
            self.route_orientation,
            self.current_target,
            self.location,
            self.state,
        )
    }
}
