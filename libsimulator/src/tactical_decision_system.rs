// SPDX-License-Identifier: LGPL-3.0-or-later

use crate::{error::Result, generic_agent::GenericAgent, routing_engine::RoutingEngine};

/// Finds out for each agent where its route leads from here.
pub fn run(routing_engine: &mut RoutingEngine, agents: &mut [GenericAgent]) -> Result<()> {
    for agent in agents {
        agent.route_orientation =
            routing_engine.get_orientation(&agent.location, &agent.current_target)?;
    }
    Ok(())
}
