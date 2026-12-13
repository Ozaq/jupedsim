// SPDX-License-Identifier: LGPL-3.0-or-later

use std::collections::HashMap;

use crate::{
    error::Result,
    generic_agent::{AgentId, GenericAgent},
    stage::StageId,
    stage_manager::StageManager,
};

/// Removes the agents that leave the simulation, see [`GenericAgent::leaving`], and with each of
/// them what else knows of it: its stage in `stage_manager` no longer counts it, and its name in
/// `agent_ids_by_name` is free again. Fails only for an agent whose stage does not exist, and then
/// removes nobody.
pub fn run(
    agents: &mut Vec<GenericAgent>,
    stage_manager: &mut StageManager,
    agent_ids_by_name: &mut HashMap<String, AgentId>,
) -> Result<()> {
    for agent in agents.iter().filter(|agent| agent.leaving) {
        if agent.stage_id != StageId::INVALID {
            stage_manager.handle_remove_agent(agent.stage_id)?;
        }
        if !agent.name.is_empty() {
            // The name is still the one the agent was added with, see `GenericAgent::name`.
            let id = agent_ids_by_name.remove(&agent.name);
            debug_assert_eq!(id, Some(agent.id));
        }
    }
    agents.retain(|agent| !agent.leaving);
    Ok(())
}
