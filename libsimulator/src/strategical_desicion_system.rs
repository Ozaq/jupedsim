// SPDX-License-Identifier: LGPL-3.0-or-later
//! Where agents go next.

use std::collections::HashMap;

use crate::{
    agent_generations::PreviousGeneration,
    error::{Error, Result},
    floorfield_routing_engine::FloorfieldRoutingEngine,
    generic_agent::GenericAgent,
    records::{ReachedTarget, RemovalRecord, TargetReachedRecord},
    route::{Route, RouteId},
    routing_target::{RoutingTarget, came_close_to_target},
    stage_manager::StageManager,
};

/// Records in `reached` the agents in `agents` that reached their target, a stage of their route or
/// the location they are steered to. Reaching it again is not recorded until the agent moves on or
/// is rerouted. An agent reaching an exit leaves: it is recorded in `leaving`, to be removed at the
/// beginning of the next iteration.
pub fn record_reached(
    agents: &mut [GenericAgent],
    previous: PreviousGeneration<'_>,
    engine: &mut FloorfieldRoutingEngine,
    stage_manager: &StageManager,
    time: f64,
    reached: &mut Vec<TargetReachedRecord>,
    leaving: &mut Vec<RemovalRecord>,
) -> Result<()> {
    for agent in agents {
        if agent.target_reached {
            continue;
        }
        let target = if agent.route_id == RouteId::INVALID {
            let RoutingTarget::Location(target) = agent.current_target else {
                return Err(Error::Internal(format!(
                    "Agent {} has neither a route nor a location to go to.",
                    agent.id
                )));
            };
            let from = previous.location(agent.id).unwrap_or(agent.location);
            if !came_close_to_target(&from, &agent.location, &target) {
                continue;
            }
            ReachedTarget::Location(target)
        } else {
            let stage = stage_manager.stage(agent.stage_id)?;
            if !stage.is_reached_by(engine, agent)? {
                continue;
            }
            if stage.is_exit() {
                agent.leaving = true;
                leaving.push(RemovalRecord {
                    agent_id: agent.id,
                    exit: Some(stage.id),
                    time,
                });
            }
            ReachedTarget::Stage(stage.id)
        };
        agent.target_reached = true;
        reached.push(TargetReachedRecord {
            agent_id: agent.id,
            target,
            time,
            location: agent.location,
        });
    }
    Ok(())
}

/// Moves the agents that reached a stage of their route on to the next one. An agent stays at the
/// last stage of its route.
pub fn run(
    routes: &mut HashMap<RouteId, Route>,
    agents: &mut [GenericAgent],
    stage_manager: &mut StageManager,
) -> Result<()> {
    for agent in agents {
        if !agent.target_reached || agent.leaving || agent.route_id == RouteId::INVALID {
            continue;
        }
        let route = routes
            .get_mut(&agent.route_id)
            .ok_or_else(|| Error::NotFound(format!("Unknown route id {}.", agent.route_id)))?;
        let Some(next) = route.next_stage(agent.stage_id, stage_manager)? else {
            continue;
        };
        stage_manager.migrate_agent(agent.stage_id, next)?;
        agent.stage_id = next;
        agent.current_target = RoutingTarget::Destination(stage_manager.stage(next)?.destination);
        agent.target_reached = false;
    }
    Ok(())
}
