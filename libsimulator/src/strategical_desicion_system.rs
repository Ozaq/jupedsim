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
    stage::StageId,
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
        let target = match agent.current_target {
            RoutingTarget::Location(target) => {
                let from = previous.location(agent.id).unwrap_or(agent.location);
                if !came_close_to_target(&from, &agent.location, &target) {
                    continue;
                }
                ReachedTarget::Location(target)
            }
            RoutingTarget::Stage { stage_id, .. } => {
                let stage = stage_manager.stage(stage_id)?;
                if !stage.is_reached_by(engine, agent)? {
                    continue;
                }
                if stage.is_exit() {
                    agent.leaving = true;
                    leaving.push(RemovalRecord {
                        agent_id: agent.id,
                        exit: Some(stage_id),
                        time,
                    });
                }
                ReachedTarget::Stage(stage_id)
            }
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
        if !agent.target_reached || agent.leaving {
            continue;
        }
        let RoutingTarget::Stage {
            route_id, stage_id, ..
        } = agent.current_target
        else {
            continue;
        };
        let route = routes
            .get_mut(&route_id)
            .ok_or_else(|| Error::NotFound(format!("Unknown route id {route_id}.")))?;
        if let Some(next) = route.next_stage(stage_id, stage_manager)? {
            follow(agent, route_id, next, stage_manager)?;
        }
    }
    Ok(())
}

/// Lets `agent` follow `route_id` from `stage_id` on.
pub fn follow(
    agent: &mut GenericAgent,
    route_id: RouteId,
    stage_id: StageId,
    stage_manager: &mut StageManager,
) -> Result<()> {
    let destination = stage_manager.stage(stage_id)?.destination;
    match agent.stage_id() {
        Some(previous) => stage_manager.migrate_agent(previous, stage_id)?,
        None => stage_manager.handle_new_agent(stage_id)?,
    }
    agent.current_target = RoutingTarget::Stage {
        route_id,
        stage_id,
        destination,
    };
    agent.target_reached = false;
    Ok(())
}
