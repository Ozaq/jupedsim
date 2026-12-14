// SPDX-License-Identifier: LGPL-3.0-or-later

use std::sync::Mutex;

use crate::{
    error::Result,
    floorfield_routing_engine::{DestinationId, FloorfieldRoutingEngine},
    generic_agent::GenericAgent,
    kernel::Vector,
    routing_engine::RoutingEngine,
    routing_target::RoutingTarget,
    workers::{Workers, lock},
};

/// Finds out for each agent where its route leads from here.
pub fn run(
    routing_engine: &mut RoutingEngine,
    agents: &mut [GenericAgent],
    workers: &Workers,
) -> Result<()> {
    if workers.count() == 0 {
        for agent in agents {
            agent.route_orientation =
                routing_engine.get_orientation(&agent.location, &agent.current_target)?;
        }
        return Ok(());
    }
    let known = look_up_together(&routing_engine.floorfield, agents, workers)?;
    for (agent, orientation) in agents.iter_mut().zip(known) {
        agent.route_orientation = match orientation {
            Some(orientation) => orientation,
            None => routing_engine.get_orientation(&agent.location, &agent.current_target)?,
        };
    }
    Ok(())
}

/// The orientations of the agents that follow a floor field, found with the help of `workers`. `None`
/// for the others, and for those whose orientation cannot be found: asking for it again tells why.
fn look_up_together(
    floorfield: &FloorfieldRoutingEngine,
    agents: &[GenericAgent],
    workers: &Workers,
) -> Result<Vec<Option<Vector>>> {
    solve_together(floorfield, agents, workers)?;
    let mut orientations = vec![None; agents.len()];
    workers.try_for_each("Route Agents", &mut orientations, |index, orientation| {
        let agent = &agents[index];
        if let RoutingTarget::Stage { destination, .. } = agent.current_target {
            *orientation = floorfield
                .get_orientation(&agent.location, destination)
                .ok();
        }
        Ok(())
    })?;
    Ok(orientations)
}

/// Solves the floor fields that `agents` need and that are not solved yet, each on one thread.
fn solve_together(
    floorfield: &FloorfieldRoutingEngine,
    agents: &[GenericAgent],
    workers: &Workers,
) -> Result<()> {
    let mut unsolved: Vec<DestinationId> = Vec::new();
    for agent in agents {
        if let RoutingTarget::Stage { destination, .. } = agent.current_target
            && !floorfield.is_solved(destination)
            && !unsolved.contains(&destination)
        {
            unsolved.push(destination);
        }
    }
    let helpers = unsolved.len().saturating_sub(1);
    let unsolved = Mutex::new(unsolved.into_iter());
    workers.work_together(helpers, || {
        loop {
            // Not `while let`, which would keep the lock while solving.
            let Some(destination) = lock(&unsolved).next() else {
                break;
            };
            // An error is found again by the first agent that needs this one.
            let _ = floorfield.solve(destination);
        }
    })
}
