// SPDX-License-Identifier: LGPL-3.0-or-later
use simulator::{
    Error, Result,
    agent_generations::AgentGenerations,
    generic_agent::{AgentId, GenericAgent},
    geometry::Geometry,
    kernel::{Point, Vector},
    operational_models::CollisionFreeSpeedModelTordeux2016State,
};

use crate::geometry_fixtures::{self, SingleRoom};

fn room() -> SingleRoom {
    geometry_fixtures::rectangle((-10., -10.), (10., 10.))
}

fn add_agent(agents: &mut AgentGenerations, geometry: &Geometry, x: f64) -> AgentId {
    let agent = GenericAgent::new(
        geometry.get_location(Point::new(x, 0.0), 0).unwrap(),
        CollisionFreeSpeedModelTordeux2016State::default(),
    );
    let id = agent.id;
    agents.current_mut().push(agent);
    id
}

fn move_by_5(geometry: &Geometry) -> impl Fn(&GenericAgent, &mut GenericAgent) -> Result<()> {
    |_, next| {
        next.location
            .move_on_surface(geometry, Vector::new(5.0, 0.0))
    }
}

#[test]
#[ignore = "needs the geometry"]
fn throwing_step_leaves_the_agents_as_they_were() {
    let room = room();
    let mut agents = AgentGenerations::new();
    let first = add_agent(&mut agents, &room.geometry, 0.0);
    let second = add_agent(&mut agents, &room.geometry, 1.0);

    let advance = move_by_5(&room.geometry);
    let result = agents.step(|current, next| {
        if current.id == second {
            return Err(Error::Simulation("model error".to_owned()));
        }
        advance(current, next)
    });
    assert_eq!(result.unwrap_err().to_string(), "model error");

    let position = |id| agents.find(id).unwrap().location.xy();
    assert_eq!(position(first), Point::new(0.0, 0.0));
    assert_eq!(position(second), Point::new(1.0, 0.0));
}

/// Not in the C++ suite.
#[test]
#[ignore = "needs the geometry"]
fn a_step_keeps_the_generation_before() {
    let room = room();
    let mut agents = AgentGenerations::new();
    let moved = add_agent(&mut agents, &room.geometry, 0.0);
    agents.step(move_by_5(&room.geometry)).unwrap();
    let added = add_agent(&mut agents, &room.geometry, 1.0);

    assert!(agents.is_sorted_by_id());
    let position = agents.find(moved).unwrap().location.xy();
    assert_eq!(position, Point::new(5.0, 0.0));
    let previous = agents.previous();
    let before = previous.location(moved).unwrap().xy();
    assert_eq!(before, Point::new(0.0, 0.0));
    assert_eq!(previous.location(added), None);
    assert!(agents.find(AgentId::unique()).is_none());
}
