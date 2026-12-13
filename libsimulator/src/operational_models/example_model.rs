// SPDX-License-Identifier: LGPL-3.0-or-later
//! A small but complete operational model, to start a new one from. "How to add an operational
//! model" in CONTRIBUTING.md explains what to do with it.
//!
//! It is only there for the tests. That is what `#[cfg(test)]` says wherever this model is mentioned;
//! a real model goes without.

use crate::{
    agent_view::{AgentStep, AgentView, NeighborView, WallView},
    error::Result,
    kernel::Vector,
    operational_models::{Model, model_state, validate_constraint, validate_no_contact},
};

/// How far an agent looks for neighbors and walls [m].
const SEARCH_RADIUS: f64 = 3.0;

// What the model knows about each agent: its parameters, and what it has to remember from one step
// to the next. One line per field: type, default value and how the field is called in messages.
model_state! {
    pub struct ExampleModelState, printed as "ExampleModel" {
        /// Unit vector the agent faces.
        orientation: Vector = Vector::ZERO, printed as "orientation";
        /// Speed the agent wants to walk with [m/s].
        desired_speed: f64 = 1.2, printed as "desiredSpeed";
        /// [m]
        radius: f64 = 0.2, printed as "radius";
    }
}

/// Agents follow their route, and neighbors and walls push them aside.
///
/// The fields are the parameters that all agents share.
#[derive(Clone, Debug)]
pub struct ExampleModel {
    /// How strong the push is at contact. The route pulls with 1.
    strength: f64,
    /// Over what distance the push decays [m].
    range: f64,
}

impl ExampleModel {
    pub fn new(strength: f64, range: f64) -> Self {
        Self { strength, range }
    }

    /// How strongly something pushes that is `gap` meters away from the body of the agent.
    fn push(&self, gap: f64) -> f64 {
        self.strength * (-gap / self.range).exp()
    }

    fn push_of_neighbor(
        &self,
        state: &ExampleModelState,
        neighbor: &NeighborView<'_, ExampleModelState>,
    ) -> Vector {
        let (distance, direction) = neighbor.relative_position.norm_and_normalized();
        let gap = distance - state.radius - neighbor.state.radius;
        -direction * self.push(gap)
    }

    fn push_of_wall(&self, state: &ExampleModelState, wall: &WallView) -> Vector {
        wall.normal * self.push(wall.distance - state.radius)
    }
}

impl Model for ExampleModel {
    type State = ExampleModelState;

    // Computes one step of one agent: writes what changes of its state to `next` and returns how far
    // it wants to move.
    fn compute_next_state(
        &self,
        current: &ExampleModelState,
        next: &mut ExampleModelState,
        step: &AgentStep<'_, ExampleModelState>,
    ) -> Result<Vector> {
        let mut direction = step.route_orientation();

        // Only those that are not behind a wall.
        let neighbors =
            step.other_agents_in_range_if(SEARCH_RADIUS, |n| step.no_geometry_between(n))?;
        for neighbor in &neighbors {
            direction += self.push_of_neighbor(current, neighbor);
        }

        let ahead = step.route_orientation() * SEARCH_RADIUS;
        for wall in step.walls_ahead(ahead, 2.0 * current.radius)? {
            direction += self.push_of_wall(current, &wall);
        }

        let direction = direction.normalized();
        next.orientation = direction;
        Ok(direction * current.desired_speed * step.dt)
    }

    // Called before an agent is added. An error rejects the agent, and the user gets to see the text.
    fn check_model_constraint(
        &self,
        state: &ExampleModelState,
        view: &AgentView<'_, ExampleModelState>,
    ) -> Result<()> {
        // In [0, 10], and in (0, 2].
        validate_constraint(state.desired_speed, 0.0, 10.0, "desiredSpeed", false)?;
        validate_constraint(state.radius, 0.0, 2.0, "radius", true)?;
        validate_no_contact(view, state.radius, |neighbor| neighbor.radius)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        agent_generations::AgentGenerations,
        generic_agent::GenericAgent,
        geometry::{Geometry, GeometryBuilder},
        kernel::Point,
        neighborhood_search::NeighborhoodSearch,
        operational_decision_system::OperationalDecisionSystem,
        polygon::PolyWithHoles,
    };

    /// Agents that walk to the right in a corridor, 10 m long and 2 m wide.
    struct Corridor {
        geometry: Arc<Geometry>,
        model: OperationalDecisionSystem,
        agents: AgentGenerations,
        neighborhood_search: NeighborhoodSearch,
    }

    impl Corridor {
        fn new() -> Self {
            let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 2.0), (0.0, 2.0)];
            let outline = PolyWithHoles {
                outer: corners.map(|(x, y)| Point::new(x, y)).to_vec(),
                holes: vec![],
            };
            let mut builder = GeometryBuilder::new();
            builder.add_region(&outline, 0.0, "corridor").unwrap();
            Self {
                geometry: builder.build().unwrap(),
                model: OperationalDecisionSystem::new(Box::new(ExampleModel::new(5.0, 0.1))),
                agents: AgentGenerations::new(),
                neighborhood_search: NeighborhoodSearch::new(2.2),
            }
        }

        fn add_agent(&mut self, x: f64, y: f64, state: ExampleModelState) -> Result<()> {
            let location = self
                .geometry
                .get_location_near_z(Point::new(x, y), 0.0, 0.1)?;
            let mut agent = GenericAgent::new(location.expect("in the corridor"), state);
            agent.route_orientation = Vector::new(1.0, 0.0);
            self.model.validate_agent(
                &agent,
                &self.neighborhood_search,
                &self.geometry,
                self.agents.current(),
            )?;
            self.agents.current_mut().push(agent);
            self.neighborhood_search.update(self.agents.current());
            Ok(())
        }

        fn step(&mut self) -> Result<()> {
            let search = &self.neighborhood_search;
            self.model
                .run(0.05, search, &self.geometry, &mut self.agents)?;
            self.neighborhood_search.update(self.agents.current());
            Ok(())
        }

        fn position(&self, agent: usize) -> Point {
            self.agents.current()[agent].location.xy()
        }
    }

    fn with_speed(desired_speed: f64) -> ExampleModelState {
        ExampleModelState {
            desired_speed,
            ..Default::default()
        }
    }

    #[test]
    fn a_fast_agent_walks_around_a_slow_one() {
        let mut corridor = Corridor::new();
        corridor.add_agent(1.0, 1.1, with_speed(1.2)).unwrap();
        corridor.add_agent(2.0, 1.0, with_speed(0.3)).unwrap();
        for _ in 0..100 {
            corridor.step().unwrap();
            let distance = (corridor.position(0) - corridor.position(1)).norm();
            assert!(distance > 0.4, "the agents overlap");
        }
        assert!(corridor.position(0).x > corridor.position(1).x + 1.0);
    }

    #[test]
    fn a_speed_out_of_range_is_rejected() {
        let error = Corridor::new().add_agent(1.0, 1.0, with_speed(-1.0));
        assert_eq!(
            error.unwrap_err().to_string(),
            "Model constraint violation: desiredSpeed -1 not in allowed range, desiredSpeed needs \
             to be in [0,10]"
        );
    }

    #[test]
    fn the_state_is_printed() {
        assert_eq!(
            ExampleModelState::default().to_string(),
            "ExampleModel[orientation=(0, 0), desiredSpeed=1.2, radius=0.2]"
        );
    }
}
