// SPDX-License-Identifier: LGPL-3.0-or-later
use std::fmt::{self, Display, Formatter};

use simulator::{
    Result,
    agent_generations::AgentGenerations,
    agent_view::{AgentStep, AgentView},
    generic_agent::{AgentId, GenericAgent},
    geometry::Geometry,
    kernel::{Point, Vector},
    neighborhood_search::NeighborhoodSearch,
    operational_decision_system::OperationalDecisionSystem,
    operational_models::{
        CustomModelState, OperationalModel, OperationalModelState, OperationalModelType,
    },
};

use crate::geometry_fixtures::{self, SingleRoom};

struct ConstantVelocity(Vector);

impl Display for ConstantVelocity {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        self.0.fmt(f)
    }
}

/// Minimal model: advances the position by `velocity * dt` each step. Enough to exercise the
/// Location change in `OperationalDecisionSystem::run`.
struct ConstantVelocityModel;

impl OperationalModel for ConstantVelocityModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::CustomModel
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        _: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let ConstantVelocity(velocity) = current.custom()?.get()?;
        Ok(*velocity * step.dt)
    }

    fn check_model_constraint(&self, _: &GenericAgent, _: &AgentView<'_>) -> Result<()> {
        Ok(())
    }
}

fn make_agent(geometry: &Geometry, start: Point, velocity: Vector) -> GenericAgent {
    GenericAgent::new(
        geometry.get_location(start, 0).unwrap(),
        CustomModelState::new(ConstantVelocity(velocity)),
    )
}

/// A flat square [-10,10]^2.
fn flat_square() -> SingleRoom {
    geometry_fixtures::rectangle((-10., -10.), (10., 10.))
}

#[track_caller]
fn assert_near(a: f64, b: f64) {
    assert!((a - b).abs() <= 1e-9, "{a} is not near {b}");
}

#[test]
#[ignore = "needs the geometry"]
fn walking_the_step_lands_where_dead_reckoning_says() {
    let geo = flat_square().geometry;
    let mut agents = AgentGenerations::new();
    let agent = make_agent(&geo, Point::ORIGIN, Vector::new(2.0, 0.0));
    agents.current_mut().push(agent);

    let mut neighborhood_search = NeighborhoodSearch::new(2.2);
    neighborhood_search.update(agents.current());

    let system = OperationalDecisionSystem::new(Box::new(ConstantVelocityModel));
    system
        .run(0.5, &neighborhood_search, &geo, &mut agents)
        .unwrap();

    // velocity=2.0, dt=0.5 --> move x by 1.0
    let location = agents.current()[0].location;
    assert_near(location.xy().x, 1.0);
    assert_near(location.xy().y, 0.0);
    assert_near(location.z(), 0.0);
    assert_eq!(location.region(), 0);
}

#[test]
#[ignore = "needs the geometry"]
fn it_stays_on_the_sheet_over_many_steps() {
    const DT: f64 = 0.1;
    const STEPS: i32 = 20;
    let geo = flat_square().geometry;
    let start = Point::new(-5.0, -3.0);
    let velocity = Vector::new(1.0, 0.5);
    let mut agents = AgentGenerations::new();
    agents.current_mut().push(make_agent(&geo, start, velocity));

    let mut neighborhood_search = NeighborhoodSearch::new(2.2);
    let system = OperationalDecisionSystem::new(Box::new(ConstantVelocityModel));
    for _ in 0..STEPS {
        neighborhood_search.update(agents.current());
        system
            .run(DT, &neighborhood_search, &geo, &mut agents)
            .unwrap();
        let location = agents.current()[0].location;
        assert_near(location.z(), 0.0);
        assert_eq!(location.region(), 0);
    }
    // After `STEPS` steps the agent advanced by velocity * DT * STEPS.
    let end = agents.current()[0].location.xy();
    assert_near(end.x, start.x + velocity.x * DT * f64::from(STEPS));
    assert_near(end.y, start.y + velocity.y * DT * f64::from(STEPS));
}

/// Agents on a flat square, and where they should be.
struct Crowd {
    room: SingleRoom,
    agents: AgentGenerations,
    neighborhood_search: NeighborhoodSearch,
    system: OperationalDecisionSystem,
    expected: Vec<(AgentId, String, Point, Vector)>,
}

impl Crowd {
    fn add(&mut self, x: f64, velocity: Vector) {
        let start = Point::new(x, 0.0);
        let mut agent = make_agent(&self.room.geometry, start, velocity);
        agent.name = format!("agent number {x}");
        self.expected
            .push((agent.id, agent.name.clone(), start, velocity));
        self.agents.current_mut().push(agent);
    }

    fn step_and_check(&mut self) {
        const DT: f64 = 0.5;
        self.neighborhood_search.update(self.agents.current());
        self.system
            .run(
                DT,
                &self.neighborhood_search,
                &self.room.geometry,
                &mut self.agents,
            )
            .unwrap();
        let agents = self.agents.current();
        assert_eq!(agents.len(), self.expected.len());
        for (agent, (id, name, xy, velocity)) in agents.iter().zip(&mut self.expected) {
            *xy = *xy + *velocity * DT;
            assert_eq!(agent.id, *id);
            assert_eq!(agent.name, *name);
            assert_near(agent.location.xy().x, xy.x);
            assert_near(agent.location.xy().y, xy.y);
            let state: &ConstantVelocity = agent.state.custom().unwrap().get().unwrap();
            assert_eq!(state.0, *velocity);
        }
    }
}

/// Also when agents came or left since the step before.
#[test]
#[ignore = "needs the geometry"]
fn every_step_starts_from_the_agents_it_is_given() {
    let mut crowd = Crowd {
        room: flat_square(),
        agents: AgentGenerations::new(),
        neighborhood_search: NeighborhoodSearch::new(2.2),
        system: OperationalDecisionSystem::new(Box::new(ConstantVelocityModel)),
        expected: Vec::new(),
    };

    crowd.add(-3.0, Vector::new(0.1, 0.0));
    crowd.add(-2.0, Vector::new(0.0, 0.1));
    crowd.add(-1.0, Vector::new(-0.1, 0.0));
    crowd.step_and_check();
    crowd.step_and_check();

    // More agents than the buffer holds.
    crowd.add(1.0, Vector::new(0.0, -0.1));
    crowd.add(2.0, Vector::new(0.1, 0.1));
    crowd.step_and_check();
    crowd.step_and_check();

    // Fewer agents than the buffer holds, and none at the index it had before.
    crowd.agents.current_mut().drain(..3);
    crowd.expected.drain(..3);
    crowd.step_and_check();
    crowd.step_and_check();
}
