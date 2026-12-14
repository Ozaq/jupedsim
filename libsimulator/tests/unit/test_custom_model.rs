// SPDX-License-Identifier: LGPL-3.0-or-later
use std::{
    fmt::{self, Display, Formatter},
    sync::Arc,
};

use simulator::{
    Error, Result,
    agent_generations::AgentGenerations,
    agent_view::{AgentStep, AgentView},
    generic_agent::GenericAgent,
    geometry::RegionId,
    kernel::{Point, Vector},
    neighborhood_search::NeighborhoodSearch,
    operational_decision_system::OperationalDecisionSystem,
    operational_models::{
        AgentState, AnticipationVelocityModelState, CollisionFreeSpeedModelState,
        CollisionFreeSpeedModelTordeux2016State, CustomModelState,
        GeneralizedCentrifugalForceModelState, ModelState, MotivationCollisionFreeSpeedModelState,
        OperationalModel, OperationalModelState, OperationalModelType, SocialForceModelState,
        WarpDriverModelState,
    },
};

use crate::{
    geometry_fixtures::{self, SingleRoom},
    simulation_fixtures::{at, fails_with, route_to, simulation_on},
};

struct MinimalState {
    velocity: Vector,
    applications: i32,
}

impl Display for MinimalState {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        write!(f, "MinimalState({})", self.applications)
    }
}

struct MinimalCustomModel;

impl OperationalModel for MinimalCustomModel {
    fn model_type(&self) -> OperationalModelType {
        OperationalModelType::CustomModel
    }

    fn compute_next_state(
        &self,
        current: &OperationalModelState,
        next: &mut OperationalModelState,
        step: &AgentStep<'_>,
    ) -> Result<Vector> {
        let state: &MinimalState = CustomModelState::of(current)?.get()?;
        CustomModelState::of_mut(next)?.set(MinimalState {
            velocity: state.velocity,
            applications: state.applications + 1,
        })?;
        Ok(state.velocity * step.dt)
    }

    fn check_model_constraint(&self, _: &GenericAgent, _: &AgentView<'_>) -> Result<()> {
        Ok(())
    }
}

/// The flat square every agent in this file stands on.
fn flat_square() -> SingleRoom {
    geometry_fixtures::rectangle((-10., -10.), (10., 10.))
}

fn make_agent(room: &SingleRoom, state: impl Into<OperationalModelState>) -> GenericAgent {
    let location = room.geometry.get_location(Point::ORIGIN, room.room_id);
    GenericAgent::new(location.unwrap(), state)
}

/// They may hold on to the simulation, see `Simulation::close`.
#[test]
fn a_closed_simulation_drops_the_states_of_its_agents() {
    struct Shared(Arc<()>);
    impl Display for Shared {
        fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
            write!(f, "{}", Arc::strong_count(&self.0))
        }
    }
    let sim = simulation_on(&flat_square().geometry, MinimalCustomModel);
    let (route, _) = route_to(&sim, (5., 5.), RegionId(0)).unwrap();
    let shared = Arc::new(());
    let state = CustomModelState::new(Shared(Arc::clone(&shared))).into();
    let here = at(&sim, (0., 0.), RegionId(0));
    sim.add_agent(&here, route, None, state, String::new())
        .unwrap();
    assert_eq!(Arc::strong_count(&shared), 2);
    sim.close().unwrap();
    assert_eq!(Arc::strong_count(&shared), 1);
}

#[test]
fn type_is_custom_model() {
    assert_eq!(
        MinimalCustomModel.model_type(),
        OperationalModelType::CustomModel
    );
}

#[test]
fn cannot_be_copied_unless_it_says_how() {
    let sim = simulation_on(&flat_square().geometry, MinimalCustomModel);
    let text = "The model 'CustomModel' cannot be copied.";
    assert_eq!(fails_with(sim.fork(), text).to_string(), text);
    sim.iterate().unwrap();
}

#[test]
fn stores_and_updates_typed_payload() {
    let mut data = CustomModelState::new(7);
    assert_eq!(*data.get::<i32>().unwrap(), 7);

    data.set(9).unwrap();
    assert_eq!(*data.get::<i32>().unwrap(), 9);
    assert!(matches!(data.get::<f64>(), Err(Error::WrongStateType)));
}

/// Not in the C++ suite, where a copy of a state is a copy of the payload.
#[test]
fn updating_a_clone_leaves_the_original_as_it_was() {
    let data = CustomModelState::new(7);
    let mut clone = data.clone();
    clone.set(9).unwrap();
    assert!(matches!(clone.set(1.5), Err(Error::WrongStateType)));
    assert_eq!(*clone.get::<i32>().unwrap(), 9);
    assert_eq!(*data.get::<i32>().unwrap(), 7);
}

#[test]
fn formats_payload() {
    let data = CustomModelState::new("custom state".to_owned());
    assert_eq!(data.to_string(), "custom state");
}

#[test]
fn formats_agent_with_custom_model_state() {
    let agent = make_agent(&flat_square(), CustomModelState::new("custom state"));
    assert!(agent.to_string().ends_with(", state=custom state]"));
}

#[test]
fn runs_through_operational_decision_system() {
    let room = flat_square();
    let mut agents = AgentGenerations::new();
    agents.current_mut().push(make_agent(
        &room,
        CustomModelState::new(MinimalState {
            velocity: Vector::new(2.0, 0.0),
            applications: 0,
        }),
    ));

    let mut neighborhood_search = NeighborhoodSearch::new(2.2);
    neighborhood_search.update(agents.current());

    let system = OperationalDecisionSystem::new(Box::new(MinimalCustomModel));
    system
        .run(0.5, &neighborhood_search, &room.geometry, &mut agents)
        .unwrap();

    let agent = &agents.current()[0];
    let state: &MinimalState = CustomModelState::of(&agent.state).unwrap().get().unwrap();
    assert_eq!(agent.location.xy(), Point::new(1.0, 0.0));
    assert_eq!(state.applications, 1);
}

#[test]
fn maps_every_agent_model_data_to_its_operational_model_type() {
    let cases: [(OperationalModelState, OperationalModelType); 8] = [
        (
            GeneralizedCentrifugalForceModelState::default().into(),
            OperationalModelType::GeneralizedCentrifugalForce,
        ),
        (
            CollisionFreeSpeedModelTordeux2016State::default().into(),
            OperationalModelType::CollisionFreeSpeedTordeux2016,
        ),
        (
            CollisionFreeSpeedModelState::default().into(),
            OperationalModelType::CollisionFreeSpeed,
        ),
        (
            MotivationCollisionFreeSpeedModelState::default().into(),
            OperationalModelType::MotivationCollisionFreeSpeed,
        ),
        (
            AnticipationVelocityModelState::default().into(),
            OperationalModelType::AnticipationVelocityModel,
        ),
        (
            SocialForceModelState::default().into(),
            OperationalModelType::SocialForce,
        ),
        (
            WarpDriverModelState::default().into(),
            OperationalModelType::WarpDriver,
        ),
        (
            CustomModelState::new(0).into(),
            OperationalModelType::CustomModel,
        ),
    ];
    for (state, model_type) in cases {
        assert_eq!(state.model_type(), model_type);
    }
}
