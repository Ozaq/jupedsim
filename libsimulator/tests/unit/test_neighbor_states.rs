// SPDX-License-Identifier: LGPL-3.0-or-later
//! Not in the C++ suite: models whose neighbors have the state of another model. Only a model written
//! in Python that delegates to a built-in one can get into this.
use simulator::{
    Error, Result,
    agent_view::{AgentStep, NeighborStateMapper},
    environment_query::EnvironmentQuery,
    generic_agent::GenericAgent,
    kernel::{Point, Vector},
    neighborhood_search::NeighborhoodSearch,
    operational_models::{
        AnticipationVelocityModel, AnticipationVelocityModelState, CollisionFreeSpeedModel,
        CollisionFreeSpeedModelState, CollisionFreeSpeedModelTordeux2016,
        CollisionFreeSpeedModelTordeux2016State, CustomModelState,
        GeneralizedCentrifugalForceModel, GeneralizedCentrifugalForceModelState,
        MotivationCollisionFreeSpeedModel, MotivationCollisionFreeSpeedModelState,
        OperationalModel, OperationalModelState, SocialForceModel, SocialForceModelState,
        WarpDriverModel, WarpDriverModelState, WarpDriverParameters,
    },
};

use crate::geometry_fixtures::{SingleRoom, rectangle_with_hole};

/// A room with a thin wall at x = 1.
fn room() -> SingleRoom {
    rectangle_with_hole((-10., -10.), (10., 10.), (0.9, -5.), (1.1, 5.))
}

/// One step of `model` for an agent at the origin that faces +x. The other agents are at the
/// `positions` and have the state of a custom model, unless a `mapper` is given.
fn step(
    model: &mut dyn OperationalModel,
    state: &OperationalModelState,
    positions: &[(f64, f64)],
    mapper: Option<&dyn NeighborStateMapper>,
) -> Result<Vector> {
    let room = room();
    let agent = |(x, y): (f64, f64), state: OperationalModelState| GenericAgent {
        route_orientation: Vector::new(1.0, 0.0),
        ..GenericAgent::new(
            room.geometry
                .get_location(Point::new(x, y), room.room_id)
                .unwrap(),
            state,
        )
    };
    let mut seeded = state.clone();
    model.seed_agent_state(&mut seeded).unwrap();
    let mut agents = vec![agent((0.0, 0.0), seeded)];
    agents.extend(
        positions
            .iter()
            .map(|&position| agent(position, CustomModelState::new("other").into())),
    );
    let mut search = NeighborhoodSearch::new(2.2);
    search.update(&agents);
    let world = EnvironmentQuery::new(&room.geometry, &search, &agents);
    let step = AgentStep::new(world, &agents[0], 0.1);
    let mut next = agents[0].state.clone();
    match mapper {
        Some(mapper) => model.compute_next_state(
            &agents[0].state,
            &mut next,
            &step.with_neighbor_state_mapping(mapper),
        ),
        None => model.compute_next_state(&agents[0].state, &mut next, &step),
    }
}

/// All built-in models but the warp driver.
fn models() -> [(Box<dyn OperationalModel>, OperationalModelState); 6] {
    let gcfm = GeneralizedCentrifugalForceModel::new(0.3, 0.2, 2.0, 2.0, 0.1, 0.1, 9.0, 3.0);
    [
        (
            Box::new(CollisionFreeSpeedModel::new()),
            CollisionFreeSpeedModelState::default().into(),
        ),
        (
            Box::new(CollisionFreeSpeedModelTordeux2016::new(8.0, 0.1, 5.0, 0.02)),
            CollisionFreeSpeedModelTordeux2016State::default().into(),
        ),
        (
            Box::new(MotivationCollisionFreeSpeedModel::new()),
            MotivationCollisionFreeSpeedModelState::default().into(),
        ),
        (
            Box::new(AnticipationVelocityModel::new(0.3, 42)),
            AnticipationVelocityModelState::default().into(),
        ),
        (
            Box::new(SocialForceModel::new(120_000.0, 240_000.0)),
            SocialForceModelState::default().into(),
        ),
        (
            Box::new(gcfm),
            GeneralizedCentrifugalForceModelState::default().into(),
        ),
    ]
}

#[test]
fn a_neighbor_of_another_model_is_an_error() {
    for (mut model, state) in models() {
        let result = step(&mut *model, &state, &[(0., 2.)], None);
        assert!(matches!(result, Err(Error::WrongStateType)), "{state}");
    }
}

#[test]
fn a_neighbor_of_another_model_behind_a_wall_is_none() {
    for (mut model, state) in models() {
        let alone = step(&mut *model, &state, &[], None).unwrap();
        let result = step(&mut *model, &state, &[(2., 0.)], None).unwrap();
        assert_eq!(result, alone, "{state}");
    }
}

#[test]
fn the_warp_driver_ignores_neighbors_of_another_model() {
    let moves = |positions: &[(f64, f64)]| {
        let mut model = WarpDriverModel::new(WarpDriverParameters::with_sigma(0.3)).unwrap();
        let state = WarpDriverModelState::default().into();
        step(&mut model, &state, positions, None).unwrap()
    };
    assert_eq!(moves(&[(0., 0.5), (0.5, 0.5)]), moves(&[]));
}

#[test]
fn an_error_of_the_mapper_goes_first() {
    /// Leaves the state of the first neighbor as it is, and fails for the second.
    struct FailsLater(std::cell::Cell<bool>);
    impl NeighborStateMapper for FailsLater {
        fn map_to_current_state(&self, s: &OperationalModelState) -> Result<OperationalModelState> {
            if self.0.replace(true) {
                return Err(Error::InvalidValue("mapper".to_owned()));
            }
            Ok(s.clone())
        }
    }

    for (mut model, state) in models() {
        let mapper = FailsLater(false.into());
        let result = step(&mut *model, &state, &[(0., 2.), (0., -2.)], Some(&mapper));
        assert_eq!(result.unwrap_err().to_string(), "mapper", "{state}");
    }
}
